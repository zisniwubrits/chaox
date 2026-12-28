#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""chaox 构建 / 烧录工具（tkinter GUI + 可选命令行）。

用法:
    python flash.py                         # 打开 GUI（默认）：按钮「编译+烧录」「仅烧录」「仅编译」「探测连接」
    python flash.py --build-only            # 命令行（无界面）：只配置并构建，不烧录
    python flash.py --no-build              # 命令行（无界面）：不构建，直接烧录现有 build/Debug/chaox.elf
    python flash.py --probe                 # 命令行（无界面）：只探测探针/目标连接
    python flash.py -h / --help             # 帮助
    电机模式（可与上面构建/烧录命令组合；默认 --no-motor，安全）:
    python flash.py --motor                 # 正常输出电机（CHAOX_MOTOR_DISABLE=0）——车轮会转，注意安全
    python flash.py --no-motor              # 电机禁转测试版（CHAOX_MOTOR_DISABLE=1，默认）
    路线镜像（可与上面构建/烧录命令组合；默认 --no-mirror）:
    python flash.py --mirror                # 镜像路线（CHAOX_ROUTE_MIRROR=1：d1=3, d2=5, d3=7, 返程 3 号侧）
    python flash.py --no-mirror             # 默认路线（CHAOX_ROUTE_MIRROR=0：d1=2, d2=4, d3=6, 返程 2 号侧，默认）
    python flash.py --alternate             # 镜像交替：自动读取当前固件路线并取反（2/4/6 <-> 3/5/7）编译烧录

说明:
  * 只用 Python 标准库（tkinter / subprocess / pathlib / shutil / glob / os / sys / threading / queue / time / json）。
  * 构建：先用 cmake 配置并把电机开关注入编译定义：
        cmake -S <repo> -B build/Debug -DCHAOX_MOTOR_DISABLE=<0|1>（build/Debug 未配置过时用 cmake --preset Debug -D...）
    再 `cmake --build build/Debug`；核对 build/Debug/compile_commands.json 里 motor.c 的 -DCHAOX_MOTOR_DISABLE=
    与请求一致，并在切换模式后确认 motor.c.obj 已重编。产物 build/Debug/chaox.elf。
  * 电机总开关（根 CMakeLists.txt 的 cache 变量，注入 Core/Src/motor.c 的 CHAOX_MOTOR_DISABLE，motor.c 内 #ifndef 兜底 1）：
        1 = 电机禁转测试版（默认，安全）：电机输出函数只做 Motor_Stop；
        0 = 正常输出电机。
  * 烧录：OpenOCD（CMSIS-DAP + target/stm32g4x.cfg），沿用仓库现役参数：
        -s <scripts> -f interface/cmsis-dap.cfg -f target/stm32g4x.cfg
        -c init -c "reset halt" -c "program build/Debug/chaox.elf verify" -c "reset run" -c shutdown
    OpenOCD 查找顺序：
        1) 环境变量 OPENOCD（openocd.exe 的路径，或其所在目录 / xPack 根目录）
        2) %LOCALAPPDATA%\\Microsoft\\WinGet\\Packages\\xpack-dev-tools.openocd-xpack_*\\xpack-openocd-*\\bin\\openocd.exe
        3) PATH 中的 openocd
    scripts 目录：探测 openocd.exe 上一级的 openocd/scripts 或 share/openocd/scripts。
  * 探测连接：OpenOCD 仅执行 `-c init -c shutdown`（同一 interface/target cfg，不擦不写）；输出出现目标识别信息
    （Cortex-M / SWD DPIDR / stm32g4x.cpu 等）且无 Error 判为已连接（退出码 0）；"unable to find a matching
    CMSIS-DAP device" 判为探针未连接（退出码 2，并用 .venv\\Scripts\\pyocd.exe list 辅助判定）；其余为其他错误（退出码 1）。
  * 子进程输出统一按 UTF-8 解码（errors="replace"），日志写到 build/tmp/（flash-configure / flash-build /
    flash-openocd / flash-probe*.log）。
  * 成功判据：构建退出码 0 且产物存在；烧录退出码 0 且输出同时包含 "Programming Finished" 与 "Verified OK"。
"""

import glob
import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

# ---------------------------------------------------------------------------
# 常量与路径
# ---------------------------------------------------------------------------

ROOT = Path(__file__).resolve().parent
BUILD_DIR = "build/Debug"
ELF_REL = "build/Debug/chaox.elf"
ELF = ROOT / "build" / "Debug" / "chaox.elf"
LOG_DIR = ROOT / "build" / "tmp"
BUILD_LOG = LOG_DIR / "flash-build.log"
FLASH_LOG = LOG_DIR / "flash-openocd.log"
CONFIGURE_LOG = LOG_DIR / "flash-configure.log"
PROBE_LOG = LOG_DIR / "flash-probe.log"
PROBE_PYOCD_LOG = LOG_DIR / "flash-probe-pyocd.log"
BUILD_PATH = ROOT / "build" / "Debug"
MOTOR_CACHE = BUILD_PATH / "CMakeCache.txt"
MOTOR_COMPILE_DB = BUILD_PATH / "compile_commands.json"
MOTOR_BUILD_NINJA = BUILD_PATH / "build.ninja"
MOTOR_OBJ = BUILD_PATH / "CMakeFiles" / "chaox.dir" / "Core" / "Src" / "motor.c.obj"
MISSION_OBJ = BUILD_PATH / "CMakeFiles" / "chaox.dir" / "Core" / "Src" / "mission.c.obj"
MOTOR_ON_LABEL = "正常输出电机"
MOTOR_OFF_LABEL = "电机禁转（测试版）"
MOTOR_UNKNOWN_LABEL = "未知（未找到编译记录）"
MIRROR_OFF_LABEL = "默认路线（2/4/6）"
MIRROR_ON_LABEL = "镜像路线（3/5/7）"
MIRROR_UNKNOWN_LABEL = "未知（未找到编译记录）"
PROBE_MISSING_MARKER = "unable to find a matching cmsis-dap device"
TAIL_LINES = 30

HELP_TEXT = """\
chaox 构建 / 烧录工具（tkinter GUI + 命令行）

用法:
  python flash.py                         打开 GUI（默认）：「编译+烧录」「仅烧录」「仅编译」「探测连接」按钮，
                                          复选框「启动马达」（默认不勾选 = 电机禁转测试版）、「镜像路线（3/5/7）」
  python flash.py --build-only            命令行：只配置并编译，不烧录
  python flash.py --no-build              命令行：不构建，直接用 OpenOCD 烧录现有 build/Debug/chaox.elf
  python flash.py --probe                 命令行：只探测探针/目标连接（OpenOCD init + shutdown，不擦不写）
  python flash.py -h, --help              显示本帮助

电机模式选项（可与上面构建/烧录命令组合；默认 --no-motor，安全）:
  --motor       勾选「启动马达」= 正常输出电机（CHAOX_MOTOR_DISABLE=0）——烧录后车轮会转，先架高车轮！
  --no-motor    取消勾选（默认）= 电机禁转测试版（CHAOX_MOTOR_DISABLE=1），电机输出函数只做 Motor_Stop

路线镜像选项（可与上面构建/烧录命令组合；默认 --no-mirror）:
  --mirror      勾选「镜像路线（3/5/7）」= 镜像路线（CHAOX_ROUTE_MIRROR=1：d1=3, d2=5, d3=7, 返程 3 号侧）
  --no-mirror   取消勾选（默认）= 默认路线（CHAOX_ROUTE_MIRROR=0：d1=2, d2=4, d3=6, 返程 2 号侧）
  --alternate   镜像交替模式：自动读取当前 build/Debug 固件的路线并取反（2/4/6 <-> 3/5/7）重新编译烧录
  说明: 宏由根 CMakeLists.txt 的 cache 变量 CHAOX_MOTOR_DISABLE 注入 Core/Src/motor.c（#ifndef 兜底 1）。
        flash.py 每次构建前执行 cmake -S <repo> -B build/Debug -DCHAOX_MOTOR_DISABLE=<0|1>
        （build/Debug 尚未配置时用 cmake --preset Debug -D...），再 cmake --build build/Debug；
        核对 build/Debug/compile_commands.json 中 motor.c 的 -DCHAOX_MOTOR_DISABLE= 值，切换模式后确认 motor.c.obj 已重编。
        注意: 直接 cmake --build build/Debug 不会自动改回默认值，会沿用 build/Debug/CMakeCache.txt 里上次的取值；
        通过 flash.py（GUI 或命令行）构建时每次都会显式写入所选值（默认 1 = 电机禁转）。
        --no-build / 「仅烧录」不会重新编译：显式指定 --motor/--no-motor（或 GUI 复选框）与现有固件不一致时报错、不烧录，
        日志/状态栏会显示实际固件的电机模式。

说明:
  * 默认行为 = 先构建再烧录；任一阶段失败即停止并返回非 0 退出码（成功返回 0）。
  * 构建: 在仓库根执行 cmake 配置 + `cmake --build build/Debug`（cmake 取自 PATH），产物 build/Debug/chaox.elf。
  * 烧录: OpenOCD 参数固定为
      -s <scripts> -f interface/cmsis-dap.cfg -f target/stm32g4x.cfg
      -c init -c "reset halt" -c "program build/Debug/chaox.elf verify" -c "reset run" -c shutdown
    OpenOCD 查找顺序:
      1) 环境变量 OPENOCD（openocd.exe 路径，或其所在目录 / xPack 根目录）
      2) %LOCALAPPDATA%\\Microsoft\\WinGet\\Packages\\xpack-dev-tools.openocd-xpack_*\\xpack-openocd-*\\bin\\openocd.exe
      3) PATH 中的 openocd
    scripts 目录: 自动探测 <openocd.exe 上一级>\\openocd\\scripts 或 <上一级>\\share\\openocd\\scripts。
  * 没有 .elf 时不会烧录，会给出提示（请先构建）。
  * 成功判据: 烧录时 OpenOCD 退出码 0 且输出同时包含 "Programming Finished" 与 "Verified OK"。

探测连接（--probe / GUI「探测连接」）:
  OpenOCD 仅执行 -c init -c shutdown（同 interface/cmsis-dap.cfg + target/stm32g4x.cfg），不擦除不写入。
  成功: 输出含目标识别信息（Cortex-M / SWD DPIDR / stm32g4x.cpu 等）且无 Error → 退出码 0。
  探针未连接（unable to find a matching CMSIS-DAP device）→ 退出码 2，并用 .venv\\Scripts\\pyocd.exe list 辅助判定。
  其他错误（目标无响应等）→ 退出码 1。GUI 状态栏显示「探针：已连接 / 未连接 / 探测异常」。

其他:
  * 子进程输出按 UTF-8 解码（errors="replace"）；日志写到 build/tmp/flash-*.log。
  * 只依赖 Python 3 标准库（GUI 需要自带 tkinter 的 Python；Windows 官方 / .venv 均自带）。

示例（PowerShell，仓库根）:
  .\\.venv\\Scripts\\python.exe flash.py                          # 打开 GUI
  .\\.venv\\Scripts\\python.exe flash.py --build-only             # 编译（默认：电机禁转测试版）
  .\\.venv\\Scripts\\python.exe flash.py --build-only --motor     # 编译正常输出电机版
  .\\.venv\\Scripts\\python.exe flash.py --build-only --motor --mirror # 编译正常输出电机 + 镜像路线（3/5/7）
  .\\.venv\\Scripts\\python.exe flash.py --build-only --no-motor  # 编译电机禁转测试版
  .\\.venv\\Scripts\\python.exe flash.py --no-build               # 只烧录现有固件（报告其电机模式）
  .\\.venv\\Scripts\\python.exe flash.py --probe                  # 探测探针/目标连接
"""


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------

def _rel(path):
    """尽量显示为相对仓库根的路径。"""
    try:
        return str(Path(path).resolve().relative_to(ROOT))
    except Exception:
        return str(path)


def _display_arg(arg):
    text = str(arg)
    if any(ch.isspace() for ch in text) or '"' in text:
        return '"' + text.replace('"', '\\"') + '"'
    return text


def _emit_tail(on_line, lines, label):
    tail = lines[-TAIL_LINES:]
    on_line("--- %s（最后 %d 行）---" % (label, len(tail)))
    for item in tail:
        on_line(item)
    on_line("--- 尾部结束 ---")


def _setup_console():
    """Windows 下避免控制台编码问题：输出统一 UTF-8 + replace。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 电机模式（CHAOX_MOTOR_DISABLE 编译期开关）读取与显示
# ---------------------------------------------------------------------------

def motor_state_label(state):
    """state: 0 = 正常输出电机；1 = 电机禁转测试版；None = 未知。"""
    if state == 0:
        return MOTOR_ON_LABEL
    if state == 1:
        return MOTOR_OFF_LABEL
    return MOTOR_UNKNOWN_LABEL


def mirror_state_label(state):
    """state: 0 = 默认路线（2/4/6）；1 = 镜像路线（3/5/7）；None = 未知。"""
    if state == 0:
        return MIRROR_OFF_LABEL
    if state == 1:
        return MIRROR_ON_LABEL
    return MIRROR_UNKNOWN_LABEL


def _flag_value(text, macro="CHAOX_MOTOR_DISABLE"):
    """从命令行文本里取 -D<macro>=<0|1> 的值；找不到返回 None。"""
    key = macro + "="
    idx = text.find(key)
    if idx < 0:
        return None
    ch = text[idx + len(key): idx + len(key) + 1]
    return int(ch) if ch in ("0", "1") else None


def _macro_state_from_compile_db(file_suffix, macro):
    """从 build/Debug/compile_commands.json 里指定源文件的编译命令取 -D<macro>=<0|1>。"""
    try:
        if not MOTOR_COMPILE_DB.is_file():
            return None
        data = json.loads(MOTOR_COMPILE_DB.read_text(encoding="utf-8", errors="replace"))
    except Exception:
        return None
    prefix = "-D%s=" % macro
    for entry in data if isinstance(data, list) else []:
        try:
            fname = str(entry.get("file", "")).replace("\\", "/").lower()
            if not fname.endswith(file_suffix):
                continue
            cmd = entry.get("command")
            if isinstance(cmd, str):
                state = _flag_value(cmd, macro)
                if state is not None:
                    return state
            args = entry.get("arguments")
            if isinstance(args, list):
                for arg in args:
                    if isinstance(arg, str) and arg.startswith(prefix):
                        val = arg.split("=", 1)[1]
                        if val in ("0", "1"):
                            return int(val)
        except Exception:
            continue
    return None


def _macro_state_from_ninja(macro):
    """兜底：从 build/Debug/build.ninja 的编译规则里取 -D<macro>=<0|1>。"""
    try:
        if not MOTOR_BUILD_NINJA.is_file():
            return None
        return _flag_value(MOTOR_BUILD_NINJA.read_text(encoding="utf-8", errors="replace"), macro)
    except Exception:
        return None


def _macro_state_from_cache(macro):
    """兜底：从 build/Debug/CMakeCache.txt 的 cache 变量 <macro> 取值。"""
    try:
        if not MOTOR_CACHE.is_file():
            return None
        key = macro + ":"
        for line in MOTOR_CACHE.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith(key):
                val = line.split("=", 1)[1].strip() if "=" in line else ""
                if val in ("0", "1"):
                    return int(val)
    except Exception:
        return None
    return None


def read_motor_state():
    """读取当前 build/Debug 配置的电机开关：0 = 正常电机，1 = 电机禁转，None = 未知。

    优先级：compile_commands.json（motor.c 实际编译命令）→ build.ninja → CMakeCache.txt。
    """
    state = _macro_state_from_compile_db("/motor.c", "CHAOX_MOTOR_DISABLE")
    if state is not None:
        return state
    state = _macro_state_from_ninja("CHAOX_MOTOR_DISABLE")
    if state is not None:
        return state
    return _macro_state_from_cache("CHAOX_MOTOR_DISABLE")


def read_mirror_state():
    """读取当前 build/Debug 配置的路线镜像开关：0 = 默认路线，1 = 镜像路线，None = 未知。

    优先级：compile_commands.json（mission.c 实际编译命令）→ build.ninja → CMakeCache.txt。
    """
    state = _macro_state_from_compile_db("/mission.c", "CHAOX_ROUTE_MIRROR")
    if state is not None:
        return state
    state = _macro_state_from_ninja("CHAOX_ROUTE_MIRROR")
    if state is not None:
        return state
    return _macro_state_from_cache("CHAOX_ROUTE_MIRROR")


# ---------------------------------------------------------------------------
# 工具查找
# ---------------------------------------------------------------------------

def find_cmake():
    """返回 PATH 中的 cmake 路径；找不到返回 None。"""
    return shutil.which("cmake")


def find_openocd():
    """按 OPENOCD 环境变量 → WinGet xPack glob → PATH 的顺序查找 openocd.exe。

    返回 (Path | None, 来源说明 | None, 错误信息 | None)。
    """
    env_val = os.environ.get("OPENOCD", "").strip().strip('"')
    if env_val:
        cand = Path(env_val)
        try:
            if cand.is_dir():
                for sub in (cand / "bin" / "openocd.exe", cand / "openocd.exe"):
                    if sub.is_file():
                        return sub, "环境变量 OPENOCD", None
                return None, None, (
                    "[错误] 环境变量 OPENOCD 指向目录 %s，但其中找不到 openocd.exe（已检查 bin\\openocd.exe 与 openocd.exe）。"
                    % env_val
                )
            if cand.is_file():
                return cand, "环境变量 OPENOCD", None
        except OSError as exc:
            return None, None, "[错误] 无法访问环境变量 OPENOCD 指向的路径 %s: %s" % (env_val, exc)
        return None, None, (
            "[错误] 环境变量 OPENOCD=%s 指向的文件不存在。请修正该环境变量（指向 openocd.exe、其 bin 目录或 xPack 根目录），或清除它让脚本自动查找。"
            % env_val
        )

    local = os.environ.get("LOCALAPPDATA", "")
    if local:
        pattern = os.path.join(
            local,
            "Microsoft",
            "WinGet",
            "Packages",
            "xpack-dev-tools.openocd-xpack_*",
            "xpack-openocd-*",
            "bin",
            "openocd.exe",
        )
        hits = sorted(glob.glob(pattern))
        for hit in reversed(hits):  # 多个版本时取排序最后一个
            p = Path(hit)
            if p.is_file():
                return p, "WinGet xPack", None

    which = shutil.which("openocd")
    if which:
        return Path(which), "PATH", None

    return None, None, (
        "[错误] 找不到 OpenOCD。已尝试:\n"
        "  1) 环境变量 OPENOCD（未设置）\n"
        "  2) %s\n"
        "  3) PATH 中的 openocd（未找到）\n"
        "请安装 xPack OpenOCD（winget install xpack-dev-tools.openocd-xpack），"
        "或设置环境变量 OPENOCD 指向 openocd.exe。" % os.path.join(
            local or "%LOCALAPPDATA%", "Microsoft", "WinGet", "Packages",
            "xpack-dev-tools.openocd-xpack_*", "xpack-openocd-*", "bin", "openocd.exe")
    )


def find_scripts(openocd_exe):
    """探测 OpenOCD scripts 目录：<exe 上一级>/openocd/scripts 或 <exe 上一级>/share/openocd/scripts。

    返回 (Path | None, 错误信息 | None)。
    """
    base = Path(openocd_exe).resolve().parent.parent
    candidates = [base / "openocd" / "scripts", base / "share" / "openocd" / "scripts"]
    for cand in candidates:
        try:
            if cand.is_dir():
                return cand, None
        except OSError:
            pass
    return None, (
        "[错误] 在 %s 下找不到 OpenOCD scripts 目录，已尝试:\n  - %s\n  - %s\n"
        "请确认 OpenOCD 安装完整，或把环境变量 OPENOCD 指向带 scripts 的 xPack 版本。"
        % (base, candidates[0], candidates[1])
    )


def build_openocd_cmd(openocd_exe, scripts_dir):
    """按仓库现役命令组装 OpenOCD 参数（兼容 OpenOCD 0.12）。"""
    elf_arg = ELF_REL
    if any(ch.isspace() for ch in elf_arg):
        elf_arg = "{" + elf_arg + "}"
    program_cmd = "program %s verify" % elf_arg
    return [
        str(openocd_exe),
        "-s", str(scripts_dir),
        "-f", "interface/cmsis-dap.cfg",
        "-f", "target/stm32g4x.cfg",
        "-c", "init",
        "-c", "reset halt",
        "-c", program_cmd,
        "-c", "reset run",
        "-c", "shutdown",
    ]


# ---------------------------------------------------------------------------
# 子进程执行（流式输出 + 日志）
# ---------------------------------------------------------------------------

def run_command(cmd, cwd, log_path, on_line, proc_box=None):
    """执行命令，逐行回调输出（UTF-8, errors="replace"），并写日志文件。

    返回 (returncode, lines)。proc_box 若给出（dict），运行期间 proc_box["proc"] 为 Popen，
    供 GUI 在退出时中止子进程。
    """
    lines = []
    log_fh = None
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        log_fh = open(log_path, "w", encoding="utf-8", errors="replace", newline="\n")
    except OSError:
        log_fh = None

    def emit(text):
        lines.append(text)
        if log_fh is not None:
            try:
                log_fh.write(text + "\n")
                log_fh.flush()
            except OSError:
                pass
        try:
            on_line(text)
        except Exception:
            pass

    emit("> " + " ".join(_display_arg(c) for c in cmd))
    try:
        proc = subprocess.Popen(
            cmd,
            cwd=str(cwd),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
        )
    except OSError as exc:
        emit("[错误] 无法启动命令 %s: %s" % (cmd[0], exc))
        if log_fh is not None:
            log_fh.close()
        return 127, lines

    if proc_box is not None:
        proc_box["proc"] = proc

    rc = 1
    try:
        assert proc.stdout is not None
        for raw in proc.stdout:
            emit(raw.rstrip("\r\n"))
        rc = proc.wait()
    except BaseException:
        try:
            proc.kill()
        except Exception:
            pass
        try:
            proc.wait(timeout=5)
        except Exception:
            pass
        raise
    finally:
        if proc_box is not None:
            proc_box["proc"] = None
        try:
            if proc.stdout is not None:
                proc.stdout.close()
        except Exception:
            pass
        if log_fh is not None:
            log_fh.close()
    return rc, lines


# ---------------------------------------------------------------------------
# 构建 / 烧录核心（GUI 与命令行共用）
# ---------------------------------------------------------------------------

def _configure_build(cmake, motor_disable, route_mirror, on_line, proc_box):
    """用 cmake 配置 build/Debug 并注入 CHAOX_MOTOR_DISABLE 与 CHAOX_ROUTE_MIRROR。返回退出码。"""
    motor_flag = "-DCHAOX_MOTOR_DISABLE=%d" % motor_disable
    mirror_flag = "-DCHAOX_ROUTE_MIRROR=%d" % route_mirror
    if MOTOR_CACHE.is_file():
        cmd = [cmake, "-S", str(ROOT), "-B", str(BUILD_PATH), motor_flag, mirror_flag]
        note = ""
    else:
        cmd = [cmake, "--preset", "Debug", motor_flag, mirror_flag]
        note = "（build/Debug 尚未配置，使用预设 Debug）"
    on_line("")
    on_line("=== [1/3 配置] %s%s ===" % (" ".join(_display_arg(c) for c in cmd), note))
    rc, lines = run_command(cmd, ROOT, CONFIGURE_LOG, on_line, proc_box)
    if rc != 0:
        on_line("")
        on_line("[错误] CMake 配置失败（退出码 %s）。若 build/Debug 状态异常，可先运行: cmake --preset Debug" % rc)
        _emit_tail(on_line, lines, "CMake 配置输出尾部")
        on_line("完整日志: %s" % _rel(CONFIGURE_LOG))
        return rc if rc != 0 else 1
    return 0


def build_elf(on_line, proc_box=None, motor_enable=False, route_mirror=False):
    """配置（注入 CHAOX_MOTOR_DISABLE、CHAOX_ROUTE_MIRROR）并执行 `cmake --build build/Debug`。

    motor_enable: False（默认，安全）= 电机禁转测试版，CHAOX_MOTOR_DISABLE=1；
                  True = 正常输出电机，CHAOX_MOTOR_DISABLE=0。
    route_mirror: False（默认）= 默认路线（2/4/6），CHAOX_ROUTE_MIRROR=0；
                  True = 镜像路线（3/5/7），CHAOX_ROUTE_MIRROR=1。
    返回退出码（0 = 成功、产物存在、编译定义核对一致；切换模式时还要求对应 .obj 确实重编）。
    """
    cmake = find_cmake()
    if not cmake:
        on_line("[错误] 找不到 cmake：PATH 中没有 cmake 可执行文件。请安装 CMake 并把其 bin 目录加入 PATH。")
        on_line("[ERROR] cmake not found in PATH.")
        return 127

    desired = 0 if motor_enable else 1
    desired_label = motor_state_label(desired)
    desired_mirror = 1 if route_mirror else 0
    desired_mirror_label = mirror_state_label(desired_mirror)
    prev_state = read_motor_state()
    prev_mirror = read_mirror_state()
    try:
        obj_mtime_before = MOTOR_OBJ.stat().st_mtime_ns if MOTOR_OBJ.is_file() else None
    except OSError:
        obj_mtime_before = None
    try:
        mission_mtime_before = MISSION_OBJ.stat().st_mtime_ns if MISSION_OBJ.is_file() else None
    except OSError:
        mission_mtime_before = None

    on_line("")
    on_line("=== 电机模式: %s（CHAOX_MOTOR_DISABLE=%d） | 路线模式: %s（CHAOX_ROUTE_MIRROR=%d） ==="
            % (desired_label, desired, desired_mirror_label, desired_mirror))
    if desired == 0:
        on_line("[注意] 已选择「启动马达」= 正常输出电机：烧录后车轮会按控制逻辑转动，请先架高车轮 / 确认安全！")
    else:
        on_line("[电机] 电机禁转测试版：左右电机输出函数只做 Motor_Stop（安全，默认）。")
    if desired_mirror == 1:
        on_line("[路线] 已选择「镜像路线」：无视觉默认数字切换为 d1=3, d2=5, d3=7（返程 3 号侧）。")

    rc = _configure_build(cmake, desired, desired_mirror, on_line, proc_box)
    if rc != 0:
        return rc

    # 核对 motor.c / mission.c 的编译命令行里确实带上了注入的宏
    configured = read_motor_state()
    if configured != desired:
        on_line("")
        on_line("[错误] CMake 配置已完成，但 %s 里 motor.c 的编译定义不是 -DCHAOX_MOTOR_DISABLE=%d（读到: %s）。"
                % (_rel(MOTOR_COMPILE_DB), desired, "未知" if configured is None else configured))
        on_line("        请检查 CMakeLists.txt 的 target_compile_definitions 与 build/Debug 构建目录。")
        return 1
    configured_mirror = read_mirror_state()
    if configured_mirror != desired_mirror:
        on_line("")
        on_line("[错误] CMake 配置已完成，但 %s 里 mission.c 的编译定义不是 -DCHAOX_ROUTE_MIRROR=%d（读到: %s）。"
                % (_rel(MOTOR_COMPILE_DB), desired_mirror, "未知" if configured_mirror is None else configured_mirror))
        on_line("        请检查 CMakeLists.txt 的 target_compile_definitions 与 build/Debug 构建目录。")
        return 1
    on_line("[配置] 已核对 %s：motor.c 带 -DCHAOX_MOTOR_DISABLE=%d（%s），mission.c 带 -DCHAOX_ROUTE_MIRROR=%d（%s）"
            % (_rel(MOTOR_COMPILE_DB), desired, desired_label, desired_mirror, desired_mirror_label))

    on_line("=== [2/3 构建] cmake --build %s ===" % BUILD_DIR)
    rc, lines = run_command([cmake, "--build", BUILD_DIR], ROOT, BUILD_LOG, on_line, proc_box)
    if rc != 0:
        on_line("")
        on_line("[错误] 构建失败（退出码 %s）。若 build/Debug 尚未配置，请先在仓库根运行: cmake --preset Debug" % rc)
        _emit_tail(on_line, lines, "构建日志尾部")
        on_line("完整日志: %s" % _rel(BUILD_LOG))
        return rc if rc != 0 else 1

    try:
        size = ELF.stat().st_size if ELF.is_file() else 0
    except OSError:
        size = 0
    if size <= 0:
        on_line("[错误] 构建命令返回 0，但没有找到有效产物 %s。请检查构建配置。" % _rel(ELF))
        return 1

    # 核对构建产物对应的宏状态，并确认「切换模式」时对应 .obj 确实重编了
    final_state = read_motor_state()
    if final_state != desired:
        on_line("[错误] 构建后核对失败：期望 CHAOX_MOTOR_DISABLE=%d，实际编译记录为 %s。"
                % (desired, "未知" if final_state is None else final_state))
        return 1
    final_mirror = read_mirror_state()
    if final_mirror != desired_mirror:
        on_line("[错误] 构建后核对失败：期望 CHAOX_ROUTE_MIRROR=%d，实际编译记录为 %s。"
                % (desired_mirror, "未知" if final_mirror is None else final_mirror))
        return 1
    try:
        obj_mtime_after = MOTOR_OBJ.stat().st_mtime_ns if MOTOR_OBJ.is_file() else None
    except OSError:
        obj_mtime_after = None
    try:
        mission_mtime_after = MISSION_OBJ.stat().st_mtime_ns if MISSION_OBJ.is_file() else None
    except OSError:
        mission_mtime_after = None
    rebuilt = obj_mtime_after is not None and (obj_mtime_before is None or obj_mtime_after > obj_mtime_before)
    mission_rebuilt = mission_mtime_after is not None and (
        mission_mtime_before is None or mission_mtime_after > mission_mtime_before
    )
    on_line("=== [3/3 核对] CHAOX_MOTOR_DISABLE=%d（%s） | CHAOX_ROUTE_MIRROR=%d（%s） ==="
            % (desired, desired_label, desired_mirror, desired_mirror_label))
    if prev_state is not None and prev_state != desired and not rebuilt:
        on_line("[错误] 电机模式已从 %s 切换到 %s，但 %s 的时间戳未更新，motor.c 可能没有重编；请检查 ninja / build.ninja。"
                % (motor_state_label(prev_state), desired_label, _rel(MOTOR_OBJ)))
        return 1
    if prev_mirror is not None and prev_mirror != desired_mirror and not mission_rebuilt:
        on_line("[错误] 路线模式已从 %s 切换到 %s，但 %s 的时间戳未更新，mission.c 可能没有重编；请检查 ninja / build.ninja。"
                % (mirror_state_label(prev_mirror), desired_mirror_label, _rel(MISSION_OBJ)))
        return 1
    if rebuilt or mission_rebuilt:
        rebuilt_list = []
        if rebuilt:
            rebuilt_list.append("motor.c")
        if mission_rebuilt:
            rebuilt_list.append("mission.c")
        on_line("[核对] 已重新编译：%s。" % "、".join(rebuilt_list))
    else:
        on_line("[核对] 编译定义与上次一致（%s / %s），无需重编。" % (desired_label, desired_mirror_label))

    on_line("")
    on_line("[完成] 构建成功: %s (%d 字节)，电机模式：%s，路线模式：%s。日志: %s"
            % (_rel(ELF), size, desired_label, desired_mirror_label, _rel(BUILD_LOG)))
    return 0


def flash_elf(on_line, proc_box=None, expected_motor=None, expected_mirror=None):
    """用 OpenOCD 烧录 build/Debug/chaox.elf。返回退出码（0 = 成功且看到两个成功标志）。

    expected_motor: None = 不校验；0/1 = 要求当前 build/Debug 固件的电机模式与之一致。
    expected_mirror: None = 不校验；0/1 = 要求当前 build/Debug 固件的路线镜像模式与之一致。
    """
    try:
        size = ELF.stat().st_size if ELF.is_file() else 0
    except OSError:
        size = 0
    if size <= 0:
        on_line("[错误] 找不到固件 %s，已取消烧录（不会在没有 .elf 时硬烧）。" % _rel(ELF))
        on_line("        请先构建：python flash.py --build-only，或直接 python flash.py（编译+烧录）。")
        return 1

    state = read_motor_state()
    mirror_state = read_mirror_state()
    on_line("")
    on_line("=== [固件] 电机模式：%s（CHAOX_MOTOR_DISABLE=%s） | 路线模式：%s（CHAOX_ROUTE_MIRROR=%s） ==="
            % (motor_state_label(state), "未知" if state is None else state,
               mirror_state_label(mirror_state), "未知" if mirror_state is None else mirror_state))
    if state == 0:
        on_line("[注意] 这是「正常输出电机」固件：烧录后车轮会转动，请先架高车轮 / 确认安全！")
    if expected_motor is not None and state != expected_motor:
        actual = "未知（build/Debug 无编译记录）" if state is None else motor_state_label(state)
        on_line("[错误] 所选电机模式为「%s」，但当前 build/Debug 固件是「%s」；未重新编译，已取消烧录。"
                % (motor_state_label(expected_motor), actual))
        on_line("        请改用「编译+烧录」/「仅编译」，或命令行 --build-only %s 重新构建后再烧。"
                % ("--motor" if expected_motor == 0 else "--no-motor"))
        return 1
    if expected_mirror is not None and mirror_state != expected_mirror:
        actual_m = "未知（build/Debug 无编译记录）" if mirror_state is None else mirror_state_label(mirror_state)
        on_line("[错误] 所选路线模式为「%s」，但当前 build/Debug 固件是「%s」；未重新编译，已取消烧录。"
                % (mirror_state_label(expected_mirror), actual_m))
        on_line("        请改用「编译+烧录」/「仅编译」，或命令行 --build-only %s 重新构建后再烧。"
                % ("--mirror" if expected_mirror == 1 else "--no-mirror"))
        return 1

    openocd_exe, source, err = find_openocd()
    if err:
        on_line(err)
        return 1
    scripts_dir, err = find_scripts(openocd_exe)
    if err:
        on_line(err)
        return 1

    cmd = build_openocd_cmd(openocd_exe, scripts_dir)
    on_line("")
    on_line("=== [烧录] OpenOCD（来源: %s）: %s ===" % (source, openocd_exe))
    on_line("=== [烧录] scripts: %s | 固件: %s (%d 字节) | 电机: %s | 路线: %s ==="
            % (scripts_dir, _rel(ELF), size, motor_state_label(state), mirror_state_label(mirror_state)))
    rc, lines = run_command(cmd, ROOT, FLASH_LOG, on_line, proc_box)

    text = "\n".join(lines)
    has_program = "Programming Finished" in text
    has_verify = "Verified OK" in text
    if rc == 0 and has_program and has_verify:
        on_line("")
        on_line("[完成] 烧录成功：Programming Finished + Verified OK（OpenOCD 退出码 0），已 reset run；电机：%s，路线：%s。"
                % (motor_state_label(state), mirror_state_label(mirror_state)))
        on_line("日志: %s" % _rel(FLASH_LOG))
        return 0

    missing = []
    if not has_program:
        missing.append("Programming Finished")
    if not has_verify:
        missing.append("Verified OK")
    on_line("")
    detail = ("；未看到成功标志: " + ", ".join(missing)) if missing else ""
    on_line("[错误] 烧录失败（OpenOCD 退出码 %s）%s" % (rc, detail))
    on_line("提示: 检查 CMSIS-DAP 探针是否插好、板子是否上电、SWD 接线；可先用 .venv\\Scripts\\pyocd.exe list 看探针是否枚举，或在 GUI 点「探测连接」。")
    _emit_tail(on_line, lines, "OpenOCD 输出尾部")
    on_line("完整日志: %s" % _rel(FLASH_LOG))
    return rc if rc != 0 else 1


# ---------------------------------------------------------------------------
# 探针 / 目标连接探测（OpenOCD init + shutdown，只读不擦写）
# ---------------------------------------------------------------------------

def _pyocd_aux_check(on_line, proc_box=None):
    """探针未连接时用 .venv 的 pyocd list 辅助判定（只读）。返回 'none' / 'seen' / 'unknown'。"""
    pyocd = ROOT / ".venv" / "Scripts" / "pyocd.exe"
    if not pyocd.is_file():
        which = shutil.which("pyocd")
        if not which:
            on_line("[辅助] 未找到 .venv\\Scripts\\pyocd.exe 或 PATH 中的 pyocd，跳过 pyocd list 辅助判定。")
            return "unknown"
        pyocd = Path(which)
    on_line("--- 辅助检查：pyocd list（只读）---")
    rc, lines = run_command([str(pyocd), "list"], ROOT, PROBE_PYOCD_LOG, on_line, proc_box)
    out = "\n".join(lines[1:])
    if "No available debug probes" in out:
        on_line("[辅助] pyOCD 也未枚举到任何调试探针，与 OpenOCD 结论一致。")
        return "none"
    if rc == 0 and out.strip():
        on_line("[辅助] pyOCD 能看到调试探针，但 OpenOCD 找不到 CMSIS-DAP：可能被其他进程占用、驱动异常或探针固件不兼容。")
        return "seen"
    if rc != 0:
        on_line("[辅助] pyocd list 运行失败（退出码 %s），无法辅助判定。" % rc)
    return "unknown"


def classify_probe_output(output_lines, proc_rc):
    """分析 OpenOCD 探测输出（不含首行命令回显）。返回 (rc, state, detail)。

    rc/state:
        0, "connected" : 退出码 0，输出含目标识别信息（Cortex-M / SWD DPIDR / stm32g4x.cpu），且无 Error 行
        2, "missing"   : 探针未连接（unable to find a matching CMSIS-DAP device / CMSIS-DAP 相关 Error 且无目标）
        1, "error"     : 其他错误（目标无响应、脚本错误、缺目标识别信息等）
    """
    text = "\n".join(output_lines)
    lower = text.lower()
    probe_missing = PROBE_MISSING_MARKER in lower or "no cmsis-dap devices found" in lower
    error_lines = [ln for ln in output_lines if ln.strip().startswith("Error:")]
    target_ok = any(marker in lower for marker in ("cortex-m", "swd dpidr", "stm32g4x.cpu"))
    evidence = [
        ln.strip() for ln in output_lines
        if any(k in ln for k in ("SWD DPIDR", "Cortex-M", "stm32g4x.cpu", "CMSIS-DAP: Serial#",
                                 "CMSIS-DAP: FW Version", "CMSIS-DAP: Interface ready"))
    ]
    detail = {"evidence": evidence, "errors": error_lines, "target_ok": target_ok, "probe_missing": probe_missing}
    if probe_missing or (any("cmsis-dap" in ln.lower() for ln in error_lines) and not target_ok):
        return 2, "missing", detail
    if proc_rc == 0 and target_ok and not error_lines:
        return 0, "connected", detail
    return 1, "error", detail


def probe_connection(on_line, proc_box=None):
    """用 OpenOCD `-c init -c shutdown` 探测 CMSIS-DAP 探针与目标连接（不擦不写）。

    返回 (rc, state):
        0, "connected" : 探针已连接且识别到目标（Cortex-M / SWD DPIDR / stm32g4x.cpu），无 Error 行
        2, "missing"   : 探针未连接（OpenOCD 找不到 CMSIS-DAP 设备）
        1, "error"     : 工具缺失或其他错误（目标无响应、脚本错误等）
    """
    openocd_exe, source, err = find_openocd()
    if err:
        on_line(err)
        return 1, "error"
    scripts_dir, err = find_scripts(openocd_exe)
    if err:
        on_line(err)
        return 1, "error"

    cmd = [
        str(openocd_exe),
        "-s", str(scripts_dir),
        "-f", "interface/cmsis-dap.cfg",
        "-f", "target/stm32g4x.cfg",
        "-c", "init",
        "-c", "shutdown",
    ]
    on_line("")
    on_line("=== [探测] OpenOCD（来源: %s）: %s ===" % (source, openocd_exe))
    on_line("=== [探测] scripts: %s | 仅 -c init -c shutdown（不擦不写） ===" % scripts_dir)
    rc, lines = run_command(cmd, ROOT, PROBE_LOG, on_line, proc_box)

    output_lines = lines[1:]  # 去掉首行命令回显，避免 "-f target/stm32g4x.cfg" 被误当成目标识别
    probe_rc, state, detail = classify_probe_output(output_lines, rc)
    error_lines = detail["errors"]
    target_ok = detail["target_ok"]
    evidence = detail["evidence"]

    on_line("")
    on_line("===== 探测结果 =====")
    if state == "missing":
        on_line("[结果] 探针未连接：OpenOCD 找不到 CMSIS-DAP 设备（unable to find a matching CMSIS-DAP device）。")
        on_line("       提示: 1) 检查 DAPLink/CMSIS-DAP 探针是否插好、USB 线是否支持数据、板子是否上电；")
        on_line("             2) 设备管理器里看 USB 设备是否带黄色叹号（如 Code 10：换 USB 口 / 重装驱动 / 换线）；")
        on_line("             3) 确认没有其他程序（pyocd/Keil/OpenOCD）占用探针；")
        on_line("             4) 可运行 .venv\\Scripts\\pyocd.exe list 查看探针是否枚举。")
        _pyocd_aux_check(on_line, proc_box)
        on_line("完整日志: %s" % _rel(PROBE_LOG))
        return 2, "missing"

    if state == "connected":
        on_line("[结果] 探针已连接，目标已识别。")
        for ln in evidence:
            on_line("  " + ln)
        on_line("日志: %s" % _rel(PROBE_LOG))
        return 0, "connected"

    on_line("[结果] 探测失败（OpenOCD 退出码 %s）。" % rc)
    if error_lines:
        for ln in error_lines:
            on_line("  " + ln.strip())
    else:
        on_line("  未找到目标识别信息（Cortex-M / SWD DPIDR / stm32g4x.cpu），也未看到明确错误行。")
    if target_ok:
        on_line("提示: 探针已枚举/目标部分识别，但 OpenOCD 报错；检查板子供电、SWD 接线（SWCLK/SWDIO/GND/NRST）、目标是否被占用。")
    else:
        on_line("提示: 检查 SWD 接线（SWCLK/SWDIO/GND/NRST）、板子供电、目标芯片是否正常。")
    _emit_tail(on_line, lines, "OpenOCD 探测输出尾部")
    on_line("完整日志: %s" % _rel(PROBE_LOG))
    return probe_rc, state


# ---------------------------------------------------------------------------
# tkinter GUI
# ---------------------------------------------------------------------------

def dpi_scale(root):
    """Tk 的缩放系数（像素/磅）。高 DPI 下跟着放大，避免界面显得很小（同参考界面）。"""
    try:
        return max(1.0, float(root.winfo_fpixels("1i")) / 72.0)
    except Exception:
        return 1.333


def run_gui():
    """启动 tkinter GUI。返回进程退出码（窗口关闭 = 0）。

    界面风格对齐 E:\\WorkStation\\GI\\GIGachaExpectation\\src\\gui.py：
      * ttk 原生 "vista" 主题，按钮保持 ttk 默认样式、不上色；
      * 字体统一 Microsoft YaHei UI 9 号；辅助文字 #555 / #888；
      * 唯一主色 ACCENT = #005FB8，只用于小标题/强调（日志里的完成/标题行、选中行底色）；
      * 日志区白底；状态栏在窗口底部。
    """
    try:
        import tkinter as tk
        from tkinter import font as tkfont
        from tkinter import messagebox, ttk
    except Exception as exc:
        sys.stderr.write(
            "[错误] 无法导入 tkinter（%r）。请使用自带 Tk 的 Python，或改用命令行: python flash.py --build-only / --no-build\n"
            % (exc,)
        )
        return 1

    ACCENT = "#005FB8"                 # 唯一主色（Win11 强调蓝），同参考界面
    FONT_FAMILY = "Microsoft YaHei UI"  # 微软雅黑；缺字体时 Tk 会自己回退

    class FlashApp:
        def __init__(self, root):
            self.root = root
            self.queue = queue.Queue()
            self.running = False
            self._done_handled = False
            self.proc_box = {"proc": None}

            root.title("chaox 烧录工具 — 编译 / 烧录")
            root.geometry("960x640")
            root.minsize(720, 480)

            # 把 Tk 默认字体统一成微软雅黑，避免个别控件落到宋体（同参考界面 apply_fonts）
            families = set(tkfont.families(root))
            family = FONT_FAMILY if FONT_FAMILY in families else "Microsoft YaHei"
            for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont", "TkCaptionFont"):
                try:
                    tkfont.nametofont(name, root=root).configure(family=family, size=9)
                except tk.TclError:
                    pass

            outer = ttk.Frame(root, padding=(8, 6))
            outer.pack(fill="both", expand=True)

            ttk.Label(outer, text="chaox 固件烧录工具", font=(family, 9, "bold"), foreground=ACCENT).pack(anchor="w")
            ttk.Label(
                outer, text="STM32G474 · CMSIS-DAP · OpenOCD · 默认先编译再烧录", foreground="#555"
            ).pack(anchor="w", pady=(0, 4))

            # 环境信息（只读展示；实际查找在每次任务运行时重新进行）
            env_box = ttk.LabelFrame(outer, text="环境", padding=(6, 3))
            env_box.pack(fill="x", pady=(0, 4))
            cmake_path = find_cmake()
            ocd_path, ocd_src, _ocd_err = find_openocd()
            self._env_values = []
            for key, value in (
                ("仓库", str(ROOT)),
                ("cmake", cmake_path or "未找到（请确保 cmake 在 PATH 中）"),
                (
                    "OpenOCD",
                    ("%s  [%s]" % (ocd_path, ocd_src))
                    if ocd_path
                    else "未找到（请安装 xPack OpenOCD 或设置环境变量 OPENOCD）",
                ),
            ):
                row = ttk.Frame(env_box)
                row.pack(fill="x")
                ttk.Label(row, text=key + "：", foreground="#555", width=9, anchor="w").pack(side="left", anchor="n")
                val = ttk.Label(row, text=value, foreground="#222222", justify="left", anchor="w")
                val.pack(side="left", fill="x", expand=True)
                self._env_values.append(val)

            def _on_resize(event):
                wrap = max(200, event.width - 120)
                for lbl in self._env_values:
                    try:
                        lbl.configure(wraplength=wrap)
                    except tk.TclError:
                        pass

            outer.bind("<Configure>", _on_resize)

            # 操作按钮：ttk 原生样式（vista），不自定义颜色
            bar = ttk.Frame(outer)
            bar.pack(fill="x", pady=(0, 4))
            self.btn_both = ttk.Button(bar, text="编译+烧录", command=lambda: self.start_task(True, True))
            self.btn_flash = ttk.Button(bar, text="仅烧录", command=lambda: self.start_task(False, True))
            self.btn_build = ttk.Button(bar, text="仅编译", command=lambda: self.start_task(True, False))
            self.btn_probe = ttk.Button(bar, text="探测连接", command=self.start_probe)
            self.buttons = (self.btn_both, self.btn_flash, self.btn_build, self.btn_probe)
            for b in self.buttons:
                b.pack(side="left", padx=(0, 6))
            # 电机选项：默认不勾选 = 电机禁转测试版（安全）；勾选 = 正常输出电机
            self.motor_var = tk.BooleanVar(value=False)
            self.chk_motor = ttk.Checkbutton(
                bar, text="启动马达（取消=电机禁转测试版）", variable=self.motor_var
            )
            self.chk_motor.pack(side="left", padx=(8, 0))
            # 路线镜像选项：默认不勾选 = 默认路线（2/4/6）；勾选 = 镜像路线（3/5/7）
            self.mirror_var = tk.BooleanVar(value=False)
            self.chk_mirror = ttk.Checkbutton(
                bar, text="镜像路线（3/5/7）", variable=self.mirror_var
            )
            self.chk_mirror.pack(side="left", padx=(10, 0))
            # 镜像交替选项：勾选后，每次「编译+烧录」成功自动切换 2/4/6 <-> 3/5/7
            self.alt_var = tk.BooleanVar(value=False)
            self.chk_alt = ttk.Checkbutton(
                bar, text="烧后交替", variable=self.alt_var
            )
            self.chk_alt.pack(side="left", padx=(10, 0))

            # 状态栏：辅助文字 #555，右侧「探针」状态与日志目录提示 #888。
            # 先按 side="bottom" 打包，保证窗口再矮也不会被日志区挤掉。
            status_frame = ttk.Frame(outer)
            status_frame.pack(side="bottom", fill="x", pady=(6, 0))
            self.status_var = tk.StringVar(value="就绪 — 请选择操作")
            self.status = ttk.Label(status_frame, textvariable=self.status_var, anchor="w", foreground="#555")
            self.status.pack(side="left", fill="x", expand=True)
            ttk.Label(status_frame, text="日志目录: build/tmp/", foreground="#888").pack(side="right")
            self.probe_var = tk.StringVar(value="探针：未探测")
            self.probe_label = ttk.Label(status_frame, textvariable=self.probe_var, foreground="#555")
            self.probe_label.pack(side="right", padx=(0, 14))

            # 日志区：白底 + 主色选中行（同参考界面配色）；高度随窗口伸缩（初始请求 12 行，不撑破最小窗口）
            log_box = ttk.LabelFrame(outer, text="日志", padding=(4, 4))
            log_box.pack(fill="both", expand=True)
            self.log = tk.Text(
                log_box,
                wrap="word",
                height=12,
                state="disabled",
                font=(family, 9),
                background="white",
                foreground="#222222",
                selectbackground=ACCENT,
                selectforeground="white",
                insertbackground="#222222",
                relief="flat",
                highlightthickness=0,
                padx=6,
                pady=4,
                undo=False,
            )
            scroll = ttk.Scrollbar(log_box, orient="vertical", command=self.log.yview)
            self.log.configure(yscrollcommand=scroll.set)
            scroll.pack(side="right", fill="y")
            self.log.pack(side="left", fill="both", expand=True)
            self.log.tag_configure("hdr", foreground=ACCENT)
            self.log.tag_configure("ok", foreground=ACCENT, font=(family, 9, "bold"))
            self.log.tag_configure("err", foreground="#C42B1C", font=(family, 9, "bold"))

        # ---- 日志 / 状态 ----
        def append_log(self, text):
            if text is None:
                text = ""
            tag = ""
            stripped = text.lstrip()
            if stripped.startswith(("[错误]", "[失败]", "[ERROR]", "--- ")):
                tag = "err"
            elif stripped.startswith(("[完成]", "[成功]", "[中断]")):
                tag = "ok"
            elif stripped.startswith(("===", "> ")):
                tag = "hdr"
            self.log.configure(state="normal")
            self.log.insert("end", text + "\n", tag)
            self.log.see("end")
            self.log.configure(state="disabled")

        def clear_log(self):
            self.log.configure(state="normal")
            self.log.delete("1.0", "end")
            self.log.configure(state="disabled")

        def _set_buttons(self, enabled):
            for b in self.buttons:
                try:
                    if enabled:
                        b.state(["!disabled"])
                    else:
                        b.state(["disabled"])
                except Exception:
                    pass
            for chk in (self.chk_motor, self.chk_mirror, self.chk_alt):
                try:
                    if enabled:
                        chk.state(["!disabled"])
                    else:
                        chk.state(["disabled"])
                except Exception:
                    pass

        # ---- 任务调度（后台线程 + 队列，UI 只在主线程更新）----
        def start_task(self, do_build, do_flash):
            if self.running:
                self.root.bell()
                return
            if do_build and do_flash:
                label = "编译 + 烧录"
            elif do_build:
                label = "仅编译"
            else:
                label = "仅烧录"
            motor_enable = bool(self.motor_var.get())
            route_mirror = bool(self.mirror_var.get())
            self._begin(label, ("task", do_build, do_flash, motor_enable, route_mirror))

        def start_probe(self):
            if self.running:
                self.root.bell()
                return
            self._begin("探测连接", ("probe",))

        def _begin(self, label, job):
            self.running = True
            self._done_handled = False
            self._set_buttons(False)
            self.clear_log()
            self.proc_box["proc"] = None
            self.status_var.set("正在执行：%s ..." % label)
            if job[0] == "probe":
                self.probe_var.set("探针：探测中…")
            self.append_log("===== %s  开始：%s  (%s) =====" % (time.strftime("%H:%M:%S"), label, ROOT))
            if job[0] == "task":
                motor_enable = job[3]
                route_mirror = job[4]
                self.append_log(
                    "[电机选项] 启动马达：%s → %s（CHAOX_MOTOR_DISABLE=%d）"
                    % ("勾选" if motor_enable else "未勾选（默认，安全）",
                       motor_state_label(0 if motor_enable else 1),
                       0 if motor_enable else 1)
                )
                self.append_log(
                    "[路线选项] 镜像路线：%s → %s（CHAOX_ROUTE_MIRROR=%d）"
                    % ("勾选" if route_mirror else "未勾选（默认）",
                       mirror_state_label(1 if route_mirror else 0),
                       1 if route_mirror else 0)
                )
            t = threading.Thread(target=self._worker, args=(job,), name="chaox-worker", daemon=True)
            t.start()

        def _worker(self, job):
            def on_line(s):
                self.queue.put(("line", s))

            rc = 0
            extra = None
            try:
                if job[0] == "probe":
                    rc, extra = probe_connection(on_line, self.proc_box)
                else:
                    _, do_build, do_flash, motor_enable, route_mirror = job
                    desired = 0 if motor_enable else 1
                    desired_mirror = 1 if route_mirror else 0
                    if do_build:
                        rc = build_elf(
                            on_line,
                            self.proc_box,
                            motor_enable=motor_enable,
                            route_mirror=route_mirror,
                        )
                    if rc == 0 and do_flash:
                        # 仅烧录时也按复选框意图校验现有固件电机与路线模式，防止烧错
                        rc = flash_elf(
                            on_line,
                            self.proc_box,
                            expected_motor=desired,
                            expected_mirror=desired_mirror,
                        )
            except Exception as exc:  # 线程内绝不静默丢失异常
                on_line("[错误] 执行过程中出现未预期异常: %r" % (exc,))
                rc = 1
            self.queue.put(("done", (job, rc, extra)))

        def _poll(self):
            try:
                while True:
                    kind, payload = self.queue.get_nowait()
                    if kind == "line":
                        self.append_log(payload)
                    elif kind == "done":
                        self._finish(*payload)
            except queue.Empty:
                pass
            try:
                self.root.after(50, self._poll)
            except Exception:
                pass

        def _finish(self, job, rc, extra=None):
            if self._done_handled:
                return
            self._done_handled = True
            self.running = False
            self.proc_box["proc"] = None
            self._set_buttons(True)

            if job[0] == "probe":
                if extra == "connected":
                    self.probe_var.set("探针：已连接")
                    msg = "成功：探针已连接，目标已识别（Cortex-M / SWD DPIDR）。"
                    title, popup = "chaox 烧录工具 — 探针已连接", messagebox.showinfo
                elif extra == "missing":
                    self.probe_var.set("探针：未连接")
                    msg = "失败：探针未连接（未找到 CMSIS-DAP 设备）。"
                    title, popup = "chaox 烧录工具 — 探针未连接", messagebox.showwarning
                else:
                    self.probe_var.set("探针：探测异常")
                    msg = "失败：探测异常（退出码 %s），详情见日志。" % rc
                    title, popup = "chaox 烧录工具 — 探测异常", messagebox.showerror
                self.status_var.set(msg)
                self.append_log("===== %s  结束：%s =====" % (time.strftime("%H:%M:%S"), msg))
                try:
                    popup(title, msg, parent=self.root)
                except Exception:
                    pass
                return

            _, do_build, do_flash, motor_enable, route_mirror = job
            if do_build and do_flash:
                label = "编译 + 烧录"
            elif do_build:
                label = "仅编译"
            else:
                label = "仅烧录"
            state = read_motor_state()
            mirror_state = read_mirror_state()
            if rc == 0:
                if do_flash and bool(self.alt_var.get()):
                    next_mirror = not route_mirror
                    self.mirror_var.set(next_mirror)
                    alt_note = "；已自动切换下次为：%s" % mirror_state_label(1 if next_mirror else 0)
                else:
                    alt_note = ""
                msg = "成功：%s 完成（退出码 0）；固件：%s / %s%s。" % (
                    label, motor_state_label(state), mirror_state_label(mirror_state), alt_note
                )
                self.status_var.set(msg)
                self.append_log("===== %s  结束：%s =====" % (time.strftime("%H:%M:%S"), msg))
                try:
                    messagebox.showinfo("chaox 烧录工具 — 成功", msg, parent=self.root)
                except Exception:
                    pass
            else:
                msg = "失败：%s 未通过（退出码 %s），详情见日志。" % (label, rc)
                self.status_var.set(msg)
                self.append_log("===== %s  结束：%s =====" % (time.strftime("%H:%M:%S"), msg))
                try:
                    messagebox.showerror("chaox 烧录工具 — 失败", msg, parent=self.root)
                except Exception:
                    pass

        def on_close(self):
            if self.running:
                try:
                    ok = messagebox.askyesno(
                        "chaox 烧录工具", "任务仍在运行，确定要退出并中止子进程吗？", parent=self.root
                    )
                except Exception:
                    ok = True
                if not ok:
                    return
                proc = self.proc_box.get("proc")
                if proc is not None and proc.poll() is None:
                    try:
                        proc.kill()
                    except Exception:
                        pass
            self.root.destroy()

    try:
        root = tk.Tk()
    except Exception as exc:
        sys.stderr.write(
            "[错误] 无法创建 tkinter 窗口（%r）。没有图形桌面时请用命令行: python flash.py --build-only / --no-build\n"
            % (exc,)
        )
        return 1

    # 主题与 DPI 缩放：与参考界面一致的 vista 原生主题 + 显式缩放
    try:
        ttk.Style(root).theme_use("vista")
    except Exception:
        pass
    try:
        root.tk.call("tk", "scaling", dpi_scale(root))
    except Exception:
        pass

    app = FlashApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.after(50, app._poll)
    try:
        root.update_idletasks()
        w, h = root.winfo_width(), root.winfo_height()
        x = max(0, (root.winfo_screenwidth() - w) // 2)
        y = max(0, (root.winfo_screenheight() - h) // 3)
        root.geometry("+%d+%d" % (x, y))
    except Exception:
        pass
    root.mainloop()
    return 0


# ---------------------------------------------------------------------------
# 命令行入口
# ---------------------------------------------------------------------------

def _print_line(text):
    print(text, flush=True)


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)

    for a in args:
        if a in ("-h", "--help"):
            _setup_console()
            print(HELP_TEXT)
            return 0
        if a not in ("--no-build", "--build-only", "--motor", "--no-motor", "--mirror", "--no-mirror", "--alternate", "--probe"):
            _setup_console()
            sys.stderr.write("未知参数: %s\n\n%s" % (a, HELP_TEXT))
            return 2

    saw_no_build = "--no-build" in args
    saw_build_only = "--build-only" in args
    saw_motor = "--motor" in args
    saw_no_motor = "--no-motor" in args
    saw_mirror = "--mirror" in args
    saw_no_mirror = "--no-mirror" in args
    saw_alternate = "--alternate" in args
    saw_probe = "--probe" in args

    _setup_console()
    if saw_no_build and saw_build_only:
        sys.stderr.write("[错误] --no-build 与 --build-only 不能同时使用（二者互相矛盾）。\n")
        return 2
    if saw_motor and saw_no_motor:
        sys.stderr.write("[错误] --motor 与 --no-motor 不能同时使用（二者互相矛盾）。\n")
        return 2
    if (saw_mirror and saw_no_mirror) or (saw_alternate and (saw_mirror or saw_no_mirror)):
        sys.stderr.write("[错误] --mirror / --no-mirror / --alternate 不能同时使用。\n")
        return 2
    if saw_alternate and saw_no_build:
        sys.stderr.write("[错误] --alternate 需要切换路线并重新编译，不能与 --no-build 同用。\n")
        return 2
    if saw_probe and (saw_no_build or saw_build_only or saw_motor or saw_no_motor or saw_mirror or saw_no_mirror or saw_alternate):
        sys.stderr.write("[错误] --probe 只用于探测连接，不能与构建/烧录/模式参数同用。\n")
        return 2

    if not args:
        # 默认：tkinter GUI
        return run_gui()

    if saw_probe:
        print("chaox 探针/目标连接探测（命令行）  仓库: %s" % ROOT, flush=True)
        rc, state = probe_connection(_print_line)
        if rc == 0:
            print("\n[成功] 探针已连接，目标已识别。", flush=True)
        elif state == "missing":
            print("\n[失败] 探针未连接（未找到 CMSIS-DAP 设备）。退出码 %d" % rc, flush=True)
        else:
            print("\n[失败] 探测异常（退出码 %d），详情见上方日志。" % rc, flush=True)
        return rc

    do_build = not saw_no_build
    do_flash = not saw_build_only
    motor_enable = saw_motor  # 默认 --no-motor（不勾选，安全）
    if saw_alternate:
        cur_mirror = read_mirror_state()
        route_mirror = (cur_mirror != 1)  # 当前是 0(2/4/6) 或未知 -> 切 1(3/5/7)；当前是 1(3/5/7) -> 切 0(2/4/6)
        print("[交替模式] 当前固件路线：%s → 本次切换为：%s"
              % (mirror_state_label(cur_mirror), mirror_state_label(1 if route_mirror else 0)), flush=True)
    else:
        route_mirror = saw_mirror  # 默认 --no-mirror（默认路线 2/4/6）
    print("chaox 构建/烧录工具（命令行）  仓库: %s" % ROOT, flush=True)

    rc = 0
    if do_build:
        rc = build_elf(_print_line, motor_enable=motor_enable, route_mirror=route_mirror)
        if rc != 0:
            print("\n[失败] 构建未通过，已停止（不烧录）。退出码 %d" % rc, flush=True)
            return rc
    if do_flash:
        # 显式给了模式参数，或刚刚构建过：校验现有固件与期望模式一致；纯 --no-build 未指定则只报告实际模式
        expected = (0 if motor_enable else 1) if (saw_motor or saw_no_motor or do_build) else None
        expected_mirror = (1 if route_mirror else 0) if (saw_mirror or saw_no_mirror or saw_alternate or do_build) else None
        rc = flash_elf(_print_line, expected_motor=expected, expected_mirror=expected_mirror)
        if rc != 0:
            print("\n[失败] 烧录未通过。退出码 %d" % rc, flush=True)
            return rc

    state = read_motor_state()
    mirror_state = read_mirror_state()
    want = 0 if motor_enable else 1
    want_mirror = 1 if route_mirror else 0
    if do_build and do_flash:
        print("\n[成功] 构建 + 烧录全部完成。电机：%s（CHAOX_MOTOR_DISABLE=%d） | 路线：%s（CHAOX_ROUTE_MIRROR=%d）。"
              % (motor_state_label(state), want, mirror_state_label(mirror_state), want_mirror), flush=True)
    elif do_build:
        print("\n[成功] 仅构建完成（未烧录）。电机：%s（CHAOX_MOTOR_DISABLE=%d） | 路线：%s（CHAOX_ROUTE_MIRROR=%d）。"
              % (motor_state_label(state), want, mirror_state_label(mirror_state), want_mirror), flush=True)
    else:
        print("\n[成功] 仅烧录完成。电机：%s（CHAOX_MOTOR_DISABLE=%s） | 路线：%s（CHAOX_ROUTE_MIRROR=%s）。"
              % (motor_state_label(state), "未知" if state is None else state,
                 mirror_state_label(mirror_state), "未知" if mirror_state is None else mirror_state), flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.stderr.write("\n[中断] 用户取消。\n")
        sys.exit(130)
