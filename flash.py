#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""chaox 构建 / 烧录工具（tkinter GUI + 可选命令行）。

用法:
    python flash.py                 # 打开 GUI（默认）：按钮「编译+烧录」「仅烧录」「仅编译」
    python flash.py --build-only    # 命令行（无界面）：只构建，不烧录
    python flash.py --no-build      # 命令行（无界面）：不构建，直接烧录现有 build/Debug/chaox.elf
    python flash.py -h / --help     # 帮助

说明:
  * 只用 Python 标准库（tkinter / subprocess / pathlib / shutil / glob / os / sys / threading / queue / time）。
  * 构建：在仓库根执行 `cmake --build build/Debug`（cmake 取自 PATH），产物 build/Debug/chaox.elf。
  * 烧录：OpenOCD（CMSIS-DAP + target/stm32g4x.cfg），沿用仓库现役参数：
        -s <scripts> -f interface/cmsis-dap.cfg -f target/stm32g4x.cfg
        -c init -c "reset halt" -c "program build/Debug/chaox.elf verify" -c "reset run" -c shutdown
    OpenOCD 查找顺序：
        1) 环境变量 OPENOCD（openocd.exe 的路径，或其所在目录 / xPack 根目录）
        2) %LOCALAPPDATA%\\Microsoft\\WinGet\\Packages\\xpack-dev-tools.openocd-xpack_*\\xpack-openocd-*\\bin\\openocd.exe
        3) PATH 中的 openocd
    scripts 目录：探测 openocd.exe 上一级的 openocd/scripts 或 share/openocd/scripts。
  * 子进程输出统一按 UTF-8 解码（errors="replace"），同时写入 build/tmp/flash-build.log / flash-openocd.log。
  * 成功判据：构建退出码 0 且产物存在；烧录退出码 0 且输出同时包含 "Programming Finished" 与 "Verified OK"。
"""

import glob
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
TAIL_LINES = 30

HELP_TEXT = """\
chaox 构建 / 烧录工具（tkinter GUI + 命令行）

用法:
  python flash.py                 打开 GUI 窗口（默认）：按钮「编译+烧录」「仅烧录」「仅编译」
  python flash.py --build-only    命令行（无界面）：只执行 cmake --build build/Debug
  python flash.py --no-build      命令行（无界面）：不构建，直接用 OpenOCD 烧录现有 build/Debug/chaox.elf
  python flash.py -h, --help      显示本帮助

说明:
  * 默认行为 = 先构建再烧录；任一阶段失败即停止并返回非 0 退出码（成功返回 0）。
  * 构建: 在仓库根执行 `cmake --build build/Debug`（cmake 取自 PATH），产物 build/Debug/chaox.elf。
    若 build/Debug 尚未配置，请先在仓库根运行: cmake --preset Debug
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
  * 子进程输出按 UTF-8 解码（errors="replace"）；日志写到 build/tmp/flash-build.log 与 build/tmp/flash-openocd.log。
  * 只依赖 Python 3 标准库（GUI 需要自带 tkinter 的 Python；Windows 官方 / .venv 均自带）。

示例（PowerShell，仓库根）:
  .\\.venv\\Scripts\\python.exe flash.py                # 打开 GUI
  .\\.venv\\Scripts\\python.exe flash.py --build-only   # 只编译
  .\\.venv\\Scripts\\python.exe flash.py --no-build     # 只烧录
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

def build_elf(on_line, proc_box=None):
    """执行 `cmake --build build/Debug`。返回退出码（0 = 成功且产物存在）。"""
    cmake = find_cmake()
    if not cmake:
        on_line("[错误] 找不到 cmake：PATH 中没有 cmake 可执行文件。请安装 CMake 并把其 bin 目录加入 PATH。")
        on_line("[ERROR] cmake not found in PATH.")
        return 127

    on_line("")
    on_line("=== [1/2 构建] cmake --build %s ===" % BUILD_DIR)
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

    on_line("")
    on_line("[完成] 构建成功: %s (%d 字节)。日志: %s" % (_rel(ELF), size, _rel(BUILD_LOG)))
    return 0


def flash_elf(on_line, proc_box=None):
    """用 OpenOCD 烧录 build/Debug/chaox.elf。返回退出码（0 = 成功且看到两个成功标志）。"""
    try:
        size = ELF.stat().st_size if ELF.is_file() else 0
    except OSError:
        size = 0
    if size <= 0:
        on_line("[错误] 找不到固件 %s，已取消烧录（不会在没有 .elf 时硬烧）。" % _rel(ELF))
        on_line("        请先构建：python flash.py --build-only，或直接 python flash.py（编译+烧录）。")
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
    on_line("=== [2/2 烧录] OpenOCD（来源: %s）: %s ===" % (source, openocd_exe))
    on_line("=== [烧录] scripts: %s | 固件: %s (%d 字节) ===" % (scripts_dir, _rel(ELF), size))
    rc, lines = run_command(cmd, ROOT, FLASH_LOG, on_line, proc_box)

    text = "\n".join(lines)
    has_program = "Programming Finished" in text
    has_verify = "Verified OK" in text
    if rc == 0 and has_program and has_verify:
        on_line("")
        on_line("[完成] 烧录成功：Programming Finished + Verified OK（OpenOCD 退出码 0），已 reset run。")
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
    on_line("提示: 检查 CMSIS-DAP 探针是否插好、板子是否上电、SWD 接线；可先用 .venv\\Scripts\\pyocd.exe list 看探针是否枚举。")
    _emit_tail(on_line, lines, "OpenOCD 输出尾部")
    on_line("完整日志: %s" % _rel(FLASH_LOG))
    return rc if rc != 0 else 1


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
            self.buttons = (self.btn_both, self.btn_flash, self.btn_build)
            for b in self.buttons:
                b.pack(side="left", padx=(0, 6))

            # 日志区：白底 + 主色选中行（同参考界面配色）
            log_box = ttk.LabelFrame(outer, text="日志", padding=(4, 4))
            log_box.pack(fill="both", expand=True)
            self.log = tk.Text(
                log_box,
                wrap="word",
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

            # 状态栏：辅助文字 #555，右侧提示 #888
            status_frame = ttk.Frame(outer)
            status_frame.pack(fill="x", pady=(6, 0))
            self.status_var = tk.StringVar(value="就绪 — 请选择操作")
            self.status = ttk.Label(status_frame, textvariable=self.status_var, anchor="w", foreground="#555")
            self.status.pack(side="left", fill="x", expand=True)
            ttk.Label(status_frame, text="日志目录: build/tmp/", foreground="#888").pack(side="right")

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

        # ---- 任务调度（后台线程 + 队列，UI 只在主线程更新）----
        def start_task(self, do_build, do_flash):
            if self.running:
                self.root.bell()
                return
            self.running = True
            self._done_handled = False
            self._set_buttons(False)
            self.clear_log()
            self.proc_box["proc"] = None
            if do_build and do_flash:
                label = "编译 + 烧录"
            elif do_build:
                label = "仅编译"
            else:
                label = "仅烧录"
            self.status_var.set("正在执行：%s ..." % label)
            self.append_log("===== %s  开始：%s  (%s) =====" % (time.strftime("%H:%M:%S"), label, ROOT))
            t = threading.Thread(target=self._worker, args=(do_build, do_flash), name="chaox-worker", daemon=True)
            t.start()

        def _worker(self, do_build, do_flash):
            def on_line(s):
                self.queue.put(("line", s))

            rc = 0
            try:
                if do_build:
                    rc = build_elf(on_line, self.proc_box)
                if rc == 0 and do_flash:
                    rc = flash_elf(on_line, self.proc_box)
            except Exception as exc:  # 线程内绝不静默丢失异常
                on_line("[错误] 执行过程中出现未预期异常: %r" % (exc,))
                rc = 1
            self.queue.put(("done", (do_build, do_flash, rc)))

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

        def _finish(self, do_build, do_flash, rc):
            if self._done_handled:
                return
            self._done_handled = True
            self.running = False
            self.proc_box["proc"] = None
            self._set_buttons(True)
            if do_build and do_flash:
                label = "编译 + 烧录"
            elif do_build:
                label = "仅编译"
            else:
                label = "仅烧录"
            if rc == 0:
                msg = "成功：%s 完成（退出码 0）。" % label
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
        if a not in ("--no-build", "--build-only"):
            _setup_console()
            sys.stderr.write("未知参数: %s\n\n%s" % (a, HELP_TEXT))
            return 2

    saw_no_build = "--no-build" in args
    saw_build_only = "--build-only" in args
    if saw_no_build and saw_build_only:
        _setup_console()
        sys.stderr.write("[错误] --no-build 与 --build-only 不能同时使用（二者互相矛盾）。\n")
        return 2

    if not args:
        # 默认：tkinter GUI
        return run_gui()

    _setup_console()
    do_build = not saw_no_build
    do_flash = not saw_build_only
    print("chaox 构建/烧录工具（命令行）  仓库: %s" % ROOT, flush=True)

    rc = 0
    if do_build:
        rc = build_elf(_print_line)
        if rc != 0:
            print("\n[失败] 构建未通过，已停止（不烧录）。退出码 %d" % rc, flush=True)
            return rc
    if do_flash:
        rc = flash_elf(_print_line)
        if rc != 0:
            print("\n[失败] 烧录未通过。退出码 %d" % rc, flush=True)
            return rc

    if do_build and do_flash:
        print("\n[成功] 构建 + 烧录全部完成。", flush=True)
    elif do_build:
        print("\n[成功] 仅构建完成（未烧录）。", flush=True)
    else:
        print("\n[成功] 仅烧录完成。", flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.stderr.write("\n[中断] 用户取消。\n")
        sys.exit(130)
