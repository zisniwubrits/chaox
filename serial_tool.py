#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""chaox 串口探测与多轮日志记录工具（tkinter GUI + 可选命令行探测）。

用法（推荐使用系统 python）:
    python serial_tool.py                   # 打开 GUI（默认）
    python serial_tool.py --list            # 命令行（无界面）：探测并打印当前可用串口
    python serial_tool.py -h / --help       # 帮助

说明:
  * 推荐直接使用系统 python serial_tool.py 启动；脚本会自动加载 .venv 的 site-packages 复用 pyserial。
  * 仅只读监听串口，绝不向串口发送任何数据，避免干扰小车控制。
  * 依赖 Python 标准库（tkinter / threading / queue / datetime / pathlib 等）与 pyserial。
  * 日志默认写入仓库内 build/tmp/serial-YYYYMMDD-HHMMSS-mmm.log，不写工作区外或 %TEMP%。
  * 适配蓝牙串口多轮测试：支持断线自动重连（默认开启，约 1 秒重试）、
    新一轮分隔标记（=== RUN N (时间) ===）与人工备注（[NOTE][RUN N] ...）。
"""

from datetime import datetime
from pathlib import Path
import queue
import re
import sys
import threading
import time

# ---------------------------------------------------------------------------
# 常量与路径
# ---------------------------------------------------------------------------

ROOT = Path(__file__).resolve().parent
LOG_DIR = ROOT / "build" / "tmp"


def _ensure_venv_site_packages():
    """若仓库 .venv 存在，将其 site-packages 加入 sys.path，便于系统 python 直接复用 pyserial。"""
    venv_site = ROOT / ".venv" / "Lib" / "site-packages"
    if venv_site.is_dir():
        site_str = str(venv_site)
        if not any(p.lower() == site_str.lower() for p in sys.path):
            sys.path.append(site_str)


_ensure_venv_site_packages()
DEFAULT_PORT = "COM15"
DEFAULT_BAUDRATE = 115200
BAUDRATE_CHOICES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
RECONNECT_INTERVAL_S = 1.0
READ_TIMEOUT_S = 0.1
PARTIAL_FLUSH_S = 0.25
MAX_UI_LINES = 20000

HELP_TEXT = """\
chaox 串口探测与多轮日志记录工具（tkinter GUI + 命令行探测）

用法:
  python serial_tool.py              打开 GUI（默认，推荐直接使用系统 python）
  python serial_tool.py --list       命令行：探测并列出当前可用串口
  python serial_tool.py -h, --help   显示本帮助

功能:
  * 串口探测：列出可用串口的 COM 口、描述与 HWID，默认波特率 115200，存在 COM15 时自动选中。
  * 只读监听：后台线程安全读取串口并实时显示，不向串口写入任何数据。
  * 自动重连：默认勾选断线自动重连（约 1 秒重试），适配蓝牙串口多轮测试。
  * 多轮日志：默认写入 build/tmp/serial-YYYYMMDD-HHMMSS-mmm.log，带 [HH:MM:SS.mmm] 时间戳，
              支持「新一轮 (RUN +1)」分隔标记与「写入备注」。

示例（PowerShell，仓库根，推荐使用系统 python）:
  python serial_tool.py
  python serial_tool.py --list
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


def _setup_console():
    """Windows 下避免控制台编码问题：输出统一 UTF-8 + replace。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def format_timestamp(now=None):
    """返回本地时间戳字符串 [HH:MM:SS.mmm]。"""
    dt = now if now is not None else datetime.now()
    return "[%s.%03d]" % (dt.strftime("%H:%M:%S"), dt.microsecond // 1000)


def format_run_marker(run_no, now=None):
    """返回多轮分隔标记：=== RUN N (YYYY-MM-DD HH:MM:SS) ===。"""
    dt = now if now is not None else datetime.now()
    return "=== RUN %d (%s) ===" % (run_no, dt.strftime("%Y-%m-%d %H:%M:%S"))


def format_note_line(run_no, note_text, now=None):
    """返回带时间戳的备注行：[HH:MM:SS.mmm] [NOTE][RUN N] <内容>。"""
    return "%s [NOTE][RUN %d] %s" % (format_timestamp(now), run_no, note_text)


def make_log_path(now=None):
    """生成工作区内 build/tmp/serial-YYYYMMDD-HHMMSS-mmm.log 路径。"""
    dt = now if now is not None else datetime.now()
    return LOG_DIR / ("serial-%s-%03d.log" % (dt.strftime("%Y%m%d-%H%M%S"), dt.microsecond // 1000))


def _port_sort_key(port_info):
    """按 COM 编号自然排序（COM2 排在 COM15 前面）。"""
    dev = str(port_info.get("device", "")).upper()
    m = re.match(r"^COM(\d+)$", dev)
    if m:
        return (0, int(m.group(1)), dev)
    return (1, 0, dev)


# ---------------------------------------------------------------------------
# 串口探测（无界面亦可直接调用）
# ---------------------------------------------------------------------------

def list_serial_ports():
    """使用 serial.tools.list_ports.comports() 探测所有可用串口。

    返回字典列表，每项包含:
      - device: COM 口（如 "COM15"）
      - description: 设备描述
      - hwid: 硬件 ID
    """
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError("缺少 pyserial 依赖，请在 .venv 中安装 pyserial。") from exc

    result = []
    for port in list_ports.comports():
        result.append(
            {
                "device": port.device or "",
                "description": port.description or "",
                "hwid": port.hwid or "",
            }
        )
    result.sort(key=_port_sort_key)
    return result


def pick_default_port(ports, current=None):
    """选择默认串口：优先 COM15，其次保留当前仍存在的端口，否则第一个。"""
    devices = [p["device"] for p in ports if p.get("device")]
    if not devices:
        return ""
    for dev in devices:
        if dev.upper() == DEFAULT_PORT:
            return dev
    if current:
        for dev in devices:
            if dev.upper() == str(current).upper():
                return dev
    return devices[0]


# ---------------------------------------------------------------------------
# 后台只读串口监听线程
# ---------------------------------------------------------------------------

class SerialReaderWorker:
    """后台线程只读监听串口，支持断线自动重连；绝不向串口发送数据。"""

    def __init__(self, port, baudrate, auto_reconnect_fn, event_queue):
        self.port = port
        self.baudrate = baudrate
        self.auto_reconnect_fn = auto_reconnect_fn
        self.event_queue = event_queue
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._ser = None
        self._thread = None

    def start(self):
        self._thread = threading.Thread(
            target=self._run,
            name="chaox-serial-reader",
            daemon=True,
        )
        self._thread.start()

    def stop(self, join_timeout=2.0):
        self._stop_event.set()
        self._close_serial()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=join_timeout)

    def _emit(self, kind, payload):
        try:
            self.event_queue.put((kind, payload))
        except Exception:
            pass

    def _close_serial(self):
        with self._lock:
            ser = self._ser
            self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _sleep_interruptible(self, seconds):
        deadline = time.monotonic() + seconds
        while not self._stop_event.is_set():
            remain = deadline - time.monotonic()
            if remain <= 0:
                return
            time.sleep(min(0.1, remain))

    def _run(self):
        try:
            import serial
        except ImportError as exc:
            self._emit("error", "无法导入 pyserial：%s" % exc)
            self._emit("stopped", "缺少 pyserial")
            return

        attempt = 0
        while not self._stop_event.is_set():
            attempt += 1
            try:
                ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=READ_TIMEOUT_S,
                )
            except (serial.SerialException, OSError) as exc:
                if self._stop_event.is_set():
                    break
                if self.auto_reconnect_fn():
                    self._emit(
                        "status",
                        ("reconnecting", "连接 %s 失败（第 %d 次），%.0f 秒后重试…"
                         % (self.port, attempt, RECONNECT_INTERVAL_S)),
                    )
                    if attempt == 1 or attempt % 5 == 0:
                        self._emit(
                            "sys",
                            "打开 %s 失败（第 %d 次）：%s；将在 %.0f 秒后自动重连"
                            % (self.port, attempt, exc, RECONNECT_INTERVAL_S),
                        )
                    self._sleep_interruptible(RECONNECT_INTERVAL_S)
                    continue
                self._emit("error", "无法打开串口 %s @ %d：%s" % (self.port, self.baudrate, exc))
                self._emit("stopped", "连接失败")
                return

            with self._lock:
                if self._stop_event.is_set():
                    try:
                        ser.close()
                    except Exception:
                        pass
                    break
                self._ser = ser

            attempt = 0
            self._emit("status", ("connected", "已连接：%s @ %d（只读监听）" % (self.port, self.baudrate)))
            self._emit("sys", "串口已连接：%s @ %d（只读模式，不发送数据）" % (self.port, self.baudrate))

            buf = bytearray()
            last_rx_time = time.monotonic()
            disconnected_reason = None

            try:
                while not self._stop_event.is_set():
                    waiting = 0
                    try:
                        waiting = ser.in_waiting
                    except (serial.SerialException, OSError) as exc:
                        disconnected_reason = str(exc)
                        break

                    try:
                        chunk = ser.read(waiting if waiting > 0 else 1)
                    except (serial.SerialException, OSError) as exc:
                        disconnected_reason = str(exc)
                        break

                    now_mono = time.monotonic()
                    if chunk:
                        buf.extend(chunk)
                        last_rx_time = now_mono
                        # 按 \r\n、\n、\r 拆分完整行
                        while True:
                            idx_n = buf.find(b"\n")
                            idx_r = buf.find(b"\r")
                            if idx_n == -1 and idx_r == -1:
                                break
                            if idx_r != -1 and (idx_n == -1 or idx_r < idx_n):
                                # 若 \r 在缓冲区末尾，先等下一包判断是不是 \r\n
                                if idx_r == len(buf) - 1:
                                    break
                                raw_line = bytes(buf[:idx_r])
                                if buf[idx_r + 1] == ord("\n"):
                                    del buf[: idx_r + 2]
                                else:
                                    del buf[: idx_r + 1]
                            else:
                                raw_line = bytes(buf[:idx_n])
                                del buf[: idx_n + 1]
                            text = raw_line.decode("utf-8", errors="replace")
                            self._emit("rx", (format_timestamp(), text))
                    elif buf and (now_mono - last_rx_time) >= PARTIAL_FLUSH_S:
                        # 超过静默时间仍无换行符，刷出残余内容
                        raw_line = bytes(buf).rstrip(b"\r")
                        buf.clear()
                        if raw_line:
                            text = raw_line.decode("utf-8", errors="replace")
                            self._emit("rx", (format_timestamp(), text))
            finally:
                if buf:
                    raw_line = bytes(buf).rstrip(b"\r\n")
                    buf.clear()
                    if raw_line:
                        text = raw_line.decode("utf-8", errors="replace")
                        self._emit("rx", (format_timestamp(), text))
                self._close_serial()

            if self._stop_event.is_set():
                break

            if self.auto_reconnect_fn():
                self._emit(
                    "status",
                    ("reconnecting", "串口 %s 已断开，%.0f 秒后自动重连…" % (self.port, RECONNECT_INTERVAL_S)),
                )
                self._emit(
                    "sys",
                    "串口断开（%s），%.0f 秒后尝试自动重连…"
                    % (disconnected_reason or "连接中断", RECONNECT_INTERVAL_S),
                )
                self._sleep_interruptible(RECONNECT_INTERVAL_S)
                continue

            self._emit("error", "串口 %s 已断开：%s" % (self.port, disconnected_reason or "连接中断"))
            self._emit("stopped", "连接中断")
            return

        self._emit("stopped", "用户断开")


# ---------------------------------------------------------------------------
# tkinter GUI
# ---------------------------------------------------------------------------

def dpi_scale(root):
    """Tk 的缩放系数（像素/磅），对齐 flash.py。"""
    try:
        return max(1.0, float(root.winfo_fpixels("1i")) / 72.0)
    except Exception:
        return 1.333


def run_gui():
    """启动 tkinter GUI。返回进程退出码（窗口关闭 = 0）。"""
    try:
        import tkinter as tk
        from tkinter import font as tkfont
        from tkinter import messagebox, ttk
    except Exception as exc:
        sys.stderr.write("[错误] 无法导入 tkinter（%r）。请使用自带 Tk 的 Python。\n" % (exc,))
        return 1

    ACCENT = "#005FB8"
    FONT_FAMILY = "Microsoft YaHei UI"

    class SerialToolApp:
        def __init__(self, root):
            self.root = root
            self.queue = queue.Queue()
            self.worker = None
            self.connected = False
            self.ports = []
            self.run_no = 1
            self.log_fh = None
            self.log_path = None
            self._ui_line_count = 0

            root.title("chaox 串口探测与多轮日志记录工具")
            root.geometry("980x680")
            root.minsize(760, 520)

            families = set(tkfont.families(root))
            family = FONT_FAMILY if FONT_FAMILY in families else "Microsoft YaHei"
            for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont", "TkCaptionFont"):
                try:
                    tkfont.nametofont(name, root=root).configure(family=family, size=9)
                except tk.TclError:
                    pass
            self._font_family = family

            outer = ttk.Frame(root, padding=(8, 6))
            outer.pack(fill="both", expand=True)

            # 顶部标题
            ttk.Label(
                outer,
                text="chaox 串口探测与多轮日志工具",
                font=(family, 9, "bold"),
                foreground=ACCENT,
            ).pack(anchor="w")
            ttk.Label(
                outer,
                text="只读监听 · 蓝牙串口自动重连 · 多轮 RUN 分隔与人工备注 · 日志写入 build/tmp/",
                foreground="#555",
            ).pack(anchor="w", pady=(0, 4))

            # 1) 串口探测与连接控制区
            ctrl_box = ttk.LabelFrame(outer, text="串口连接与探测", padding=(6, 4))
            ctrl_box.pack(fill="x", pady=(0, 4))

            row1 = ttk.Frame(ctrl_box)
            row1.pack(fill="x", pady=(0, 4))

            ttk.Label(row1, text="串口：", foreground="#555").pack(side="left")
            self.port_var = tk.StringVar(value="")
            self.cmb_port = ttk.Combobox(row1, textvariable=self.port_var, width=14, state="readonly")
            self.cmb_port.pack(side="left", padx=(0, 8))

            ttk.Label(row1, text="波特率：", foreground="#555").pack(side="left")
            self.baud_var = tk.StringVar(value=str(DEFAULT_BAUDRATE))
            self.cmb_baud = ttk.Combobox(
                row1,
                textvariable=self.baud_var,
                values=[str(b) for b in BAUDRATE_CHOICES],
                width=10,
            )
            self.cmb_baud.pack(side="left", padx=(0, 8))

            self.btn_refresh = ttk.Button(row1, text="刷新串口", command=self.refresh_ports)
            self.btn_refresh.pack(side="left", padx=(0, 6))

            self.btn_connect = ttk.Button(row1, text="连接", command=self.toggle_connect)
            self.btn_connect.pack(side="left", padx=(0, 10))

            self.auto_reconnect_var = tk.BooleanVar(value=True)
            self.chk_reconnect = ttk.Checkbutton(
                row1,
                text="断线自动重连（约 1 秒重试）",
                variable=self.auto_reconnect_var,
            )
            self.chk_reconnect.pack(side="left", padx=(0, 10))

            self.port_count_var = tk.StringVar(value="探测状态：未探测")
            ttk.Label(row1, textvariable=self.port_count_var, foreground="#555").pack(side="right")

            # 探测到的串口列表（COM 口 / 描述 / HWID）
            tree_frame = ttk.Frame(ctrl_box)
            tree_frame.pack(fill="x")
            self.port_tree = ttk.Treeview(
                tree_frame,
                columns=("device", "description", "hwid"),
                show="headings",
                height=4,
                selectmode="browse",
            )
            self.port_tree.heading("device", text="COM 口")
            self.port_tree.heading("description", text="描述")
            self.port_tree.heading("hwid", text="HWID")
            self.port_tree.column("device", width=90, minwidth=70, stretch=False)
            self.port_tree.column("description", width=340, minwidth=180, stretch=True)
            self.port_tree.column("hwid", width=420, minwidth=200, stretch=True)
            tree_scroll = ttk.Scrollbar(tree_frame, orient="vertical", command=self.port_tree.yview)
            self.port_tree.configure(yscrollcommand=tree_scroll.set)
            tree_scroll.pack(side="right", fill="y")
            self.port_tree.pack(side="left", fill="x", expand=True)
            self.port_tree.bind("<<TreeviewSelect>>", self._on_tree_select)

            # 2) 多轮日志与备注控制区
            run_box = ttk.LabelFrame(outer, text="多轮日志与备注", padding=(6, 4))
            run_box.pack(fill="x", pady=(0, 4))

            log_row = ttk.Frame(run_box)
            log_row.pack(fill="x", pady=(0, 4))

            self.log_enable_var = tk.BooleanVar(value=True)
            self.chk_log = ttk.Checkbutton(
                log_row,
                text="记录日志",
                variable=self.log_enable_var,
                command=self._on_toggle_log,
            )
            self.chk_log.pack(side="left", padx=(0, 10))

            self.run_label_var = tk.StringVar(value="当前轮次：RUN 1")
            ttk.Label(
                log_row,
                textvariable=self.run_label_var,
                font=(family, 9, "bold"),
                foreground=ACCENT,
            ).pack(side="left", padx=(0, 8))

            self.btn_next_run = ttk.Button(log_row, text="新一轮 (RUN +1)", command=self.next_run)
            self.btn_next_run.pack(side="left", padx=(0, 12))

            self.pause_scroll_var = tk.BooleanVar(value=False)
            ttk.Checkbutton(log_row, text="暂停滚动", variable=self.pause_scroll_var).pack(side="left", padx=(0, 8))

            ttk.Button(log_row, text="清空显示", command=self.clear_display).pack(side="left")

            self.log_path_var = tk.StringVar(value="日志文件：未开启（连接时自动创建）")
            ttk.Label(log_row, textvariable=self.log_path_var, foreground="#555").pack(side="right")

            note_row = ttk.Frame(run_box)
            note_row.pack(fill="x")
            ttk.Label(note_row, text="备注：", foreground="#555").pack(side="left")
            self.note_var = tk.StringVar(value="")
            self.ent_note = ttk.Entry(note_row, textvariable=self.note_var)
            self.ent_note.pack(side="left", fill="x", expand=True, padx=(0, 6))
            self.ent_note.bind("<Return>", lambda _e: self.write_note())
            self.btn_note = ttk.Button(note_row, text="写入备注", command=self.write_note)
            self.btn_note.pack(side="left")

            # 3) 底部状态栏（先打包 bottom，避免窗口缩小时被挤掉）
            status_frame = ttk.Frame(outer)
            status_frame.pack(side="bottom", fill="x", pady=(6, 0))
            self.status_var = tk.StringVar(value="就绪 — 请选择串口后点击「连接」")
            ttk.Label(status_frame, textvariable=self.status_var, anchor="w", foreground="#555").pack(
                side="left", fill="x", expand=True
            )
            ttk.Label(status_frame, text="日志目录: build/tmp/ | 只读监听", foreground="#888").pack(side="right")

            # 4) 实时接收区
            rx_box = ttk.LabelFrame(outer, text="串口接收（只读）", padding=(4, 4))
            rx_box.pack(fill="both", expand=True)
            self.text = tk.Text(
                rx_box,
                wrap="word",
                height=14,
                state="disabled",
                font=("Consolas", 9),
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
            rx_scroll = ttk.Scrollbar(rx_box, orient="vertical", command=self.text.yview)
            self.text.configure(yscrollcommand=rx_scroll.set)
            rx_scroll.pack(side="right", fill="y")
            self.text.pack(side="left", fill="both", expand=True)

            self.text.tag_configure("run", foreground=ACCENT, font=(family, 9, "bold"))
            self.text.tag_configure("note", foreground="#107C10", font=(family, 9, "bold"))
            self.text.tag_configure("sys", foreground="#666666")
            self.text.tag_configure("err", foreground="#C42B1C", font=(family, 9, "bold"))

            # 启动时自动探测一次串口
            self.refresh_ports(initial=True)

        # ---- 串口探测 ----
        def refresh_ports(self, initial=False):
            current = self.port_var.get().strip()
            try:
                ports = list_serial_ports()
            except Exception as exc:
                self.ports = []
                self.port_count_var.set("探测状态：失败")
                self._append_ui("%s [错误] 串口探测失败：%s" % (format_timestamp(), exc), tag="err")
                return

            self.ports = ports
            for item in self.port_tree.get_children():
                self.port_tree.delete(item)
            for p in ports:
                self.port_tree.insert("", "end", iid=p["device"], values=(p["device"], p["description"], p["hwid"]))

            devices = [p["device"] for p in ports if p.get("device")]
            self.cmb_port["values"] = devices
            chosen = pick_default_port(ports, current=current)
            self.port_var.set(chosen)
            if chosen and self.port_tree.exists(chosen):
                self.port_tree.selection_set(chosen)
                self.port_tree.see(chosen)

            if ports:
                extra = "（已自动选中 %s）" % DEFAULT_PORT if chosen.upper() == DEFAULT_PORT else ""
                self.port_count_var.set("探测状态：共 %d 个串口%s" % (len(ports), extra))
                if not initial:
                    self._append_ui(
                        "%s [系统] 已刷新串口列表，发现 %d 个：%s"
                        % (format_timestamp(), len(ports), ", ".join(devices)),
                        tag="sys",
                    )
            else:
                self.port_count_var.set("探测状态：未发现可用串口")
                if not initial:
                    self._append_ui("%s [系统] 已刷新串口列表，未发现可用串口。" % format_timestamp(), tag="sys")

        def _on_tree_select(self, _event=None):
            if self.connected:
                return
            sel = self.port_tree.selection()
            if sel:
                self.port_var.set(sel[0])

        # ---- 日志文件管理 ----
        def _open_log_file(self, port, baudrate):
            self._close_log_file()
            try:
                LOG_DIR.mkdir(parents=True, exist_ok=True)
                path = make_log_path()
                fh = open(path, "a", encoding="utf-8", errors="replace", newline="\n")
            except OSError as exc:
                self.log_path = None
                self.log_fh = None
                self.log_path_var.set("日志文件：创建失败")
                self._append_ui("%s [错误] 无法创建日志文件：%s" % (format_timestamp(), exc), tag="err")
                return
            self.log_path = path
            self.log_fh = fh
            self.log_path_var.set("日志文件：%s" % _rel(path))
            self._write_log_line("# chaox serial_tool log | port=%s baud=%d | start=%s"
                                 % (port, baudrate, datetime.now().strftime("%Y-%m-%d %H:%M:%S")))
            marker = format_run_marker(self.run_no)
            self._write_log_line(marker)
            self._append_ui(marker, tag="run")

        def _write_log_line(self, line):
            if self.log_fh is None:
                return
            try:
                self.log_fh.write(line + "\n")
                self.log_fh.flush()
            except OSError as exc:
                self._append_ui("%s [错误] 写入日志失败：%s" % (format_timestamp(), exc), tag="err")
                self._close_log_file()

        def _close_log_file(self):
            fh = self.log_fh
            self.log_fh = None
            if fh is not None:
                try:
                    fh.flush()
                    fh.close()
                except OSError:
                    pass
            if self.log_path is not None:
                self.log_path_var.set("上次日志：%s（已关闭）" % _rel(self.log_path))
            else:
                self.log_path_var.set("日志文件：未开启")

        def _on_toggle_log(self):
            if not self.connected:
                if self.log_enable_var.get():
                    self.log_path_var.set("日志文件：连接时自动创建")
                else:
                    self.log_path_var.set("日志文件：已关闭")
                return
            if self.log_enable_var.get():
                port = self.port_var.get().strip() or "UNKNOWN"
                try:
                    baud = int(self.baud_var.get().strip())
                except ValueError:
                    baud = DEFAULT_BAUDRATE
                self._open_log_file(port, baud)
                self._append_ui(
                    "%s [系统] 已开启日志记录：%s" % (format_timestamp(), _rel(self.log_path) if self.log_path else ""),
                    tag="sys",
                )
            else:
                self._write_log_line("%s [SYS] 手动停止日志记录" % format_timestamp())
                self._close_log_file()
                self._append_ui("%s [系统] 已停止日志记录。" % format_timestamp(), tag="sys")

        # ---- 连接 / 断开 ----
        def _set_conn_controls(self, connected):
            state_combo = "disabled" if connected else "readonly"
            state_baud = "disabled" if connected else "normal"
            self.cmb_port.configure(state=state_combo)
            self.cmb_baud.configure(state=state_baud)
            self.btn_refresh.configure(state="disabled" if connected else "normal")
            self.btn_connect.configure(text="断开" if connected else "连接")

        def toggle_connect(self):
            if self.connected:
                self.disconnect()
            else:
                self.connect()

        def connect(self):
            port = self.port_var.get().strip()
            if not port:
                messagebox.showwarning("chaox 串口工具", "请先选择一个可用串口（可点击「刷新串口」）。", parent=self.root)
                return
            try:
                baudrate = int(self.baud_var.get().strip())
                if baudrate <= 0:
                    raise ValueError("波特率必须为正整数")
            except ValueError:
                messagebox.showwarning("chaox 串口工具", "波特率无效，请输入正整数（例如 115200）。", parent=self.root)
                return

            self.connected = True
            self._set_conn_controls(True)
            self.status_var.set("正在连接 %s @ %d …" % (port, baudrate))

            if self.log_enable_var.get():
                self._open_log_file(port, baudrate)
            else:
                self.log_path_var.set("日志文件：已关闭")

            self.worker = SerialReaderWorker(
                port=port,
                baudrate=baudrate,
                auto_reconnect_fn=lambda: bool(self.auto_reconnect_var.get()),
                event_queue=self.queue,
            )
            self.worker.start()

        def disconnect(self):
            if not self.connected and self.worker is None:
                return
            self.status_var.set("正在断开串口…")
            worker = self.worker
            self.worker = None
            if worker is not None:
                worker.stop(join_timeout=2.0)
            self.connected = False
            self._set_conn_controls(False)
            ts = format_timestamp()
            self._write_log_line("%s [SYS] 串口已断开" % ts)
            self._close_log_file()
            self._append_ui("%s [系统] 已断开串口连接。" % ts, tag="sys")
            self.status_var.set("已断开")

        # ---- 多轮分隔与备注 ----
        def next_run(self):
            self.run_no += 1
            self.run_label_var.set("当前轮次：RUN %d" % self.run_no)
            marker = format_run_marker(self.run_no)
            self._write_log_line(marker)
            self._append_ui(marker, tag="run")

        def write_note(self):
            text = self.note_var.get().strip()
            if not text:
                self.root.bell()
                return
            line = format_note_line(self.run_no, text)
            self._write_log_line(line)
            self._append_ui(line, tag="note")
            self.note_var.set("")

        # ---- 文本框显示 ----
        def clear_display(self):
            self.text.configure(state="normal")
            self.text.delete("1.0", "end")
            self.text.configure(state="disabled")
            self._ui_line_count = 0

        def _append_ui(self, line, tag=""):
            self.text.configure(state="normal")
            self.text.insert("end", line + "\n", tag)
            self._ui_line_count += 1
            if self._ui_line_count > MAX_UI_LINES:
                trim = self._ui_line_count - MAX_UI_LINES
                self.text.delete("1.0", "%d.0" % (trim + 1))
                self._ui_line_count = MAX_UI_LINES
            if not self.pause_scroll_var.get():
                self.text.see("end")
            self.text.configure(state="disabled")

        # ---- 后台队列轮询 ----
        def _poll(self):
            batch = 0
            try:
                while batch < 200:
                    kind, payload = self.queue.get_nowait()
                    batch += 1
                    if kind == "rx":
                        ts, text = payload
                        line = "%s %s" % (ts, text)
                        self._write_log_line(line)
                        self._append_ui(line)
                    elif kind == "sys":
                        line = "%s [SYS] %s" % (format_timestamp(), payload)
                        self._write_log_line(line)
                        self._append_ui(line, tag="sys")
                    elif kind == "error":
                        line = "%s [ERR] %s" % (format_timestamp(), payload)
                        self._write_log_line(line)
                        self._append_ui(line, tag="err")
                    elif kind == "status":
                        _state, msg = payload
                        self.status_var.set(msg)
                    elif kind == "stopped":
                        if self.connected:
                            self.connected = False
                            self.worker = None
                            self._set_conn_controls(False)
                            self._write_log_line("%s [SYS] 监听结束：%s" % (format_timestamp(), payload))
                            self._close_log_file()
                            self.status_var.set("已停止：%s" % payload)
            except queue.Empty:
                pass
            try:
                self.root.after(50, self._poll)
            except Exception:
                pass

        # ---- 安全退出 ----
        def on_close(self):
            worker = self.worker
            self.worker = None
            self.connected = False
            if worker is not None:
                worker.stop(join_timeout=2.0)
            if self.log_fh is not None:
                self._write_log_line("%s [SYS] 窗口关闭，结束日志" % format_timestamp())
                self._close_log_file()
            self.root.destroy()

    try:
        root = tk.Tk()
    except Exception as exc:
        sys.stderr.write("[错误] 无法创建 tkinter 窗口（%r）。\n" % (exc,))
        return 1

    try:
        ttk.Style(root).theme_use("vista")
    except Exception:
        pass
    try:
        root.tk.call("tk", "scaling", dpi_scale(root))
    except Exception:
        pass

    app = SerialToolApp(root)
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

def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    for a in args:
        if a in ("-h", "--help"):
            _setup_console()
            print(HELP_TEXT)
            return 0
        if a not in ("--list",):
            _setup_console()
            sys.stderr.write("未知参数: %s\n\n%s" % (a, HELP_TEXT))
            return 2

    _setup_console()
    if "--list" in args:
        try:
            ports = list_serial_ports()
        except Exception as exc:
            sys.stderr.write("[错误] %s\n" % exc)
            return 1
        if not ports:
            print("未发现可用串口。")
            return 0
        chosen = pick_default_port(ports)
        print("发现 %d 个可用串口（默认选中: %s）：" % (len(ports), chosen))
        for p in ports:
            mark = "*" if p["device"] == chosen else " "
            print(" %s %-8s | %s | %s" % (mark, p["device"], p["description"], p["hwid"]))
        return 0

    return run_gui()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.stderr.write("\n[中断] 用户取消。\n")
        sys.exit(130)
