#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 云台 PID 实时监视 / 调参工具（串口 + Tkinter 曲线）

数据源: 固件串口控制台 `mon 1` 输出的 20Hz CSV 流:
  $PID,t_ms,mpu_pitch,mpu_yaw,mpu_roll,att_count,nav_ok,
       hull_roll,hull_pitch,hull_yaw,
       ch1_en,ch1_nofb,ch1_tgt,ch1_meas,ch1_err,ch1_cmd,ch1_us,ch1_kp,ch1_ki,ch1_kd,ch1_fb,
       ch0_en,ch0_nofb,ch0_tgt,ch0_meas,ch0_err,ch0_cmd,ch0_us,ch0_kp,ch0_ki,ch0_kd,ch0_fb

  - mpu_*  : 云台 MPU6050 (Madgwick 100Hz), 云台 PID 闭环的反馈源
  - hull_* : 惯导模块 (船体方位), 仅显示
  - ch*_*  : gimbal 闭环状态 / PID 参数 / 反馈方向 / 当前舵机脉宽

用法(用系统 Python, 需 pyserial + tkinter):
  python tools/pid_monitor.py
  python tools/pid_monitor.py --port COM3 --baud 115200
"""

from __future__ import annotations

import argparse
import queue
import re
import sys
import threading
import time
from collections import deque
from typing import Dict, List, Optional, Tuple

import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial，请先执行: python -m pip install pyserial")
    sys.exit(1)


# ---------------------------------------------------------------------------
# 遥测解析
# ---------------------------------------------------------------------------
PID_PREFIX = "$PID,"
# 顺序与 main.c telemetry_task() 的 printf 严格对应
FIELD_NAMES = [
    "t_ms", "mpu_pitch", "mpu_yaw", "mpu_roll", "att_count", "nav_ok",
    "hull_roll", "hull_pitch", "hull_yaw",
    "ch1_en", "ch1_nofb", "ch1_tgt", "ch1_meas", "ch1_err", "ch1_cmd",
    "ch1_us", "ch1_kp", "ch1_ki", "ch1_kd", "ch1_fb",
    "ch0_en", "ch0_nofb", "ch0_tgt", "ch0_meas", "ch0_err", "ch0_cmd",
    "ch0_us", "ch0_kp", "ch0_ki", "ch0_kd", "ch0_fb",
]
INT_FIELDS = {
    "t_ms", "att_count", "nav_ok",
    "ch1_en", "ch1_nofb", "ch0_en", "ch0_nofb",
}
EXPECTED_FIELDS = len(FIELD_NAMES) + 1  # $PID + 31 个数值


def parse_pid_line(line: str) -> Optional[Dict[str, float]]:
    """从一行串口文本中解析 $PID CSV（容忍前面混入日志/提示符）。"""
    idx = line.find(PID_PREFIX)
    if idx < 0:
        return None
    text = line[idx:].strip()
    parts = text.split(",")
    if len(parts) < EXPECTED_FIELDS:
        return None
    vals = parts[1:EXPECTED_FIELDS]
    out: Dict[str, float] = {}
    try:
        for name, raw in zip(FIELD_NAMES, vals):
            raw = raw.strip()
            if not raw:
                return None
            out[name] = int(float(raw)) if name in INT_FIELDS else float(raw)
    except ValueError:
        return None
    return out


# ---------------------------------------------------------------------------
# 曲线缓存
# ---------------------------------------------------------------------------
class SeriesBuffer:
    def __init__(self, maxlen: int = 1500):
        self.t: deque = deque(maxlen=maxlen)
        self.tgt: deque = deque(maxlen=maxlen)
        self.meas: deque = deque(maxlen=maxlen)
        self.err: deque = deque(maxlen=maxlen)
        self.cmd: deque = deque(maxlen=maxlen)

    def clear(self) -> None:
        self.t.clear()
        self.tgt.clear()
        self.meas.clear()
        self.err.clear()
        self.cmd.clear()

    def append(self, t: float, tgt: float, meas: float, err: float, cmd: float) -> None:
        self.t.append(t)
        self.tgt.append(tgt)
        self.meas.append(meas)
        self.err.append(err)
        self.cmd.append(cmd)


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
class PidMonitorApp:
    BG = "#f8fafc"
    PANEL = "#ffffff"
    INK = "#1e293b"
    MUTED = "#64748b"
    GRID = "#e2e8f0"
    COLORS = {
        "tgt": "#2563eb",   # 蓝: 目标
        "meas": "#16a34a",  # 绿: 实测
        "err": "#ea580c",   # 橙: 误差
        "cmd": "#9333ea",   # 紫: 输出
    }
    WINDOW_SEC = 20.0

    def __init__(self, root: tk.Tk, port: str = "", baud: int = 115200):
        self.root = root
        self.root.title("ESP32-S3 云台 PID 实时监视 / 调参")
        self.root.geometry("1320x860")
        self.root.minsize(1040, 720)
        self.root.configure(bg=self.BG)
        self.root.option_add("*Font", ("Microsoft YaHei UI", 10))

        self.ser: Optional[serial.Serial] = None
        self.reader_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self.rx_queue: queue.Queue = queue.Queue()
        self.io_lock = threading.Lock()

        self.latest: Optional[Dict[str, float]] = None
        self.t0_ms: Optional[float] = None
        self.frames = 0
        self.selected_ch = tk.IntVar(value=1)
        self.bufs = {0: SeriesBuffer(), 1: SeriesBuffer()}
        self._last_plot_ms = 0.0
        self._closing = False

        # ---- 变量 ----
        self.port_var = tk.StringVar(value=port)
        self.baud_var = tk.StringVar(value=str(baud))
        self.conn_text = tk.StringVar(value="连接")
        self.status_var = tk.StringVar(value="未连接。选择串口后点「连接」，会自动发送 mon 1 开启 20Hz 遥测。")
        self.conn_info_var = tk.StringVar(value="")

        # 读数
        self.var_mpu_status = tk.StringVar(value="--")
        self.var_mpu_pitch = tk.StringVar(value="--")
        self.var_mpu_yaw = tk.StringVar(value="--")
        self.var_mpu_roll = tk.StringVar(value="--")
        self.var_nav_status = tk.StringVar(value="--")
        self.var_hull_roll = tk.StringVar(value="--")
        self.var_hull_pitch = tk.StringVar(value="--")
        self.var_hull_yaw = tk.StringVar(value="--")
        self.var_loop = tk.StringVar(value="--")
        self.var_tgt = tk.StringVar(value="--")
        self.var_meas = tk.StringVar(value="--")
        self.var_err = tk.StringVar(value="--")
        self.var_cmd = tk.StringVar(value="--")
        self.var_us = tk.StringVar(value="--")
        self.var_fb = tk.StringVar(value="--")
        self.var_pid = tk.StringVar(value="--")

        # 控制输入
        self.target_var = tk.StringVar(value="0")
        self.kp_var = tk.StringVar(value="0.8")
        self.ki_var = tk.StringVar(value="0.5")
        self.kd_var = tk.StringVar(value="0.0")

        self._build_ui()
        self.refresh_ports()
        if port:
            self.port_var.set(port)
        self._poll_queue()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------- UI 构建 -------------------------
    def _build_ui(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TFrame", background=self.BG)
        style.configure("Card.TFrame", background=self.PANEL, relief="flat")
        style.configure("TLabel", background=self.BG, foreground=self.INK)
        style.configure("Card.TLabel", background=self.PANEL, foreground=self.INK)
        style.configure("Muted.TLabel", background=self.PANEL, foreground=self.MUTED)
        style.configure("Title.TLabel", background=self.PANEL, foreground=self.INK,
                        font=("Microsoft YaHei UI", 11, "bold"))
        style.configure("TLabelframe", background=self.PANEL)
        style.configure("TLabelframe.Label", background=self.PANEL, foreground=self.INK)
        style.configure("TCheckbutton", background=self.BG)
        style.configure("TRadiobutton", background=self.BG)

        # 顶栏: 串口连接
        top = ttk.Frame(self.root, padding=(12, 10, 12, 6))
        top.pack(fill=tk.X)
        ttk.Label(top, text="串口").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(6, 4))
        ttk.Button(top, text="刷新", width=5, command=self.refresh_ports).pack(side=tk.LEFT)
        ttk.Label(top, text="波特率").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=8).pack(side=tk.LEFT, padx=(6, 10))
        self.connect_btn = ttk.Button(top, textvariable=self.conn_text, width=8,
                                      command=self.toggle_connect)
        self.connect_btn.pack(side=tk.LEFT)
        ttk.Label(top, textvariable=self.conn_info_var, foreground=self.MUTED).pack(side=tk.LEFT, padx=(12, 0))

        # 主体: 左控制/读数 + 右曲线
        body = ttk.Frame(self.root, padding=(12, 4, 12, 10))
        body.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(body, width=360, style="Card.TFrame", padding=12)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left.pack_propagate(False)

        right = ttk.Frame(body, style="Card.TFrame", padding=8)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # ---- 左: 通道选择 ----
        ch_box = ttk.LabelFrame(left, text="监视通道", padding=(8, 6))
        ch_box.pack(fill=tk.X)
        ttk.Radiobutton(ch_box, text="ch1 俯仰 (pitch)", value=1,
                        variable=self.selected_ch, command=self.on_channel_change).pack(side=tk.LEFT)
        ttk.Radiobutton(ch_box, text="ch0 旋转 (yaw)", value=0,
                        variable=self.selected_ch, command=self.on_channel_change).pack(side=tk.LEFT, padx=(12, 0))

        # ---- 左: 实时读数 ----
        rd = ttk.LabelFrame(left, text="实时读数", padding=(8, 6))
        rd.pack(fill=tk.X, pady=(8, 0))

        def add_row(parent, row, name, var, unit=""):
            ttk.Label(parent, text=name, style="Muted.TLabel").grid(row=row, column=0, sticky="w", pady=1)
            ttk.Label(parent, textvariable=var, style="Card.TLabel",
                      font=("Consolas", 10, "bold")).grid(row=row, column=1, sticky="e", pady=1)
            if unit:
                ttk.Label(parent, text=unit, style="Muted.TLabel").grid(row=row, column=2, sticky="w", padx=(4, 0))

        grid = ttk.Frame(rd, style="Card.TFrame")
        grid.pack(fill=tk.X)
        grid.columnconfigure(1, weight=1)
        add_row(grid, 0, "MPU6050 (云台)", self.var_mpu_status)
        add_row(grid, 1, "  pitch", self.var_mpu_pitch, "°")
        add_row(grid, 2, "  yaw", self.var_mpu_yaw, "°")
        add_row(grid, 3, "  roll", self.var_mpu_roll, "°")
        ttk.Separator(grid, orient="horizontal").grid(row=4, column=0, columnspan=3, sticky="ew", pady=4)
        add_row(grid, 5, "惯导 (船体)", self.var_nav_status)
        add_row(grid, 6, "  roll", self.var_hull_roll, "°")
        add_row(grid, 7, "  pitch", self.var_hull_pitch, "°")
        add_row(grid, 8, "  yaw", self.var_hull_yaw, "°")
        ttk.Separator(grid, orient="horizontal").grid(row=9, column=0, columnspan=3, sticky="ew", pady=4)
        add_row(grid, 10, "当前通道闭环", self.var_loop)
        add_row(grid, 11, "目标 (target)", self.var_tgt, "°")
        add_row(grid, 12, "实测 (meas)", self.var_meas, "°")
        add_row(grid, 13, "误差 (err)", self.var_err, "°")
        add_row(grid, 14, "输出 (cmd)", self.var_cmd, "°")
        add_row(grid, 15, "舵机脉宽", self.var_us, "µs")
        add_row(grid, 16, "反馈方向", self.var_fb)
        add_row(grid, 17, "PID", self.var_pid)

        # ---- 左: 控制 ----
        ctl = ttk.LabelFrame(left, text="闭环控制 / 调参", padding=(8, 6))
        ctl.pack(fill=tk.X, pady=(8, 0))

        row_btn = ttk.Frame(ctl, style="Card.TFrame")
        row_btn.pack(fill=tk.X)
        ttk.Button(row_btn, text="开闭环", command=lambda: self.send_ge(1)).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(row_btn, text="关闭环", command=lambda: self.send_ge(0)).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)
        ttk.Button(row_btn, text="回中", command=self.send_center).pack(side=tk.LEFT, expand=True, fill=tk.X)

        # 目标角
        trow = ttk.Frame(ctl, style="Card.TFrame")
        trow.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(trow, text="目标角(°)", style="Card.TLabel").pack(side=tk.LEFT)
        ttk.Entry(trow, textvariable=self.target_var, width=9).pack(side=tk.LEFT, padx=(6, 4))
        ttk.Button(trow, text="设为目标", command=self.send_target).pack(side=tk.LEFT)
        ttk.Button(trow, text="取实测", width=6, command=self.fill_target_from_meas).pack(side=tk.LEFT, padx=(4, 0))

        # PID
        prow = ttk.Frame(ctl, style="Card.TFrame")
        prow.pack(fill=tk.X, pady=(8, 0))
        for label, var in (("kp", self.kp_var), ("ki", self.ki_var), ("kd", self.kd_var)):
            ttk.Label(prow, text=label, style="Card.TLabel").pack(side=tk.LEFT)
            ttk.Entry(prow, textvariable=var, width=7).pack(side=tk.LEFT, padx=(3, 7))
        ttk.Button(prow, text="下发 PID", command=self.send_pid).pack(side=tk.LEFT)

        srow = ttk.Frame(ctl, style="Card.TFrame")
        srow.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(srow, text="反馈方向", style="Card.TLabel").pack(side=tk.LEFT)
        ttk.Button(srow, text="+1", width=5, command=lambda: self.send_fb_sign(1)).pack(side=tk.LEFT, padx=(8, 4))
        ttk.Button(srow, text="-1", width=5, command=lambda: self.send_fb_sign(-1)).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(srow, text="读取当前PID", command=self.sync_inputs_from_telemetry).pack(side=tk.RIGHT)
        ttk.Button(srow, text="清空曲线", command=self.clear_plots).pack(side=tk.RIGHT, padx=(0, 4))

        hint = ttk.Label(
            left,
            text=("提示: MPU6050=云台姿态(闭环反馈)，惯导=船体方位。\n"
                  "调参顺序: 先确认 MPU 姿态有数据(开机约4s标定)，\n"
                  "设小 kp / ki=0 开闭环 → 看曲线和误差 → 逐步加 ki/kd。\n"
                  "一开闭环就冲向限位: 用「反馈方向」翻转 +1/-1。"),
            style="Card.TLabel", foreground=self.MUTED, justify=tk.LEFT, wraplength=330,
        )
        hint.pack(fill=tk.X, pady=(8, 0))

        # 状态栏
        status = ttk.Label(self.root, textvariable=self.status_var, padding=(12, 4),
                           background="#e2e8f0", foreground=self.INK, anchor="w")
        status.pack(fill=tk.X, side=tk.BOTTOM)

        # ---- 右: 曲线 ----
        self.canvas_angles = tk.Canvas(right, bg="#ffffff", highlightthickness=0)
        self.canvas_angles.pack(fill=tk.BOTH, expand=True)
        ttk.Separator(right, orient="horizontal").pack(fill=tk.X, pady=4)
        self.canvas_cmd = tk.Canvas(right, bg="#ffffff", highlightthickness=0, height=210)
        self.canvas_cmd.pack(fill=tk.X)
        self.canvas_angles.bind("<Configure>", lambda e: self.redraw_plots())
        self.canvas_cmd.bind("<Configure>", lambda e: self.redraw_plots())

    # ------------------------- 串口 -------------------------
    def refresh_ports(self) -> None:
        ports = []
        try:
            for p in list_ports.comports():
                ports.append(p.device)
        except Exception:
            pass
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            # 优先 COM4 / COM3，其次第一个
            for preferred in ("COM4", "COM3"):
                if preferred in ports:
                    self.port_var.set(preferred)
                    break
            else:
                self.port_var.set(ports[0])

    def toggle_connect(self) -> None:
        if self.ser is not None:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("串口", "请选择串口（可点「刷新」重扫）")
            return
        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("波特率", "波特率必须是整数")
            return
        try:
            ser = serial.Serial(port=port, baudrate=baud, timeout=0.05, write_timeout=0.5)
        except Exception as e:
            messagebox.showerror("连接失败", f"{port} 打开失败:\n{e}")
            return
        self.ser = ser
        self.stop_event.clear()
        self.rx_queue = queue.Queue()
        self.frames = 0
        self.latest = None
        self.t0_ms = None
        for b in self.bufs.values():
            b.clear()
        self.reader_thread = threading.Thread(target=self._reader_loop, args=(ser,), daemon=True)
        self.reader_thread.start()
        self.conn_text.set("断开")
        self.status_var.set(f"已连接 {port} @ {baud}，正在发送 mon 1 开启遥测...")
        # 清空可能残留的 mon 状态后开启
        self.send_raw("mon 0")
        time.sleep(0.05)
        self.send_raw("mon 1")

    def disconnect(self) -> None:
        ser = self.ser
        if ser is None:
            return
        try:
            if ser.is_open:
                with self.io_lock:
                    ser.write(b"mon 0\n")
        except Exception:
            pass
        self.stop_event.set()
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=0.6)
        try:
            ser.close()
        except Exception:
            pass
        self.ser = None
        self.reader_thread = None
        self.conn_text.set("连接")
        self.status_var.set("已断开连接。")
        self.conn_info_var.set("")

    def send_raw(self, text: str) -> bool:
        ser = self.ser
        if ser is None or not ser.is_open:
            self.status_var.set("未连接串口，命令未发送。")
            return False
        try:
            with self.io_lock:
                ser.write((text + "\n").encode("utf-8"))
            self.status_var.set(f"TX: {text}")
            return True
        except Exception as e:
            self.status_var.set(f"发送失败: {e}")
            return False

    def _reader_loop(self, ser: serial.Serial) -> None:
        buf = b""
        while not self.stop_event.is_set():
            try:
                data = ser.read(ser.in_waiting or 1)
            except Exception as e:
                if not self.stop_event.is_set():
                    self.rx_queue.put(("error", str(e)))
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                try:
                    line = raw.decode("utf-8", errors="replace").strip()
                except Exception:
                    continue
                d = parse_pid_line(line)
                if d is not None:
                    self.rx_queue.put(("data", d))
            if len(buf) > 8192:
                buf = buf[-1024:]
        self.rx_queue.put(("closed", None))

    # ------------------------- 队列 / 刷新 -------------------------
    def _poll_queue(self) -> None:
        if self._closing:
            return
        got_data = False
        try:
            while True:
                kind, payload = self.rx_queue.get_nowait()
                if kind == "data":
                    self._on_telemetry(payload)
                    got_data = True
                elif kind == "error":
                    self.status_var.set(f"串口读取错误: {payload}")
                    self.disconnect()
                elif kind == "closed":
                    pass
        except queue.Empty:
            pass

        if got_data:
            now = time.monotonic()
            if now - self._last_plot_ms >= 0.05:
                self._last_plot_ms = now
                self.redraw_plots()
        self.root.after(50, self._poll_queue)

    def _on_telemetry(self, d: Dict[str, float]) -> None:
        self.latest = d
        self.frames += 1
        t_ms = float(d["t_ms"])
        if self.t0_ms is None:
            self.t0_ms = t_ms
        t_sec = (t_ms - self.t0_ms) / 1000.0

        for ch in (0, 1):
            en = int(d[f"ch{ch}_en"])
            if en:
                self.bufs[ch].append(
                    t_sec,
                    d[f"ch{ch}_tgt"],
                    d[f"ch{ch}_meas"],
                    d[f"ch{ch}_err"],
                    d[f"ch{ch}_cmd"],
                )

        self._update_readouts(d)
        self.conn_info_var.set(f"遥测帧: {self.frames}  (20Hz)")

    def _update_readouts(self, d: Dict[str, float]) -> None:
        mpu_ok = d["att_count"] > 0
        self.var_mpu_status.set("运行中" if mpu_ok else "等待标定/未接")
        self.var_mpu_pitch.set(f"{d['mpu_pitch']:+.2f}")
        self.var_mpu_yaw.set(f"{d['mpu_yaw']:+.2f}")
        self.var_mpu_roll.set(f"{d['mpu_roll']:+.2f}")

        self.var_nav_status.set("在线" if int(d["nav_ok"]) else "无数据")
        self.var_hull_roll.set(f"{d['hull_roll']:+.2f}")
        self.var_hull_pitch.set(f"{d['hull_pitch']:+.2f}")
        self.var_hull_yaw.set(f"{d['hull_yaw']:+.2f}")

        ch = self.selected_ch.get()
        en = int(d[f"ch{ch}_en"])
        nofb = int(d[f"ch{ch}_nofb"])
        if not en:
            loop_txt = "OFF"
        elif nofb:
            loop_txt = "ON (无反馈保护)"
        else:
            loop_txt = "ON"
        self.var_loop.set(loop_txt)
        self.var_tgt.set(f"{d[f'ch{ch}_tgt']:+.2f}")
        self.var_meas.set(f"{d[f'ch{ch}_meas']:+.2f}")
        self.var_err.set(f"{d[f'ch{ch}_err']:+.2f}")
        self.var_cmd.set(f"{d[f'ch{ch}_cmd']:+.2f}")
        self.var_us.set(f"{d[f'ch{ch}_us']:.0f}")
        self.var_fb.set(f"{d[f'ch{ch}_fb']:+.0f}")
        self.var_pid.set(
            f"{d[f'ch{ch}_kp']:.3f} / {d[f'ch{ch}_ki']:.3f} / {d[f'ch{ch}_kd']:.3f}"
        )

    # ------------------------- 控件动作 -------------------------
    def send_ge(self, enable: int) -> None:
        ch = self.selected_ch.get()
        if not self.send_raw(f"ge {ch} {enable}"):
            return
        if enable:
            self.status_var.set(f"TX: ge {ch} 1  (若提示无反馈: 等 MPU 约 4s 标定完，或看 gs)")

    def send_center(self) -> None:
        ch = self.selected_ch.get()
        self.send_raw(f"z {ch}")

    def send_target(self) -> None:
        ch = self.selected_ch.get()
        try:
            val = float(self.target_var.get().strip())
        except ValueError:
            messagebox.showwarning("目标角", "目标角必须是数字")
            return
        self.send_raw(f"gt {ch} {val:.2f}")

    def fill_target_from_meas(self) -> None:
        if self.latest is None:
            return
        ch = self.selected_ch.get()
        self.target_var.set(f"{self.latest[f'ch{ch}_meas']:.2f}")

    def send_pid(self) -> None:
        ch = self.selected_ch.get()
        try:
            kp = float(self.kp_var.get().strip())
            ki = float(self.ki_var.get().strip())
            kd = float(self.kd_var.get().strip())
        except ValueError:
            messagebox.showwarning("PID", "kp / ki / kd 必须是数字")
            return
        self.send_raw(f"gp {ch} {kp:g} {ki:g} {kd:g}")

    def send_fb_sign(self, sign: int) -> None:
        ch = self.selected_ch.get()
        self.send_raw(f"gf {ch} {'+1' if sign > 0 else '-1'}")

    def sync_inputs_from_telemetry(self) -> None:
        if self.latest is None:
            self.status_var.set("还没有遥测数据，无法同步。")
            return
        ch = self.selected_ch.get()
        d = self.latest
        self.kp_var.set(f"{d[f'ch{ch}_kp']:.3f}")
        self.ki_var.set(f"{d[f'ch{ch}_ki']:.3f}")
        self.kd_var.set(f"{d[f'ch{ch}_kd']:.3f}")
        self.target_var.set(f"{d[f'ch{ch}_tgt']:.2f}")
        self.status_var.set(f"已从遥测同步 ch{ch} 的 PID/目标值")

    def on_channel_change(self) -> None:
        if self.latest is not None:
            self.sync_inputs_from_telemetry()
        self.redraw_plots()

    def clear_plots(self) -> None:
        for b in self.bufs.values():
            b.clear()
        self.redraw_plots()

    # ------------------------- 绘图 -------------------------
    def redraw_plots(self) -> None:
        if self._closing:
            return
        ch = self.selected_ch.get()
        buf = self.bufs[ch]
        self._draw_chart(
            self.canvas_angles,
            title=f"ch{ch} 角度曲线（最近 {self.WINDOW_SEC:.0f}s）",
            series=[
                ("目标 target", buf.t, buf.tgt, self.COLORS["tgt"]),
                ("实测 meas", buf.t, buf.meas, self.COLORS["meas"]),
                ("误差 err", buf.t, buf.err, self.COLORS["err"]),
            ],
            y_suffix="°",
        )
        self._draw_chart(
            self.canvas_cmd,
            title=f"ch{ch} 舵机输出 cmd_deg",
            series=[("输出 cmd", buf.t, buf.cmd, self.COLORS["cmd"])],
            y_suffix="°",
            compact=True,
        )

    def _draw_chart(self, canvas: tk.Canvas, title: str,
                    series: List[Tuple[str, deque, deque, str]],
                    y_suffix: str = "", compact: bool = False) -> None:
        w = max(canvas.winfo_width(), 200)
        h = max(canvas.winfo_height(), 120)
        canvas.delete("all")

        # 背景/边框
        canvas.create_rectangle(0, 0, w - 1, h - 1, outline=self.GRID, fill="#ffffff")
        ml, mr, mt, mb = (52, 16, 26, 24) if not compact else (52, 16, 22, 20)
        pw, ph = w - ml - mr, h - mt - mb
        if pw <= 20 or ph <= 20:
            return

        # 时间窗口
        t_end = None
        for _, ts, _, _ in series:
            if ts:
                cand = ts[-1]
                t_end = cand if t_end is None else max(t_end, cand)
        if t_end is None:
            canvas.create_text(w / 2, h / 2, text="等待遥测数据…（连接后发送 mon 1）",
                               fill=self.MUTED, font=("Microsoft YaHei UI", 11))
            return
        t_start = t_end - self.WINDOW_SEC

        # 取窗口内数据
        window_data: List[Tuple[str, List[float], List[float], str]] = []
        vals: List[float] = []
        for name, ts, vs, color in series:
            pts_t: List[float] = []
            pts_v: List[float] = []
            for t, v in zip(ts, vs):
                if t >= t_start:
                    pts_t.append(t)
                    pts_v.append(v)
            window_data.append((name, pts_t, pts_v, color))
            vals.extend(pts_v)

        if not vals:
            canvas.create_text(w / 2, h / 2, text="暂无曲线数据",
                               fill=self.MUTED, font=("Microsoft YaHei UI", 11))
            return

        vmin, vmax = min(vals), max(vals)
        span = vmax - vmin
        if span < 1e-6:
            span = 1.0
        pad = max(span * 0.15, 0.5)
        vmin -= pad
        vmax += pad
        yspan = vmax - vmin

        def x_of(t: float) -> float:
            return ml + (t - t_start) / self.WINDOW_SEC * pw

        def y_of(v: float) -> float:
            return mt + (vmax - v) / yspan * ph

        # 标题
        canvas.create_text(ml, 10, text=title, anchor="w", fill=self.INK,
                           font=("Microsoft YaHei UI", 10, "bold"))

        # 网格 + Y 轴刻度
        y_ticks = 4 if compact else 5
        for i in range(y_ticks):
            frac = i / (y_ticks - 1)
            v = vmax - frac * yspan
            y = mt + frac * ph
            canvas.create_line(ml, y, ml + pw, y, fill=self.GRID)
            canvas.create_text(ml - 6, y, text=f"{v:.1f}", anchor="e",
                               fill=self.MUTED, font=("Consolas", 8))

        # X 轴刻度 (每 5 秒)
        step = 5.0
        n = int(self.WINDOW_SEC / step) + 1
        for i in range(n):
            sec = -self.WINDOW_SEC + i * step
            t = t_end + sec
            x = x_of(t)
            if x < ml - 1 or x > ml + pw + 1:
                continue
            canvas.create_line(x, mt, x, mt + ph, fill=self.GRID)
            canvas.create_text(x, mt + ph + 5, text=f"{sec:.0f}s", anchor="n",
                               fill=self.MUTED, font=("Consolas", 8))

        # 曲线
        for name, pts_t, pts_v, color in window_data:
            if not pts_t:
                continue
            if len(pts_t) == 1:
                x, y = x_of(pts_t[0]), y_of(pts_v[0])
                canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=color, outline=color)
            else:
                coords: List[float] = []
                for t, v in zip(pts_t, pts_v):
                    coords.extend((x_of(t), y_of(v)))
                canvas.create_line(*coords, fill=color, width=2)

        # 图例 (右上角)
        lx = ml + pw - 4
        ly = 10
        for name, _, _, color in series:
            text_id = canvas.create_text(lx, ly, text=name, anchor="e",
                                         fill=color, font=("Microsoft YaHei UI", 9))
            bbox = canvas.bbox(text_id)
            if bbox:
                lx = bbox[0] - 10

    # ------------------------- 退出 -------------------------
    def on_close(self) -> None:
        self._closing = True
        try:
            self.disconnect()
        finally:
            self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32-S3 云台 PID 实时监视/调参工具 (串口)")
    parser.add_argument("--port", default="", help="串口, 例如 COM3")
    parser.add_argument("--baud", type=int, default=115200, help="波特率, 默认 115200")
    args = parser.parse_args()

    root = tk.Tk()
    app = PidMonitorApp(root, port=args.port, baud=args.baud)
    # 若只检测到一个串口则直接提示，不自动打开，避免抢占用
    _ = app
    root.mainloop()


if __name__ == "__main__":
    main()
