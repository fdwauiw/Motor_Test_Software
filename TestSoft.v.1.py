# -*- coding: utf-8 -*-
"""
电机测试台 · 总控集成程序
==================================================
集成两大模块：
  1) PowerSupply        —— 可编程直流电源（USB虚拟串口，ASCII协议）
  2) Acquisition3004S   —— 3004S 模拟量采集（Modbus RTU / RS485，转矩+转速）
并在此基础上提供：实时读数、效率计算、数据记录、CSV导出、曲线绘制。

依赖：pyserial, matplotlib
    pip install pyserial matplotlib
"""

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
import struct
import time
import re
import csv
import os
from datetime import datetime
from collections import deque

try:
    from serial.tools import list_ports
except Exception:
    list_ports = None

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

matplotlib.rcParams['font.sans-serif'] = ['WenQuanYi Micro Hei', 'SimHei', 'Microsoft YaHei']
matplotlib.rcParams['axes.unicode_minus'] = False


# ============================================================
#  工具：枚举本机可用串口
# ============================================================
def list_serial_ports():
    """返回 [(端口名, 描述), ...]，如 [('COM6', 'USB-SERIAL CH340'), ...]"""
    ports = []
    if list_ports is None:
        return ports
    try:
        for p in list_ports.comports():
            # p.device = 'COM6', p.description = 描述
            ports.append((p.device, p.description or ""))
    except Exception:
        pass
    # 按 COM 号排序，看起来整齐
    def _key(item):
        dev = item[0]
        m = re.search(r'(\d+)', dev)
        return (dev, int(m.group(1)) if m else 0)
    ports.sort(key=_key)
    return ports


# ============================================================
#  3004S 采集模块（Modbus RTU）
# ============================================================
def modbus_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 0x0001) else (crc >> 1)
    return crc & 0xFFFF


class Acquisition3004S:
    ADDR_RAW_CH0 = 0x0008      # 40009 通道0 原始值（电流，1000倍，有符号）
    ADDR_RAW_CH1 = 0x0009      # 40010 通道1 原始值（电压，1000倍，有符号）

    TORQUE_CURRENT_MIN = 4.0
    TORQUE_CURRENT_MAX = 20.0
    TORQUE_MIN = -10.0
    TORQUE_MAX = 10.0
    SPEED_VOLT_MIN = 0.0
    SPEED_VOLT_MAX = 10.0
    SPEED_MIN = 0.0
    SPEED_MAX = 8000.0

    def __init__(self, port, baudrate=115200, address=1, timeout=1.0,
                 filter_window=10):
        self.port = port
        self.baudrate = baudrate
        self.address = address
        self.timeout = timeout
        self._serial = None
        self._connected = False

        self.offset_ch0 = 0.0
        self.offset_ch1 = 0.0

        self.filter_window = max(1, filter_window)
        self._buf_ch0 = deque(maxlen=self.filter_window)
        self._buf_ch1 = deque(maxlen=self.filter_window)

    def _read_registers(self, start_addr, count):
        if not self._serial or not self._serial.is_open:
            raise Exception("串口未打开")
        pdu = struct.pack('>BBHH', self.address, 0x03, start_addr, count)
        frame = pdu + struct.pack('<H', modbus_crc(pdu))
        self._serial.reset_input_buffer()
        self._serial.write(frame)
        self._serial.flush()
        expected = 3 + count * 2 + 2
        raw = self._serial.read(expected)
        if len(raw) < expected:
            raise Exception(f"响应不完整，收到 {len(raw)} 字节，期望 {expected} 字节")
        recv_crc = struct.unpack('<H', raw[-2:])[0]
        calc_crc = modbus_crc(raw[:-2])
        if recv_crc != calc_crc:
            raise Exception(f"CRC校验失败：收到 {recv_crc:04X}，计算 {calc_crc:04X}")
        if raw[0] != self.address:
            raise Exception(f"地址不符：期望 {self.address}，收到 {raw[0]}")
        if raw[1] & 0x80:
            raise Exception(f"模块返回异常码 0x{raw[2]:02X}")
        regs = []
        for i in range(count):
            regs.append(struct.unpack('>h', raw[3 + i * 2: 5 + i * 2])[0])
        return regs

    def connect(self):
        if self._connected:
            raise Exception("已连接，请勿重复连接")
        try:
            self._serial = serial.Serial(
                port=self.port, baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE, timeout=self.timeout)
        except Exception as e:
            raise Exception(f"无法打开串口 {self.port}: {e}")
        # 试探读一次验证链路
        self._read_registers(self.ADDR_RAW_CH0, 2)
        self._connected = True

    def disconnect(self):
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._connected = False

    @property
    def is_connected(self):
        return self._connected

    @classmethod
    def raw_to_current_mA(cls, raw):
        return raw / 1000.0

    @classmethod
    def raw_to_voltage_V(cls, raw):
        return raw / 1000.0

    @classmethod
    def current_to_torque(cls, i_mA, clamp=True):
        t = (i_mA - cls.TORQUE_CURRENT_MIN) / \
            (cls.TORQUE_CURRENT_MAX - cls.TORQUE_CURRENT_MIN) * \
            (cls.TORQUE_MAX - cls.TORQUE_MIN) + cls.TORQUE_MIN
        if clamp:
            t = max(cls.TORQUE_MIN, min(cls.TORQUE_MAX, t))
        return t

    @classmethod
    def voltage_to_speed(cls, u_V, clamp=True):
        n = (u_V - cls.SPEED_VOLT_MIN) / \
            (cls.SPEED_VOLT_MAX - cls.SPEED_VOLT_MIN) * \
            (cls.SPEED_MAX - cls.SPEED_MIN) + cls.SPEED_MIN
        if clamp:
            n = max(cls.SPEED_MIN, min(cls.SPEED_MAX, n))
        return n

    @staticmethod
    def mechanical_power(torque, speed):
        return torque * speed / 9.5493

    def _filtered_raw(self):
        regs = self._read_registers(self.ADDR_RAW_CH0, 2)
        self._buf_ch0.append(regs[0])
        self._buf_ch1.append(regs[1])
        avg0 = sum(self._buf_ch0) / len(self._buf_ch0)
        avg1 = sum(self._buf_ch1) / len(self._buf_ch1)
        return avg0 - self.offset_ch0, avg1 - self.offset_ch1

    def zero_torque(self, samples=10):
        self._buf_ch0.clear()
        for _ in range(samples):
            r = self._read_registers(self.ADDR_RAW_CH0, 1)
            self._buf_ch0.append(r[0])
        self.offset_ch0 = sum(self._buf_ch0) / len(self._buf_ch0)
        return self.offset_ch0

    def zero_speed(self, samples=10):
        self._buf_ch1.clear()
        for _ in range(samples):
            r = self._read_registers(self.ADDR_RAW_CH1, 1)
            self._buf_ch1.append(r[0])
        self.offset_ch1 = sum(self._buf_ch1) / len(self._buf_ch1)
        return self.offset_ch1

    def clear_offsets(self):
        self.offset_ch0 = 0.0
        self.offset_ch1 = 0.0

    def set_filter_window(self, w):
        w = max(1, int(w))
        if w != self.filter_window:
            self.filter_window = w
            self._buf_ch0 = deque(list(self._buf_ch0)[-w:], maxlen=w)
            self._buf_ch1 = deque(list(self._buf_ch1)[-w:], maxlen=w)

    def read_all(self):
        raw0, raw1 = self._filtered_raw()
        i_mA = self.raw_to_current_mA(raw0)
        u_V = self.raw_to_voltage_V(raw1)
        torque = self.current_to_torque(i_mA)
        speed = self.voltage_to_speed(u_V)
        power = self.mechanical_power(torque, speed)
        return {
            'current_mA': i_mA, 'voltage_V': u_V,
            'torque_Nm': torque, 'speed_rpm': speed, 'power_W': power,
        }


# ============================================================
#  可编程电源模块（ASCII 协议）
# ============================================================
class PowerSupply:
    STATE_DISCONNECTED = 0
    STATE_CONNECTED = 1
    STATE_OUTPUT_ON = 2
    STATE_LOCKED = 3

    def __init__(self, port, baudrate=9600, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._state = self.STATE_DISCONNECTED

    def _send_command(self, cmd):
        if not self._serial or not self._serial.is_open:
            raise Exception("串口未打开")
        self._serial.write(cmd.encode('ascii'))
        self._serial.flush()
        time.sleep(0.05)

    def _query_command(self, cmd, reply_len=13):
        if not self._serial or not self._serial.is_open:
            raise Exception("串口未打开")
        self._serial.reset_input_buffer()
        self._send_command(cmd)
        raw = self._serial.read(reply_len)
        if len(raw) < reply_len:
            raise Exception(f"回复不完整，收到 {len(raw)} 字节，期望 {reply_len} 字节")
        return raw.decode('ascii').strip()

    def connect(self):
        if self._state != self.STATE_DISCONNECTED:
            raise Exception("当前状态不允许连接")
        try:
            self._serial = serial.Serial(
                port=self.port, baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE, timeout=self.timeout)
        except Exception as e:
            raise Exception(f"无法打开串口 {self.port}: {e}")
        self._send_command('<09100000000>')
        self._state = self.STATE_CONNECTED

    def set_voltage(self, voltage):
        if self._state not in (self.STATE_CONNECTED, self.STATE_OUTPUT_ON):
            raise Exception("当前状态不允许设定电压")
        scaled = round(voltage * 100)
        int_part = scaled // 100
        dec_part = scaled % 100
        cmd = f'<01{str(int_part).zfill(3)}{str(dec_part).ljust(3)}000>'
        self._send_command(cmd)

    def set_current(self, current):
        if self._state not in (self.STATE_CONNECTED, self.STATE_OUTPUT_ON):
            raise Exception("当前状态不允许设定电流")
        scaled = round(current * 100)
        int_part = scaled // 100
        dec_part = scaled % 100
        cmd = f'<03{str(int_part).zfill(3)}{str(dec_part).ljust(3)}000>'
        self._send_command(cmd)

    def read_voltage(self):
        reply = self._query_command('<02000000000>')
        m = re.search(r'<12(\d{3})(\d{3})[^>]*>', reply)
        if not m:
            raise Exception(f"电压回复格式异常: {reply}")
        return int(m.group(1)) + int(m.group(2)) / 1000.0

    def read_current(self):
        reply = self._query_command('<04000000000>')
        m = re.search(r'<(14|C4)(\d{3})(\d{3})[^>]*>', reply)
        if not m:
            raise Exception(f"电流回复格式异常: {reply}")
        cur = int(m.group(2)) + int(m.group(3)) / 1000.0
        mode = 'CV' if m.group(1) == '14' else 'CC'
        return cur, mode

    def start_output(self):
        if self._state != self.STATE_CONNECTED:
            raise Exception("当前状态不允许启动输出")
        self._send_command('<07000000000>')
        self._state = self.STATE_OUTPUT_ON

    def stop_output(self):
        if self._state != self.STATE_OUTPUT_ON:
            raise Exception("当前状态不允许停止输出")
        self._send_command('<08000000000>')
        self._state = self.STATE_LOCKED

    def disconnect(self):
        if self._state in (self.STATE_CONNECTED, self.STATE_OUTPUT_ON, self.STATE_LOCKED):
            self._send_command('<09200000000>')
            if self._serial and self._serial.is_open:
                self._serial.close()
            self._state = self.STATE_DISCONNECTED

    def safe_shutdown(self):
        if self._state == self.STATE_OUTPUT_ON:
            self.stop_output()
        if self._state in (self.STATE_CONNECTED, self.STATE_LOCKED):
            self.disconnect()

    @property
    def state(self):
        return self._state


# ============================================================
#  串口选择下拉（自动枚举 + 刷新）
# ============================================================
class PortSelector(ttk.Frame):
    """串口号下拉框：自动列出可用串口，带刷新按钮。避免用户手输。"""
    def __init__(self, master, default_baud=9600, baud_values=(9600,), on_refresh=None):
        super().__init__(master)
        self.on_refresh = on_refresh
        self.port_var = tk.StringVar()
        self.baud_var = tk.IntVar(value=default_baud)

        ttk.Label(self, text="串口:").pack(side="left")
        self.combo_port = ttk.Combobox(self, textvariable=self.port_var,
                                       width=10, state="readonly")
        self.combo_port.pack(side="left", padx=(3, 2))
        self.btn_refresh = ttk.Button(self, text="⟳", width=2,
                                      command=self.refresh_ports)
        self.btn_refresh.pack(side="left", padx=(0, 6))

        ttk.Label(self, text="波特率:").pack(side="left")
        self.combo_baud = ttk.Combobox(self, textvariable=self.baud_var,
                                       values=list(baud_values), width=6, state="readonly")
        self.combo_baud.pack(side="left", padx=(3, 0))

        self._desc_map = {}
        self.refresh_ports()

    def refresh_ports(self):
        ports = list_serial_ports()
        names = [p[0] for p in ports]
        self._desc_map = {p[0]: p[1] for p in ports}
        self.combo_port['values'] = names
        if names:
            # 保留已选，否则选第一个
            cur = self.port_var.get()
            if cur not in names:
                self.port_var.set(names[0])
        else:
            self.port_var.set('')
        # 生成带描述的 dropdown（用 tooltip 形式：把描述拼进显示）
        display = [f"{n}" + (f"  ({self._desc_map[n]})" if self._desc_map.get(n) else "")
                   for n in names]
        # readonly combobox 不能边显示描述边取值，故用 values=显示串、映射回端口
        # 简化：直接显示端口名，描述放 hover
        self.combo_port['values'] = names
        if self.on_refresh:
            self.on_refresh()

    def get_port(self):
        return self.port_var.get().strip()

    def get_baud(self):
        return self.baud_var.get()

    def set_enabled(self, enabled):
        state = "readonly" if enabled else "disabled"
        self.combo_port.config(state=state)
        self.combo_baud.config(state=state)
        self.btn_refresh.config(state="normal" if enabled else "disabled")


# ============================================================
#  总控界面
# ============================================================
class MainApp:
    def __init__(self, root):
        self.root = root
        self.root.title("电机测试台 · 总控")
        self.root.geometry("1240x720")
        self.root.minsize(1140, 680)

        self.ps = None            # 电源对象
        self.acq = None           # 采集对象
        self._ps_job = None       # 电源刷新定时器
        self._acq_job = None      # 采集刷新定时器（独立）
        self._rec_job = None      # 记录定时器

        # 记录数据
        self.records = []         # list[dict]
        self.recording = False
        self.t0 = datetime.now()

        # 曲线缓冲
        self._plot_buf = deque(maxlen=2000)

        self._build_ui()
        self._set_initial_button_states()
        self.root.protocol("WM_DELETE_WINDOW", self.on_exit)

    # ---------------- 界面搭建 ----------------
    def _build_ui(self):
        style = ttk.Style()
        style.theme_use('clam')

        # ===== 顶部标题栏 =====
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="电机测试台 · 总控", font=("Microsoft YaHei", 15, "bold")).pack(side="left")
        ttk.Label(top, text="   型号:").pack(side="left")
        self.model_var = tk.StringVar(value="M-001")
        ttk.Entry(top, textvariable=self.model_var, width=10).pack(side="left")

        ttk.Label(top, text="    刷新/记录间隔:").pack(side="left")
        self.refresh_var = tk.DoubleVar(value=0.25)
        ttk.Combobox(top, textvariable=self.refresh_var,
                     values=[0.25, 0.5, 1.0, 1.5, 2.0], width=6, state="readonly").pack(side="left")
        ttk.Label(top, text="  运行状态:").pack(side="left")
        self.lbl_runstate = ttk.Label(top, text="● 待机", foreground="gray",
                                      font=("Microsoft YaHei", 11, "bold"))
        self.lbl_runstate.pack(side="left", padx=4)

        # 端口状态行
        self.lbl_portstatus = ttk.Label(self.root,
                                        text="端口状态：电源=未连接   采集=未连接",
                                        foreground="#555", anchor="w", padding=(10, 2))
        self.lbl_portstatus.pack(fill="x")

        # ===== 主体：左控制 + 右标签 =====
        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True, padx=8, pady=4)

        left = ttk.Frame(body, width=440)
        left.pack(side="left", fill="y", padx=(0, 6))
        left.pack_propagate(False)

        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)

        self._build_left(left)
        self._build_right(right)

    def _build_left(self, parent):
        # ---- 设备连接 ----
        f = ttk.LabelFrame(parent, text="设备连接", padding=8)
        f.pack(fill="x", pady=3)
        # 电源
        row = ttk.Frame(f); row.pack(fill="x", pady=2)
        # 连接按钮优先靠右占位，确保永不被挤出可视区
        self.btn_ps_connect = ttk.Button(row, text="连接", width=6,
                                         command=self.on_ps_connect)
        self.btn_ps_connect.pack(side="right", padx=(4, 0))
        ttk.Label(row, text="电源", width=6).pack(side="left")
        self.ps_port = PortSelector(row, default_baud=9600,
                                    baud_values=(9600, 19200, 38400, 115200))
        self.ps_port.pack(side="left", fill="x", expand=True)
        # 采集
        row2 = ttk.Frame(f); row2.pack(fill="x", pady=2)
        self.btn_acq_connect = ttk.Button(row2, text="连接", width=6,
                                          command=self.on_acq_connect)
        self.btn_acq_connect.pack(side="right", padx=(4, 0))
        ttk.Label(row2, text="地址").pack(side="right", padx=(4, 2))
        self.acq_addr = tk.IntVar(value=1)
        ttk.Entry(row2, textvariable=self.acq_addr, width=3).pack(side="right")
        ttk.Label(row2, text="采集", width=6).pack(side="left")
        self.acq_port = PortSelector(row2, default_baud=115200,
                                     baud_values=(9600, 19200, 38400, 115200))
        self.acq_port.pack(side="left", fill="x", expand=True)

        # ---- 电源设定 ----
        f = ttk.LabelFrame(parent, text="电源设定", padding=8)
        f.pack(fill="x", pady=3)
        g = ttk.Frame(f); g.pack(fill="x")
        ttk.Label(g, text="目标电压(V)").grid(row=0, column=0, sticky="w")
        self.set_v = tk.DoubleVar(value=12.0)
        ttk.Entry(g, textvariable=self.set_v, width=8).grid(row=0, column=1, padx=3)
        ttk.Label(g, text="目标电流(A)").grid(row=0, column=2, sticky="w", padx=(8, 0))
        self.set_i = tk.DoubleVar(value=2.0)
        ttk.Entry(g, textvariable=self.set_i, width=8).grid(row=0, column=3, padx=3)
        ttk.Label(g, text="过压保护OVP").grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.ovp = tk.DoubleVar(value=13.0)
        ttk.Entry(g, textvariable=self.ovp, width=8).grid(row=1, column=1, padx=3, pady=(4, 0))
        ttk.Label(g, text="过流保护OCP").grid(row=1, column=2, sticky="w", padx=(8, 0), pady=(4, 0))
        self.ocp = tk.DoubleVar(value=2.5)
        ttk.Entry(g, textvariable=self.ocp, width=8).grid(row=1, column=3, padx=3, pady=(4, 0))

        btns = ttk.Frame(f); btns.pack(fill="x", pady=(6, 0))
        self.btn_apply = ttk.Button(btns, text="下发设定", command=self.on_apply_setting)
        self.btn_apply.pack(side="left", padx=2)
        self.btn_start = ttk.Button(btns, text="启动输出", command=self.on_start_output)
        self.btn_start.pack(side="left", padx=2)
        self.btn_stop = ttk.Button(btns, text="停止输出", command=self.on_stop_output)
        self.btn_stop.pack(side="left", padx=2)

        # ---- 实时读数 ----
        f = ttk.LabelFrame(parent, text="实时读数", padding=8)
        f.pack(fill="x", pady=3)
        self.read_vars = {
            'vin': tk.StringVar(value="-- V"),
            'iin': tk.StringVar(value="-- A"),
            'pin': tk.StringVar(value="-- W"),
            'mode': tk.StringVar(value="--"),
            'speed': tk.StringVar(value="-- rpm"),
            'torque': tk.StringVar(value="-- N·m"),
            'pout': tk.StringVar(value="-- W"),
            'eta': tk.StringVar(value="-- %"),
        }
        grid = ttk.Frame(f); grid.pack(fill="x")
        items = [
            ("电源电压", "vin", "vin", 0, 0), ("电源电流", "iin", "iin", 0, 2),
            ("输入功率", "pin", "pin", 1, 0), ("工作模式", "mode", "mode", 1, 2),
        ]
        for label, key, _, r, c in items:
            ttk.Label(grid, text=label + ":").grid(row=r, column=c, sticky="w", padx=2)
            ttk.Label(grid, textvariable=self.read_vars[key],
                      font=("Consolas", 12, "bold"), width=9
                      ).grid(row=r, column=c + 1, sticky="w")
        ttk.Separator(grid, orient="horizontal").grid(row=2, column=0, columnspan=4, sticky="ew", pady=5)
        items2 = [
            ("转速 n", "speed", 3, 0), ("转矩 T", "torque", 3, 2),
            ("输出功率", "pout", 4, 0), ("效率 η", "eta", 4, 2),
        ]
        for label, key, r, c in items2:
            ttk.Label(grid, text=label + ":").grid(row=r, column=c, sticky="w", padx=2)
            ttk.Label(grid, textvariable=self.read_vars[key],
                      font=("Consolas", 12, "bold"), width=9
                      ).grid(row=r, column=c + 1, sticky="w")
        self.read_vars['eta_lbl'] = self.read_vars['eta']

        # ---- 采集与记录 ----
        f = ttk.LabelFrame(parent, text="采集与记录", padding=8)
        f.pack(fill="x", pady=3)
        r1 = ttk.Frame(f); r1.pack(fill="x", pady=2)
        ttk.Button(r1, text="转速调零", command=self.on_zero_speed).pack(side="left", padx=2)
        ttk.Button(r1, text="重置零点", command=self.on_zero_clear).pack(side="left", padx=2)
        ttk.Label(r1, text="  滤波:").pack(side="left")
        self.filter_var = tk.IntVar(value=10)
        ttk.Combobox(r1, textvariable=self.filter_var, values=[1, 5, 10, 20],
                     width=4, state="readonly").pack(side="left")
        r2 = ttk.Frame(f); r2.pack(fill="x", pady=2)
        self.btn_rec = ttk.Button(r2, text="开始记录", command=self.on_toggle_record)
        self.btn_rec.pack(side="left", padx=2)
        ttk.Button(r2, text="导出CSV", command=self.on_export_csv).pack(side="left", padx=2)
        ttk.Button(r2, text="清空数据", command=self.on_clear_data).pack(side="left", padx=2)
        self.lbl_reccount = ttk.Label(r2, text="  0 条")
        self.lbl_reccount.pack(side="left")

    def _build_right(self, parent):
        nb = ttk.Notebook(parent)
        nb.pack(fill="both", expand=True)

        # ---- 数据表 ----
        tab_table = ttk.Frame(nb)
        nb.add(tab_table, text="数据表")
        cols = ("idx", "time", "speed", "torque", "pout", "vin", "iin", "pin", "eta")
        heads = ("#", "时间", "转速rpm", "转矩N·m", "输出W", "输入V", "输入A", "输入W", "效率%")
        self.tree = ttk.Treeview(tab_table, columns=cols, show="headings", height=20)
        for c, h in zip(cols, heads):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=72, anchor="center")
        vsb = ttk.Scrollbar(tab_table, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=vsb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")

        # ---- 曲线 ----
        tab_plot = ttk.Frame(nb)
        nb.add(tab_plot, text="曲线")
        self.fig = Figure(figsize=(7.5, 5.2), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.ax2 = self.ax.twinx()
        self.canvas = FigureCanvasTkAgg(self.fig, master=tab_plot)
        # 曲线开关
        ctrl = ttk.Frame(tab_plot); ctrl.pack(fill="x")
        self.plot_vars = {
            'speed': tk.BooleanVar(value=True),
            'torque': tk.BooleanVar(value=True),
            'pout': tk.BooleanVar(value=True),
            'pin': tk.BooleanVar(value=True),
            'eta': tk.BooleanVar(value=True),
            'vin': tk.BooleanVar(value=False),
            'iin': tk.BooleanVar(value=False),
        }
        for key, name in [('speed', '转速'), ('torque', '转矩'), ('pout', '输出功率'),
                          ('pin', '输入功率'), ('eta', '效率'), ('vin', '电压'), ('iin', '电流')]:
            ttk.Checkbutton(ctrl, text=name, variable=self.plot_vars[key],
                            command=self._redraw_plot).pack(side="left", padx=2)
        ttk.Button(ctrl, text="清曲线", command=self._clear_plot).pack(side="right", padx=4)
        toolbar = NavigationToolbar2Tk(self.canvas, tab_plot)
        toolbar.update()
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._init_plot()

        # ---- 日志 ----
        tab_log = ttk.Frame(nb)
        nb.add(tab_log, text="日志")
        self.log_text = tk.Text(tab_log, height=10, state="disabled")
        log_sb = ttk.Scrollbar(tab_log, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_sb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        log_sb.pack(side="right", fill="y")

    def _init_plot(self):
        self.ax.set_xlabel("时间")
        self.ax.set_ylabel("转速 / 转矩 / 功率")
        self.ax2.set_ylabel("效率 %", color="tab:green")
        self.ax.grid(True, alpha=0.3)
        self.fig.tight_layout()

    # ---------------- 日志 ----------------
    def log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_text.config(state="normal")
        self.log_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_text.see(tk.END)
        self.log_text.config(state="disabled")

    def _update_port_status(self):
        ps = f"{self.ps.port}@{self.ps.baudrate}" if (self.ps and self.ps.state != PowerSupply.STATE_DISCONNECTED) else "未连接"
        acq = f"{self.acq.port}@{self.acq.baudrate}" if (self.acq and self.acq.is_connected) else "未连接"
        self.lbl_portstatus.config(text=f"端口状态：电源={ps}   采集={acq}")

    # ---------------- 按钮初始态 ----------------
    def _set_initial_button_states(self):
        self.btn_start.config(state="disabled")
        self.btn_stop.config(state="disabled")
        self.btn_apply.config(state="disabled")

    def _refresh_ps_buttons(self):
        connected = self.ps is not None and self.ps.state != PowerSupply.STATE_DISCONNECTED
        on = self.ps is not None and self.ps.state == PowerSupply.STATE_OUTPUT_ON
        locked = self.ps is not None and self.ps.state == PowerSupply.STATE_LOCKED
        self.btn_ps_connect.config(text="断开" if connected else "连接")
        self.btn_apply.config(state="normal" if (connected and not locked) else "disabled")
        self.btn_start.config(state="normal" if (connected and not on and not locked) else "disabled")
        self.btn_stop.config(state="normal" if on else "disabled")
        self.ps_port.set_enabled(not connected)
        self._update_port_status()

    def _refresh_acq_buttons(self):
        connected = self.acq is not None and self.acq.is_connected
        self.btn_acq_connect.config(text="断开" if connected else "连接")
        self.acq_port.set_enabled(not connected)
        self._update_port_status()

    # ================= 电源 =================
    def on_ps_connect(self):
        if self.ps is not None and self.ps.state != PowerSupply.STATE_DISCONNECTED:
            self.ps.safe_shutdown()
            self.ps = None
            if self._ps_job:
                self.root.after_cancel(self._ps_job); self._ps_job = None
            self.log("电源已断开")
            self._reset_ps_readout()
            self._refresh_ps_buttons()
            return
        port = self.ps_port.get_port()
        if not port:
            messagebox.showwarning("提示", "没有可用串口，请点⟳刷新或检查设备是否已插入")
            return
        try:
            self.ps = PowerSupply(port, self.ps_port.get_baud())
            self.ps.connect()
            self.log(f"电源已连接 {port}@{self.ps_port.get_baud()}")
            self._refresh_ps_buttons()
            self._ps_tick()
        except Exception as e:
            messagebox.showerror("连接失败", str(e))
            self.ps = None
            self._refresh_ps_buttons()

    def _reset_ps_readout(self):
        for k in ('vin', 'iin', 'pin', 'mode'):
            self.read_vars[k].set("--" if k == 'mode' else f"-- {'V' if k=='vin' else 'A' if k=='iin' else 'W'}")

    def _ps_tick(self):
        """电源刷新（独立定时器）"""
        if self.ps is not None and self.ps.state in (PowerSupply.STATE_CONNECTED, PowerSupply.STATE_OUTPUT_ON):
            try:
                v = self.ps.read_voltage()
                self.read_vars['vin'].set(f"{v:.3f} V")
            except Exception as e:
                self.read_vars['vin'].set("读取失败"); self.log(f"电压读取错误: {e}")
            try:
                c, mode = self.ps.read_current()
                self.read_vars['iin'].set(f"{c:.3f} A")
                self.read_vars['mode'].set(mode)
            except Exception as e:
                self.read_vars['iin'].set("读取失败"); self.log(f"电流读取错误: {e}")
            # 输入/输出功率、效率
            try:
                vin = float(self.read_vars['vin'].get().replace(' V', ''))
                iin = float(self.read_vars['iin'].get().replace(' A', ''))
                pin = vin * iin
                self.read_vars['pin'].set(f"{pin:.3f} W")
                pout_s = self.read_vars['pout'].get().replace(' W', '')
                if pin > 0 and pout_s not in ('--', '读取失败'):
                    eta = float(pout_s) / pin * 100.0
                    self.read_vars['eta'].set(f"{eta:.2f} %")
                else:
                    self.read_vars['eta'].set("-- %")
            except Exception:
                self.read_vars['pin'].set("-- W")
                self.read_vars['eta'].set("-- %")
        interval = int(self.refresh_var.get() * 1000)
        self._ps_job = self.root.after(interval, self._ps_tick)

    def on_apply_setting(self):
        if not (self.ps and self.ps.state in (PowerSupply.STATE_CONNECTED, PowerSupply.STATE_OUTPUT_ON)):
            messagebox.showwarning("提示", "请先连接电源"); return
        try:
            v = self.set_v.get(); c = self.set_i.get()
            ovp = self.ovp.get(); ocp = self.ocp.get()
            if v <= 0 or c <= 0:
                raise ValueError("电压/电流必须为正数")
            if v > ovp:
                raise ValueError(f"目标电压{v}V 超过过压保护{ovp}V，已拒绝下发")
            if c > ocp:
                raise ValueError(f"目标电流{c}A 超过过流保护{ocp}A，已拒绝下发")
            self.ps.set_voltage(v)
            self.ps.set_current(c)
            self.log(f"下发设定：{v:.2f}V / {c:.2f}A  (OVP={ovp}, OCP={ocp})")
        except Exception as e:
            messagebox.showerror("设定失败", str(e))

    def on_start_output(self):
        if not (self.ps and self.ps.state == PowerSupply.STATE_CONNECTED):
            messagebox.showwarning("提示", "电源未连接或已输出"); return
        try:
            self.ps.start_output()
            self.lbl_runstate.config(text="● 运行中", foreground="green")
            self.log("输出已启动")
            self._refresh_ps_buttons()
        except Exception as e:
            messagebox.showerror("启动失败", str(e))

    def on_stop_output(self):
        if not (self.ps and self.ps.state == PowerSupply.STATE_OUTPUT_ON):
            return
        try:
            self.ps.stop_output()
            self.lbl_runstate.config(text="● 待机", foreground="gray")
            self.log("输出已停止（状态锁定，需断开重连才能再设定）")
            self._refresh_ps_buttons()
        except Exception as e:
            messagebox.showerror("停止失败", str(e))

    # ================= 采集 =================
    def on_acq_connect(self):
        if self.acq is not None and self.acq.is_connected:
            self.acq.disconnect()
            self.acq = None
            if self._acq_job:
                self.root.after_cancel(self._acq_job); self._acq_job = None
            self.log("采集已断开")
            self._reset_acq_readout()
            self._refresh_acq_buttons()
            return
        port = self.acq_port.get_port()
        if not port:
            messagebox.showwarning("提示", "没有可用串口，请点⟳刷新或检查设备是否已插入")
            return
        try:
            self.acq = Acquisition3004S(port, self.acq_port.get_baud(),
                                        address=self.acq_addr.get(),
                                        filter_window=self.filter_var.get())
            self.acq.connect()
            self.log(f"采集已连接 {port}@{self.acq_port.get_baud()} 地址{self.acq_addr.get()}")
            self._refresh_acq_buttons()
            self._acq_tick()   # 启动采集专用刷新
        except Exception as e:
            messagebox.showerror("连接失败", str(e))
            self.acq = None
            self._refresh_acq_buttons()

    def _reset_acq_readout(self):
        self.read_vars['speed'].set("-- rpm")
        self.read_vars['torque'].set("-- N·m")
        self.read_vars['pout'].set("-- W")
        self.read_vars['eta'].set("-- %")

    def _acq_tick(self):
        """采集刷新（独立定时器，不依赖电源是否连接）"""
        if self.acq is not None and self.acq.is_connected:
            try:
                self.acq.set_filter_window(self.filter_var.get())
                d = self.acq.read_all()
                self.read_vars['speed'].set(f"{d['speed_rpm']:.1f} rpm")
                self.read_vars['torque'].set(f"{d['torque_Nm']:.3f} N·m")
                self.read_vars['pout'].set(f"{d['power_W']:.3f} W")
                # 效率：若电源已连接则用实时输入功率
                try:
                    pin = float(self.read_vars['pin'].get().replace(' W', ''))
                    if pin > 0:
                        self.read_vars['eta'].set(f"{d['power_W'] / pin * 100.0:.2f} %")
                except Exception:
                    pass
            except Exception as e:
                self.read_vars['speed'].set("读取失败")
                self.read_vars['torque'].set("读取失败")
                self.log(f"采集读取错误: {e}")
        interval = int(self.refresh_var.get() * 1000)
        self._acq_job = self.root.after(interval, self._acq_tick)

    def on_zero_speed(self):
        if not (self.acq and self.acq.is_connected):
            messagebox.showwarning("提示", "请先连接采集模块"); return
        try:
            off = self.acq.zero_speed()
            self.log(f"转速调零完成，偏移≈{off / 1000 * 800:.2f} rpm")
        except Exception as e:
            messagebox.showerror("调零失败", str(e))

    def on_zero_clear(self):
        if self.acq:
            self.acq.clear_offsets()
            self.log("已重置所有零点偏移")

    # ================= 记录 =================
    def on_toggle_record(self):
        if self.recording:
            self.recording = False
            self.btn_rec.config(text="开始记录")
            self.lbl_runstate.config(text="● 待机", foreground="gray")
            self.log(f"停止记录，共 {len(self.records)} 条")
            if self._rec_job:
                self.root.after_cancel(self._rec_job); self._rec_job = None
        else:
            self.recording = True
            self.t0 = datetime.now()
            self.btn_rec.config(text="停止记录")
            if self.ps is not None and self.ps.state == PowerSupply.STATE_OUTPUT_ON:
                self.lbl_runstate.config(text="● 记录中", foreground="blue")
            self.log("开始记录")
            self._rec_tick()

    def _rec_tick(self):
        if not self.recording:
            return
        self._append_record()
        interval = int(self.refresh_var.get() * 1000)
        self._rec_job = self.root.after(interval, self._rec_tick)

    def _append_record(self):
        def num(var, unit):
            try:
                return float(self.read_vars[var].get().replace(unit, '').strip())
            except Exception:
                return None
        row = {
            'time': datetime.now().strftime("%H:%M:%S.%f")[:-3],
            'speed': num('speed', 'rpm'),
            'torque': num('torque', 'N·m'),
            'pout': num('pout', 'W'),
            'vin': num('vin', 'V'),
            'iin': num('iin', 'A'),
            'pin': num('pin', 'W'),
            'eta': num('eta', '%'),
        }
        self.records.append(row)
        idx = len(self.records)
        self.tree.insert("", "end", values=(
            idx, row['time'],
            row['speed'] if row['speed'] is not None else '--',
            row['torque'] if row['torque'] is not None else '--',
            row['pout'] if row['pout'] is not None else '--',
            row['vin'] if row['vin'] is not None else '--',
            row['iin'] if row['iin'] is not None else '--',
            row['pin'] if row['pin'] is not None else '--',
            row['eta'] if row['eta'] is not None else '--',
        ))
        self.tree.see(self.tree.get_children()[-1])
        self.lbl_reccount.config(text=f"  {idx} 条")
        # 曲线缓冲
        self._plot_buf.append((datetime.now(), row))
        self._redraw_plot()

    def on_clear_data(self):
        self.records.clear()
        for it in self.tree.get_children():
            self.tree.delete(it)
        self._plot_buf.clear()
        self.lbl_reccount.config(text="  0 条")
        self._clear_plot()
        self.log("已清空记录数据")

    def on_export_csv(self):
        if not self.records:
            messagebox.showinfo("提示", "暂无数据可导出"); return
        fn = f"{self.model_var.get()}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            defaultextension=".csv", initialfile=fn,
            filetypes=[("CSV 文件", "*.csv")])
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8-sig") as fp:
                w = csv.writer(fp)
                w.writerow(["序号", "时间", "转速(rpm)", "转矩(N·m)",
                            "输出功率(W)", "输入电压(V)", "输入电流(A)",
                            "输入功率(W)", "效率(%)"])
                for i, r in enumerate(self.records, 1):
                    w.writerow([i, r['time'], r['speed'], r['torque'], r['pout'],
                                r['vin'], r['iin'], r['pin'], r['eta']])
            self.log(f"已导出 CSV：{path}")
            messagebox.showinfo("导出成功", f"已导出 {len(self.records)} 条到:\n{path}")
        except Exception as e:
            messagebox.showerror("导出失败", str(e))

    # ================= 曲线 =================
    def _clear_plot(self):
        self._plot_buf.clear()
        self.ax.clear(); self.ax2.clear()
        self._init_plot()
        self.canvas.draw()

    def _redraw_plot(self):
        self.ax.clear(); self.ax2.clear()
        self._init_plot()
        if not self._plot_buf:
            self.canvas.draw(); return
        t0 = self._plot_buf[0][0]
        xs = [(t - t0).total_seconds() for t, _ in self._plot_buf]
        color_map = {'speed': 'tab:blue', 'torque': 'tab:orange', 'pout': 'tab:red',
                     'pin': 'tab:purple', 'vin': 'tab:cyan', 'iin': 'tab:olive'}
        label_map = {'speed': '转速', 'torque': '转矩', 'pout': '输出功率',
                     'pin': '输入功率', 'vin': '电压', 'iin': '电流'}
        for key in ('speed', 'torque', 'pout', 'pin', 'vin', 'iin'):
            if self.plot_vars[key].get():
                ys = [r.get(key) for _, r in self._plot_buf]
                xs2 = [x for x, y in zip(xs, ys) if y is not None]
                ys2 = [y for y in ys if y is not None]
                if xs2:
                    self.ax.plot(xs2, ys2, color=color_map[key], label=label_map[key], linewidth=1.2)
        if self.plot_vars['eta'].get():
            ys = [r.get('eta') for _, r in self._plot_buf]
            xs2 = [x for x, y in zip(xs, ys) if y is not None]
            ys2 = [y for y in ys if y is not None]
            if xs2:
                self.ax2.plot(xs2, ys2, color='tab:green', label='效率', linewidth=1.2)
        lines, labs = self.ax.get_legend_handles_labels()
        lines2, labs2 = self.ax2.get_legend_handles_labels()
        if lines or lines2:
            self.ax.legend(lines + lines2, labs + labs2, loc="upper left", fontsize=8)
        self.canvas.draw()

    # ================= 退出 =================
    def on_exit(self):
        for job in (self._ps_job, self._acq_job, self._rec_job):
            if job:
                try:
                    self.root.after_cancel(job)
                except Exception:
                    pass
        if self.recording:
            self.recording = False
        if self.ps is not None:
            try:
                self.ps.safe_shutdown()
            except Exception:
                pass
        if self.acq is not None:
            try:
                self.acq.disconnect()
            except Exception:
                pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = MainApp(root)
    root.mainloop()
