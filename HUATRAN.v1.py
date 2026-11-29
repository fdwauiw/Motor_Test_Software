import tkinter as tk
from tkinter import ttk, messagebox
import serial
import struct
from collections import deque

# ============================================================
#  3004S 采集模块 v1.1 —— 增加【零点偏移校正】+【滑动平均滤波】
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

    # 量程映射参数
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

        # --- 新增：零点偏移（原始计数，调零时写入）---
        self.offset_ch0 = 0.0   # 转矩通道零点偏移
        self.offset_ch1 = 0.0   # 转速通道零点偏移

        # --- 新增：滑动平均滤波缓冲 ---
        self.filter_window = max(1, filter_window)
        self._buf_ch0 = deque(maxlen=self.filter_window)
        self._buf_ch1 = deque(maxlen=self.filter_window)

    # ---------- 底层：读保持寄存器(FC03) ----------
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
            regs.append(struct.unpack('>h', raw[3 + i*2: 5 + i*2])[0])
        return regs

    # ---------- 连接管理 ----------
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
        self._read_registers(self.ADDR_RAW_CH0, 2)
        self._connected = True

    def disconnect(self):
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._connected = False

    @property
    def is_connected(self):
        return self._connected

    # ---------- 换算 ----------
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

    # ---------- 新增：调零 & 滤波 ----------
    def _filtered_raw(self):
        """读取一次原始值，入滤波缓冲，返回滤波后的（已减零点）原始值"""
        regs = self._read_registers(self.ADDR_RAW_CH0, 2)
        self._buf_ch0.append(regs[0])
        self._buf_ch1.append(regs[1])
        # 滑动平均
        avg0 = sum(self._buf_ch0) / len(self._buf_ch0)
        avg1 = sum(self._buf_ch1) / len(self._buf_ch1)
        # 减零点偏移
        return avg0 - self.offset_ch0, avg1 - self.offset_ch1

    def zero_torque(self, samples=10):
        """转矩调零：取当前滤波均值作为零点偏移"""
        regs = self._read_registers(self.ADDR_RAW_CH0, 1)
        self._buf_ch0.clear()
        for _ in range(samples):
            r = self._read_registers(self.ADDR_RAW_CH0, 1)
            self._buf_ch0.append(r[0])
        self.offset_ch0 = sum(self._buf_ch0) / len(self._buf_ch0)
        return self.offset_ch0

    def zero_speed(self, samples=10):
        """转速调零：取当前滤波均值作为零点偏移"""
        self._buf_ch1.clear()
        for _ in range(samples):
            r = self._read_registers(self.ADDR_RAW_CH1, 1)
            self._buf_ch1.append(r[0])
        self.offset_ch1 = sum(self._buf_ch1) / len(self._buf_ch1)
        return self.offset_ch1

    def clear_offsets(self):
        self.offset_ch0 = 0.0
        self.offset_ch1 = 0.0

    # ---------- 一次性读取全部 ----------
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
#  图形界面 v1.1
# ============================================================
class AcquisitionApp:
    def __init__(self, root):
        self.root = root
        self.root.title("3004S 采集模块 v1.1（调零+滤波）")
        self.root.geometry("640x580")
        self.root.resizable(False, False)

        self.acq = None
        self._update_job = None

        style = ttk.Style()
        style.theme_use('clam')

        # ---- 串口配置 ----
        frame_cfg = ttk.LabelFrame(root, text="串口配置", padding=10)
        frame_cfg.pack(fill="x", padx=10, pady=5)
        ttk.Label(frame_cfg, text="串口号:").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value="COM6")
        ttk.Entry(frame_cfg, textvariable=self.port_var, width=10).grid(row=0, column=1, padx=5)
        ttk.Label(frame_cfg, text="地址:").grid(row=0, column=2, sticky="w", padx=(10, 0))
        self.addr_var = tk.IntVar(value=1)
        ttk.Entry(frame_cfg, textvariable=self.addr_var, width=4).grid(row=0, column=3, padx=5)
        ttk.Label(frame_cfg, text="波特率:").grid(row=0, column=4, sticky="w", padx=(10, 0))
        self.baud_var = tk.IntVar(value=115200)
        ttk.Combobox(frame_cfg, textvariable=self.baud_var,
                     values=[9600, 19200, 38400, 115200], width=9).grid(row=0, column=5, padx=5)
        self.btn_connect = ttk.Button(frame_cfg, text="连接", command=self.on_connect)
        self.btn_connect.grid(row=0, column=6, padx=8)

        # ---- 实时读数 ----
        frame_read = ttk.LabelFrame(root, text="实时读数（已调零+滤波）", padding=12)
        frame_read.pack(fill="x", padx=10, pady=5)
        self.lbl_torque = self._big_row(frame_read, 0, "转矩 T:", "N·m")
        self.lbl_speed = self._big_row(frame_read, 1, "转速 n:", "rpm")
        self.lbl_power = self._big_row(frame_read, 2, "机械功率 P:", "W")
        self.lbl_raw = ttk.Label(frame_read, text="通道0: -- mA   |   通道1: -- V",
                                 font=("Arial", 10), foreground="gray")
        self.lbl_raw.grid(row=3, column=0, columnspan=3, sticky="w", pady=(8, 0))

        # ---- 采集设置 ----
        frame_ref = ttk.LabelFrame(root, text="采集设置", padding=10)
        frame_ref.pack(fill="x", padx=10, pady=5)
        ttk.Label(frame_ref, text="刷新间隔:").pack(side="left")
        self.refresh_var = tk.DoubleVar(value=0.25)
        combo = ttk.Combobox(frame_ref, textvariable=self.refresh_var,
                             values=[0.25, 0.5, 1.0, 1.5, 2.0], width=7, state="readonly")
        combo.pack(side="left", padx=8)
        combo.bind("<<ComboboxSelected>>", self.on_refresh_change)
        ttk.Label(frame_ref, text="滤波窗口:").pack(side="left", padx=(15, 0))
        self.filter_var = tk.IntVar(value=10)
        ttk.Combobox(frame_ref, textvariable=self.filter_var,
                     values=[1, 5, 10, 20], width=5, state="readonly").pack(side="left", padx=5)
        ttk.Label(frame_ref, text="(1=不滤波)", foreground="gray").pack(side="left")

        # ---- 调零按钮 ----
        frame_zero = ttk.LabelFrame(root, text="零点校正（传感器静止/空载时点击）", padding=10)
        frame_zero.pack(fill="x", padx=10, pady=5)
        self.btn_zero_n = ttk.Button(frame_zero, text="转速调零", command=self.on_zero_speed)
        self.btn_zero_n.pack(side="left", padx=5)
        self.btn_zero_clr = ttk.Button(frame_zero, text="重置零点", command=self.on_zero_clear)
        self.btn_zero_clr.pack(side="left", padx=5)
        self.lbl_offset = ttk.Label(frame_zero, text="偏移: n=0", foreground="blue")
        self.lbl_offset.pack(side="right", padx=5)

        # ---- 日志 ----
        frame_log = ttk.LabelFrame(root, text="运行日志", padding=10)
        frame_log.pack(fill="both", expand=True, padx=10, pady=5)
        self.log_text = tk.Text(frame_log, height=6, state="disabled")
        self.log_text.pack(fill="both", expand=True)

        self.root.protocol("WM_DELETE_WINDOW", self.on_exit)

    def _big_row(self, parent, row, name, unit):
        ttk.Label(parent, text=name, font=("Arial", 13)).grid(row=row, column=0, sticky="w")
        lbl = ttk.Label(parent, text=f"-- {unit}", font=("Arial", 20, "bold"))
        lbl.grid(row=row, column=1, padx=15, sticky="w")
        ttk.Label(parent, text=unit, font=("Arial", 11), foreground="gray").grid(row=row, column=2, sticky="w")
        return lbl

    def log(self, msg):
        self.log_text.config(state="normal")
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.config(state="disabled")

    def update_readings(self):
        if self.acq and self.acq.is_connected:
            # 应用当前滤波窗口
            self.acq.filter_window = max(1, self.filter_var.get())
            try:
                d = self.acq.read_all()
                self.lbl_torque.config(text=f"{d['torque_Nm']:.3f}")
                self.lbl_speed.config(text=f"{d['speed_rpm']:.1f}")
                self.lbl_power.config(text=f"{d['power_W']:.3f}")
                self.lbl_raw.config(text=f"通道0: {d['current_mA']:.3f} mA   |   "
                                         f"通道1: {d['voltage_V']:.4f} V")
            except Exception as e:
                self.log(f"读取错误: {e}")
                self.lbl_raw.config(text="读取失败")
        interval_ms = int(self.refresh_var.get() * 1000)
        self._update_job = self.root.after(interval_ms, self.update_readings)

    def on_refresh_change(self, event=None):
        if self._update_job:
            self.root.after_cancel(self._update_job)
        interval_ms = int(self.refresh_var.get() * 1000)
        self._update_job = self.root.after(interval_ms, self.update_readings)
        self.log(f"刷新间隔改为 {self.refresh_var.get():.2f}s")

    # ---------- 调零按钮回调 ----------
    def on_zero_torque(self):
        if not (self.acq and self.acq.is_connected):
            messagebox.showwarning("提示", "请先连接"); return
        try:
            off = self.acq.zero_torque()
            self.log(f"转矩调零完成，偏移={off:.1f} 计数")
            self.lbl_offset.config(text=f"偏移: T={off:.0f}, n={self.acq.offset_ch1:.0f}")
        except Exception as e:
            messagebox.showerror("调零失败", str(e))

    def on_zero_speed(self):
        if not (self.acq and self.acq.is_connected):
            messagebox.showwarning("提示", "请先连接"); return
        try:
            off = self.acq.zero_speed()
            self.log(f"转速调零完成，偏移={off:.1f} 计数（≈{off/1000 * 800:.2f} rpm）")
            self.lbl_offset.config(text=f"偏移: T={self.acq.offset_ch0:.0f}, n={off:.0f}")
        except Exception as e:
            messagebox.showerror("调零失败", str(e))

    def on_zero_clear(self):
        if self.acq:
            self.acq.clear_offsets()
            self.lbl_offset.config(text="偏移: T=0, n=0")
            self.log("已清零所有零点偏移")

    # ---------- 连接 ----------
    def on_connect(self):
        if self.acq and self.acq.is_connected:
            self.acq.disconnect()
            self.acq = None
            if self._update_job:
                self.root.after_cancel(self._update_job)
            self.btn_connect.config(text="连接")
            self.log("已断开"); self._clear_display(); return
        try:
            self.acq = Acquisition3004S(
                port=self.port_var.get().strip(),
                baudrate=self.baud_var.get(),
                address=self.addr_var.get(),
                filter_window=self.filter_var.get())
            self.acq.connect()
            self.btn_connect.config(text="断开")
            self.log(f"已连接 {self.port_var.get()} @ {self.baud_var.get()}，地址 {self.addr_var.get()}")
            self.update_readings()
        except Exception as e:
            messagebox.showerror("连接失败", str(e))
            self.acq = None

    def _clear_display(self):
        self.lbl_torque.config(text="--")
        self.lbl_speed.config(text="--")
        self.lbl_power.config(text="--")
        self.lbl_raw.config(text="通道0: -- mA   |   通道1: -- V")

    def on_exit(self):
        if self._update_job:
            self.root.after_cancel(self._update_job)
        if self.acq and self.acq.is_connected:
            self.acq.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = AcquisitionApp(root)
    root.mainloop()