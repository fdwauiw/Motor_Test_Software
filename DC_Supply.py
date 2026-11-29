import tkinter as tk
from tkinter import ttk, messagebox
import serial
import time
import re

# ---------- 电源控制核心类（与 v2.1 相同） ----------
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
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )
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
        int_str = str(int_part).zfill(3)
        dec_str = str(dec_part).zfill(3)
        cmd = f'<01{int_str}{dec_str}000>'
        self._send_command(cmd)

    def set_current(self, current):
        if self._state not in (self.STATE_CONNECTED, self.STATE_OUTPUT_ON):
            raise Exception("当前状态不允许设定电流")
        scaled = round(current * 100)
        int_part = scaled // 100
        dec_part = scaled % 100
        int_str = str(int_part).zfill(3)
        dec_str = str(dec_part).zfill(3)
        cmd = f'<03{int_str}{dec_str}000>'
        self._send_command(cmd)

    def read_voltage(self):
        reply = self._query_command('<02000000000>')
        match = re.search(r'<12(\d{3})(\d{3})[^>]*>', reply)
        if not match:
            raise Exception(f"电压回复格式异常: {reply}")
        int_part = int(match.group(1))
        dec_part = int(match.group(2))
        return int_part + dec_part / 1000.0

    def read_current(self):
        reply = self._query_command('<04000000000>')
        match = re.search(r'<(14|C4)(\d{3})(\d{3})[^>]*>', reply)
        if not match:
            raise Exception(f"电流回复格式异常: {reply}")
        mode_flag = match.group(1)
        int_part = int(match.group(2))
        dec_part = int(match.group(3))
        current = int_part + dec_part / 1000.0
        mode = 'CV' if mode_flag == '14' else 'CC'
        return current, mode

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


# ---------- 图形界面（增加功率显示和刷新时间选择） ----------
class PowerSupplyApp:
    def __init__(self, root):
        self.root = root
        self.root.title("可编程电源控制器")
        self.root.geometry("650x620")
        self.root.resizable(False, False)

        self.ps = None
        self._update_job = None

        style = ttk.Style()
        style.theme_use('clam')

        # ---- 串口配置 ----
        frame_config = ttk.LabelFrame(root, text="串口配置", padding=10)
        frame_config.pack(fill="x", padx=10, pady=5)
        ttk.Label(frame_config, text="串口号:").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value="COM3")
        ttk.Entry(frame_config, textvariable=self.port_var, width=15).grid(row=0, column=1, padx=5)
        ttk.Label(frame_config, text="波特率:").grid(row=0, column=2, sticky="w", padx=(20,0))
        self.baud_var = tk.IntVar(value=9600)
        ttk.Combobox(frame_config, textvariable=self.baud_var, values=[9600,19200,38400,115200], width=10).grid(row=0, column=3, padx=5)
        self.btn_connect = ttk.Button(frame_config, text="连接", command=self.on_connect)
        self.btn_connect.grid(row=0, column=4, padx=10)

        # ---- 参数设定 ----
        frame_set = ttk.LabelFrame(root, text="参数设定", padding=10)
        frame_set.pack(fill="x", padx=10, pady=5)
        ttk.Label(frame_set, text="电压 (V):").grid(row=0, column=0, sticky="w")
        self.voltage_var = tk.DoubleVar(value=12.10)
        ttk.Entry(frame_set, textvariable=self.voltage_var, width=10).grid(row=0, column=1, padx=5)
        ttk.Label(frame_set, text="电流 (A):").grid(row=0, column=2, sticky="w", padx=(20,0))
        self.current_var = tk.DoubleVar(value=2.50)
        ttk.Entry(frame_set, textvariable=self.current_var, width=10).grid(row=0, column=3, padx=5)
        self.btn_set = ttk.Button(frame_set, text="设定", command=self.on_set)
        self.btn_set.grid(row=0, column=4, padx=10)

        # ---- 操作控制 ----
        frame_action = ttk.LabelFrame(root, text="操作控制", padding=10)
        frame_action.pack(fill="x", padx=10, pady=5)
        self.btn_start = ttk.Button(frame_action, text="启动输出", command=self.on_start)
        self.btn_start.pack(side="left", padx=5)
        self.btn_stop = ttk.Button(frame_action, text="停止输出", command=self.on_stop)
        self.btn_stop.pack(side="left", padx=5)
        self.btn_disconnect = ttk.Button(frame_action, text="断开连接", command=self.on_disconnect)
        self.btn_disconnect.pack(side="left", padx=5)
        self.btn_exit = ttk.Button(frame_action, text="安全退出", command=self.on_exit)
        self.btn_exit.pack(side="right", padx=5)

        # ---- 实时读数 + 刷新时间选择 ----
        frame_read = ttk.LabelFrame(root, text="实时读数", padding=10)
        frame_read.pack(fill="x", padx=10, pady=5)

        # 第一行：电压、电流、模式
        ttk.Label(frame_read, text="电压:").grid(row=0, column=0, sticky="w")
        self.lbl_voltage = ttk.Label(frame_read, text="-- V", font=("Arial", 16, "bold"))
        self.lbl_voltage.grid(row=0, column=1, padx=10)

        ttk.Label(frame_read, text="电流:").grid(row=0, column=2, sticky="w", padx=(30,0))
        self.lbl_current = ttk.Label(frame_read, text="-- A", font=("Arial", 16, "bold"))
        self.lbl_current.grid(row=0, column=3, padx=10)

        ttk.Label(frame_read, text="模式:").grid(row=0, column=4, sticky="w", padx=(30,0))
        self.lbl_mode = ttk.Label(frame_read, text="--", font=("Arial", 16, "bold"), foreground="blue")
        self.lbl_mode.grid(row=0, column=5, padx=10)

        # 第二行：电功率 + 刷新时间选择
        ttk.Label(frame_read, text="电功率:").grid(row=1, column=0, sticky="w", pady=(10,0))
        self.lbl_power = ttk.Label(frame_read, text="-- W", font=("Arial", 16, "bold"))
        self.lbl_power.grid(row=1, column=1, padx=10, pady=(10,0))

        ttk.Label(frame_read, text="刷新间隔:").grid(row=1, column=2, sticky="w", padx=(30,0), pady=(10,0))
        self.refresh_var = tk.DoubleVar(value=1.0)  # 默认1秒
        refresh_options = [0.25, 0.5, 1.0, 1.5, 2.0]
        combo_refresh = ttk.Combobox(frame_read, textvariable=self.refresh_var,
                                      values=refresh_options, width=8, state="readonly")
        combo_refresh.grid(row=1, column=3, padx=5, pady=(10,0))
        combo_refresh.bind("<<ComboboxSelected>>", self.on_refresh_change)

        # ---- 日志 ----
        frame_log = ttk.LabelFrame(root, text="操作日志", padding=10)
        frame_log.pack(fill="both", expand=True, padx=10, pady=5)
        self.log_text = tk.Text(frame_log, height=8, state="disabled")
        self.log_text.pack(fill="both", expand=True)

        self.set_button_states(initial=True)
        root.protocol("WM_DELETE_WINDOW", self.on_exit)

    def log(self, msg):
        self.log_text.config(state="normal")
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.config(state="disabled")

    def set_button_states(self, initial=False):
        connected = self.ps is not None and self.ps.state != PowerSupply.STATE_DISCONNECTED
        output_on = self.ps is not None and self.ps.state == PowerSupply.STATE_OUTPUT_ON
        locked = self.ps is not None and self.ps.state == PowerSupply.STATE_LOCKED
        self.btn_connect.config(text="断开" if connected else "连接")
        self.btn_set.config(state="normal" if (connected and not locked) else "disabled")
        self.btn_start.config(state="normal" if (connected and not output_on and not locked) else "disabled")
        self.btn_stop.config(state="normal" if output_on else "disabled")
        self.btn_disconnect.config(state="normal" if connected else "disabled")
        state_entry = "disabled" if connected else "normal"
        for child in self.root.winfo_children():
            if isinstance(child, ttk.LabelFrame):
                for sub in child.winfo_children():
                    if isinstance(sub, ttk.Entry):
                        sub.config(state=state_entry)

    def update_readings(self):
        """定时读取电压、电流，计算功率并更新显示"""
        if self.ps is not None and self.ps.state in (PowerSupply.STATE_CONNECTED, PowerSupply.STATE_OUTPUT_ON):
            voltage = None
            current = None
            try:
                voltage = self.ps.read_voltage()
                self.lbl_voltage.config(text=f"{voltage:.3f} V")
            except Exception as e:
                self.lbl_voltage.config(text="读取失败")
                self.log(f"电压读取错误: {e}")
            try:
                current, mode = self.ps.read_current()
                self.lbl_current.config(text=f"{current:.3f} A")
                self.lbl_mode.config(text=mode)
                self.lbl_mode.config(foreground="green" if mode == 'CV' else "red")
            except Exception as e:
                self.lbl_current.config(text="读取失败")
                self.lbl_mode.config(text="--")
                self.log(f"电流读取错误: {e}")

            # 计算电功率
            if voltage is not None and current is not None:
                power = voltage * current
                self.lbl_power.config(text=f"{power:.3f} W")
            else:
                self.lbl_power.config(text="-- W")
        else:
            self.lbl_voltage.config(text="-- V")
            self.lbl_current.config(text="-- A")
            self.lbl_mode.config(text="--")
            self.lbl_power.config(text="-- W")

        # 根据用户选择的间隔重新调度
        interval_ms = int(self.refresh_var.get() * 1000)
        self._update_job = self.root.after(interval_ms, self.update_readings)

    def on_refresh_change(self, event=None):
        """当用户更改刷新间隔时，重启定时器（取消旧任务，立即触发一次新调度）"""
        if self._update_job:
            self.root.after_cancel(self._update_job)
        # 立即按新间隔调度下一次更新
        interval_ms = int(self.refresh_var.get() * 1000)
        self._update_job = self.root.after(interval_ms, self.update_readings)
        self.log(f"刷新间隔已更改为 {self.refresh_var.get():.2f}s")

    def on_connect(self):
        if self.ps is not None and self.ps.state != PowerSupply.STATE_DISCONNECTED:
            self.ps.safe_shutdown()
            self.log("已断开连接")
            self.ps = None
            self.set_button_states()
            self.lbl_voltage.config(text="-- V")
            self.lbl_current.config(text="-- A")
            self.lbl_mode.config(text="--")
            self.lbl_power.config(text="-- W")
            return
        port = self.port_var.get().strip()
        baud = self.baud_var.get()
        try:
            self.ps = PowerSupply(port, baud)
            self.ps.connect()
            self.log(f"成功连接到 {port} (波特率 {baud})")
            self.set_button_states()
            # 启动定时刷新（首次立即执行一次）
            self.update_readings()
        except Exception as e:
            messagebox.showerror("连接失败", str(e))
            self.ps = None

    def on_set(self):
        try:
            v = self.voltage_var.get()
            c = self.current_var.get()
            if v <= 0 or c <= 0:
                raise ValueError("电压和电流必须为正数")
            self.ps.set_voltage(v)
            self.ps.set_current(c)
            self.log(f"设定电压={v:.2f}V, 电流={c:.2f}A")
        except Exception as e:
            messagebox.showerror("设定失败", str(e))

    def on_start(self):
        try:
            self.ps.start_output()
            self.log("输出已启动")
            self.set_button_states()
        except Exception as e:
            messagebox.showerror("启动失败", str(e))

    def on_stop(self):
        try:
            self.ps.stop_output()
            self.log("输出已停止（状态锁定）")
            self.set_button_states()
        except Exception as e:
            messagebox.showerror("停止失败", str(e))

    def on_disconnect(self):
        try:
            self.ps.disconnect()
            self.log("已断开连接（输出未停止！）")
            self.ps = None
            self.set_button_states()
            self.lbl_voltage.config(text="-- V")
            self.lbl_current.config(text="-- A")
            self.lbl_mode.config(text="--")
            self.lbl_power.config(text="-- W")
        except Exception as e:
            messagebox.showerror("断开失败", str(e))

    def on_exit(self):
        if self._update_job:
            self.root.after_cancel(self._update_job)
        if self.ps is not None:
            self.ps.safe_shutdown()
            self.log("已安全关闭电源")
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = PowerSupplyApp(root)
    root.mainloop()