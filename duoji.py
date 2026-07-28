# ============================================================================
# 德晟串口智能舵机调试工具 v4.01
# 基于 DS第四版协议测试示例.xlsx
# 功能: 所有寄存器读写、下拉选项选择、十六进制数据监视
# ============================================================================

import serial
import serial.tools.list_ports
import struct
import time
from typing import Optional, List, Tuple, Dict, Any
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox, StringVar

# ============================================================================
# 第一部分：协议封装类
# ============================================================================

class DSEServoProtocol:
    """德晟串口智能舵机协议封装类"""
    
    # 指令类型
    CMD_PING = 0x01
    CMD_READ = 0x02
    CMD_WRITE = 0x03
    CMD_REG_WRITE = 0x04
    CMD_ACTION = 0x05
    CMD_RESET = 0x06
    CMD_SYNC_WRITE = 0x83
    
    # 寄存器地址定义
    ADDR_SW_VERSION = 0x03      # 软件版本 (只读)
    ADDR_ID = 0x05              # 舵机ID (读写)
    ADDR_STALL_PROTECT = 0x06   # 堵转保护时间 (读写)
    ADDR_MIN_ANGLE = 0x09       # 最小角度限制 (读写)
    ADDR_MAX_ANGLE = 0x0B       # 最大角度限制 (读写)
    ADDR_TEMP_THRESHOLD = 0x0D  # 温度保护阈值 (读写)
    ADDR_VOLTAGE_MAX = 0x0E     # 电压上限 (读写)
    ADDR_VOLTAGE_MIN = 0x0F     # 电压下限 (读写)
    ADDR_MAX_TORQUE = 0x10      # 最大扭矩 (读写)
    ADDR_OFFSET = 0x14          # 中位调整 (读写)
    ADDR_MOTOR_MODE = 0x1C      # 舵机电机模式 (读写)
    ADDR_MOTOR_DIR = 0x1D       # 电机模式方向 (读写)
    ADDR_BAUDRATE = 0x1E        # 波特率 (读写)
    ADDR_TORQUE_SWITCH = 0x28   # 扭矩开关 (读写)
    ADDR_TARGET_POS = 0x2A      # 目标位置 (读写)
    ADDR_MOVE_TIME = 0x2C       # 运行时间 (读写)
    ADDR_CURRENT = 0x2E         # 当前电流 (只读)
    ADDR_PRESENT_POS = 0x38     # 当前位置 (只读)
    ADDR_PRESENT_SPEED = 0x3A   # 当前速度 (只读)
    ADDR_PRESENT_VOLTAGE = 0x3E # 当前电压 (只读)
    ADDR_PRESENT_TEMP = 0x3F    # 当前温度 (只读)
    ADDR_SPEED_ADJUST = 0x41    # 速度调整 (读写)
    
    def __init__(self, port: str, baudrate: int = 115200, log_callback=None):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self._lock = threading.Lock()
        self.log_callback = log_callback
    
    def _log_hex(self, direction: str, data: bytes, description: str = ""):
        """以十六进制格式输出数据到日志"""
        if self.log_callback:
            hex_str = ' '.join([f'{b:02X}' for b in data])
            self.log_callback(f"[{direction}] {description} [{len(data)}字节] {hex_str}")
    
    def open(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0
            )
            return True
        except Exception as e:
            raise Exception(f"打开串口失败: {e}")
    
    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
    
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open
    
    @staticmethod
    def int16_to_bytes(value: int) -> bytes:
        return struct.pack('>H', value & 0xFFFF)
    
    @staticmethod
    def int16_from_bytes(data: bytes) -> int:
        return struct.unpack('>H', data)[0]
    
    @staticmethod
    def build_packet(servo_id: int, cmd: int, params: bytes = b''):
        if servo_id not in range(1, 251) and servo_id != 254:
            raise ValueError("舵机ID必须在1-250之间，或使用254广播ID")
        
        data_len = 2 + len(params)
        packet = b'\xFF\xFF'
        packet += bytes([servo_id, data_len, cmd])
        packet += params
        
        calc_sum = (servo_id + data_len + cmd + sum(params)) & 0xFF
        checksum = (~calc_sum) & 0xFF
        packet += bytes([checksum])
        
        return packet
    
    @staticmethod
    def parse_response(data: bytes):
        if len(data) < 6:
            raise ValueError("数据包长度不足")
        
        if data[0] != 0xFF or data[1] != 0xFF:
            raise ValueError("无效数据包头")
        
        servo_id = data[2]
        data_len = data[3]
        status = data[4]
        params = data[5:-1]
        checksum = data[-1]
        
        calc_sum = (servo_id + data_len + status + sum(params)) & 0xFF
        calc_checksum = (~calc_sum) & 0xFF
        if calc_checksum != checksum:
            raise ValueError(f"校验和不匹配: 期望0x{checksum:02X}, 实际0x{calc_checksum:02X}")
        
        return servo_id, data_len, status, params, checksum
    
    def send_and_receive(self, packet: bytes, timeout: float = 1.0, 
                         cmd_name: str = "", show_hex: bool = True):
        with self._lock:
            if not self.is_open():
                raise Exception("串口未打开")
            
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            
            self.ser.write(packet)
            if show_hex and self.log_callback:
                hex_str = ' '.join([f'{b:02X}' for b in packet])
                self.log_callback(f"[发送] {cmd_name} [{len(packet)}字节] {hex_str}")
            
            start_time = time.time()
            response = b''
            
            while time.time() - start_time < timeout:
                if self.ser.in_waiting > 0:
                    response += self.ser.read(self.ser.in_waiting)
                    if len(response) >= 6:
                        try:
                            idx = response.index(b'\xFF\xFF')
                            if len(response) >= idx + 6:
                                data_len = response[idx + 3]
                                total_len = idx + 5 + data_len + 1
                                if len(response) >= total_len:
                                    response_packet = response[idx:total_len]
                                    if show_hex and self.log_callback:
                                        hex_str = ' '.join([f'{b:02X}' for b in response_packet])
                                        self.log_callback(f"[接收] 应答 [{len(response_packet)}字节] {hex_str}")
                                    return response_packet
                        except ValueError:
                            pass
                time.sleep(0.001)
            
            if show_hex and self.log_callback:
                self.log_callback(f"[超时] {cmd_name} 无应答")
            return None
    
    # ==================== 指令封装 ====================
    
    def reset(self, servo_id: int):
        """恢复出厂设置"""
        packet = self.build_packet(servo_id, self.CMD_RESET)
        cmd_name = f"恢复出厂 ID={servo_id}"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        if servo_id != 254 and response is None:
            raise TimeoutError("恢复出厂设置超时")
    
    def read_register(self, servo_id: int, address: int, length: int) -> bytes:
        """读取寄存器"""
        params = bytes([address, length])
        packet = self.build_packet(servo_id, self.CMD_READ, params)
        cmd_name = f"读取 0x{address:02X} ({length}字节)"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        if response is None:
            raise TimeoutError(f"读取地址0x{address:02X}超时")
        _, _, status, data, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"舵机状态异常: 0x{status:02X}")
        return data
    
    def write_register(self, servo_id: int, address: int, data: bytes):
        """写入寄存器"""
        params = bytes([address]) + data
        packet = self.build_packet(servo_id, self.CMD_WRITE, params)
        data_hex = ' '.join([f'{b:02X}' for b in data])
        cmd_name = f"写入 0x{address:02X} = {data_hex}"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        if servo_id != 254:
            if response is None:
                raise TimeoutError(f"写入地址0x{address:02X}超时")
            _, _, status, _, _ = self.parse_response(response)
            if status != 0:
                raise Exception(f"写入失败，舵机状态: 0x{status:02X}")
    
    # ==================== 便捷方法 ====================
    
    def get_version(self, servo_id: int) -> str:
        """读取软件版本"""
        data = self.read_register(servo_id, self.ADDR_SW_VERSION, 2)
        major = data[0]
        minor = data[1]
        return f"v{major}.{minor}"
    
    def get_id(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_ID, 1)
        return data[0]
    
    def set_id(self, servo_id: int, new_id: int):
        self.write_register(servo_id, self.ADDR_ID, bytes([new_id]))
    
    def get_stall_protect(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_STALL_PROTECT, 1)
        return data[0]
    
    def set_stall_protect(self, servo_id: int, seconds: int):
        self.write_register(servo_id, self.ADDR_STALL_PROTECT, bytes([seconds & 0xFF]))
    
    def get_min_angle(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MIN_ANGLE, 2)
        return self.int16_from_bytes(data)
    
    def set_min_angle(self, servo_id: int, angle: int):
        self.write_register(servo_id, self.ADDR_MIN_ANGLE, self.int16_to_bytes(angle))
    
    def get_max_angle(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MAX_ANGLE, 2)
        return self.int16_from_bytes(data)
    
    def set_max_angle(self, servo_id: int, angle: int):
        self.write_register(servo_id, self.ADDR_MAX_ANGLE, self.int16_to_bytes(angle))
    
    def get_temp_threshold(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_TEMP_THRESHOLD, 1)
        return data[0]
    
    def set_temp_threshold(self, servo_id: int, temp: int):
        self.write_register(servo_id, self.ADDR_TEMP_THRESHOLD, bytes([temp & 0xFF]))
    
    def get_voltage_max(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_VOLTAGE_MAX, 1)
        return data[0]
    
    def set_voltage_max(self, servo_id: int, voltage: int):
        self.write_register(servo_id, self.ADDR_VOLTAGE_MAX, bytes([voltage & 0xFF]))
    
    def get_voltage_min(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_VOLTAGE_MIN, 1)
        return data[0]
    
    def set_voltage_min(self, servo_id: int, voltage: int):
        self.write_register(servo_id, self.ADDR_VOLTAGE_MIN, bytes([voltage & 0xFF]))
    
    def get_max_torque(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MAX_TORQUE, 2)
        return self.int16_from_bytes(data)
    
    def set_max_torque(self, servo_id: int, torque: int):
        self.write_register(servo_id, self.ADDR_MAX_TORQUE, self.int16_to_bytes(torque))
    
    def get_offset(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_OFFSET, 2)
        return self.int16_from_bytes(data)
    
    def set_offset(self, servo_id: int, offset: int):
        self.write_register(servo_id, self.ADDR_OFFSET, self.int16_to_bytes(offset))
    
    def get_motor_mode(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MOTOR_MODE, 1)
        return data[0]
    
    def set_motor_mode(self, servo_id: int, mode: int):
        self.write_register(servo_id, self.ADDR_MOTOR_MODE, bytes([mode & 0xFF]))
    
    def get_motor_dir(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MOTOR_DIR, 1)
        return data[0]
    
    def set_motor_dir(self, servo_id: int, direction: int):
        self.write_register(servo_id, self.ADDR_MOTOR_DIR, bytes([direction & 0xFF]))
    
    def get_baudrate(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_BAUDRATE, 1)
        return data[0]
    
    def set_baudrate(self, servo_id: int, baud_code: int):
        self.write_register(servo_id, self.ADDR_BAUDRATE, bytes([baud_code & 0xFF]))
    
    def get_torque(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_TORQUE_SWITCH, 1)
        return data[0]
    
    def set_torque(self, servo_id: int, enable: bool):
        self.write_register(servo_id, self.ADDR_TORQUE_SWITCH, bytes([0x01 if enable else 0x00]))
    
    def get_target_position(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_TARGET_POS, 2)
        return self.int16_from_bytes(data)
    
    def set_target_position(self, servo_id: int, position: int, move_time: int = 0):
        self.write_register(servo_id, self.ADDR_TARGET_POS, self.int16_to_bytes(position))
        if move_time > 0:
            self.write_register(servo_id, self.ADDR_MOVE_TIME, self.int16_to_bytes(move_time))
    
    def get_move_time(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_MOVE_TIME, 2)
        return self.int16_from_bytes(data)
    
    def get_current(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_CURRENT, 2)
        return self.int16_from_bytes(data)
    
    def get_present_position(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_PRESENT_POS, 2)
        return self.int16_from_bytes(data)
    
    def get_present_speed(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_PRESENT_SPEED, 2)
        return self.int16_from_bytes(data)
    
    def get_present_voltage(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_PRESENT_VOLTAGE, 1)
        return data[0]
    
    def get_present_temp(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_PRESENT_TEMP, 1)
        return data[0]
    
    def get_speed_adjust(self, servo_id: int) -> int:
        data = self.read_register(servo_id, self.ADDR_SPEED_ADJUST, 2)
        return self.int16_from_bytes(data)
    
    def set_speed_adjust(self, servo_id: int, speed: int):
        self.write_register(servo_id, self.ADDR_SPEED_ADJUST, self.int16_to_bytes(speed))


# ============================================================================
# 第二部分：图形用户界面
# ============================================================================

class ServoApp:
    """舵机调试工具GUI - 包含所有寄存器操作"""
    
    def __init__(self, root):
        self.root = root
        self.root.title("德晟舵机调试工具 v4.01 - 完整指令版")
        self.root.geometry("1200x800")
        
        self.servo = None
        self.protocol = None
        
        # 波特率映射表
        self.BAUDRATE_MAP = {
            1: 9600, 2: 38400, 3: 57600, 4: 76800,
            5: 115200, 6: 128000, 7: 250000, 8: 500000, 9: 1000000
        }
        
        self._create_widgets()
        self._update_com_ports()
    
    def _create_widgets(self):
        """创建界面组件"""
        # 主框架
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # 创建左右分栏
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))
        
        right_frame = ttk.Frame(main_frame, width=500)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(5, 0))
        
        # ========== 左栏：串口设置和参数 ==========
        
        # 串口设置
        port_frame = ttk.LabelFrame(left_frame, text="串口设置", padding="5")
        port_frame.pack(fill=tk.X, pady=5)
        
        row1 = ttk.Frame(port_frame)
        row1.pack(fill=tk.X, pady=2)
        
        ttk.Label(row1, text="端口:").pack(side=tk.LEFT, padx=5)
        self.port_var = StringVar()
        self.port_combo = ttk.Combobox(row1, textvariable=self.port_var, width=12)
        self.port_combo.pack(side=tk.LEFT, padx=5)
        
        ttk.Label(row1, text="波特率:").pack(side=tk.LEFT, padx=5)
        self.baud_var = StringVar(value="115200")
        self.baud_combo = ttk.Combobox(row1, textvariable=self.baud_var,
                                       values=["9600", "38400", "57600", "76800",
                                               "115200", "128000", "250000", "500000", "1000000"],
                                       width=10)
        self.baud_combo.pack(side=tk.LEFT, padx=5)
        
        self.connect_btn = ttk.Button(row1, text="连接", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=10)
        ttk.Button(row1, text="刷新", command=self._update_com_ports).pack(side=tk.LEFT, padx=5)
        
        # 舵机ID
        row2 = ttk.Frame(port_frame)
        row2.pack(fill=tk.X, pady=2)
        ttk.Label(row2, text="舵机ID:").pack(side=tk.LEFT, padx=5)
        self.servo_id_var = StringVar(value="1")
        ttk.Entry(row2, textvariable=self.servo_id_var, width=8).pack(side=tk.LEFT, padx=5)
        ttk.Label(row2, text="(1-250, 254=广播)").pack(side=tk.LEFT, padx=5)
        
        # 状态显示
        status_frame = ttk.LabelFrame(left_frame, text="舵机状态", padding="5")
        status_frame.pack(fill=tk.X, pady=5)
        
        self.status_text = StringVar(value="就绪")
        ttk.Label(status_frame, textvariable=self.status_text, font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=10)
        self.status_label = ttk.Label(status_frame, text="● 未连接", foreground="red")
        self.status_label.pack(side=tk.RIGHT, padx=10)
        
        # ========== 寄存器操作选项卡 ==========
        notebook = ttk.Notebook(left_frame)
        notebook.pack(fill=tk.BOTH, expand=True, pady=5)
        
        # 创建各个选项卡
        self._create_system_tab(notebook)
        self._create_motor_tab(notebook)
        self._create_position_tab(notebook)
        self._create_readonly_tab(notebook)
        self._create_test_tab(notebook)
        
        # ========== 右栏：日志 ==========
        log_frame = ttk.LabelFrame(right_frame, text="日志 (十六进制)", padding="5")
        log_frame.pack(fill=tk.BOTH, expand=True)
        
        self.log_text = scrolledtext.ScrolledText(log_frame, height=25, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        
        # 日志颜色标签
        self.log_text.tag_config("send", foreground="blue")
        self.log_text.tag_config("receive", foreground="green")
        self.log_text.tag_config("error", foreground="red")
        self.log_text.tag_config("info", foreground="black")
        
        log_btn_frame = ttk.Frame(log_frame)
        log_btn_frame.pack(fill=tk.X, pady=2)
        ttk.Button(log_btn_frame, text="清空日志", 
                  command=lambda: self.log_text.delete(1.0, tk.END)).pack(side=tk.RIGHT, padx=5)
    
    def _create_system_tab(self, notebook):
        """系统参数选项卡"""
        tab = ttk.Frame(notebook)
        notebook.add(tab, text="系统参数")
        
        # 使用Canvas+Scrollbar实现滚动
        canvas = tk.Canvas(tab, highlightthickness=0)
        scrollbar = ttk.Scrollbar(tab, orient="vertical", command=canvas.yview)
        scroll_frame = ttk.Frame(canvas)
        
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas_frame = canvas.create_window((0, 0), window=scroll_frame, anchor="nw", width=450)
        
        def configure_scroll(event):
            canvas.configure(scrollregion=canvas.bbox("all"))
        scroll_frame.bind("<Configure>", configure_scroll)
        
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        
        # 参数列表
        params = [
            ("软件版本", "读取", self._read_version, None, None),
            ("舵机ID", "读写", self._read_id, self._write_id, self._create_id_widget),
            ("堵转保护时间(s)", "读写", self._read_stall, self._write_stall, None),
            ("最小角度", "读写", self._read_min_angle, self._write_min_angle, None),
            ("最大角度", "读写", self._read_max_angle, self._write_max_angle, None),
            ("温度阈值(°C)", "读写", self._read_temp_thresh, self._write_temp_thresh, None),
            ("电压上限(V)", "读写", self._read_voltage_max, self._write_voltage_max, None),
            ("电压下限(V)", "读写", self._read_voltage_min, self._write_voltage_min, None),
            ("最大扭矩", "读写", self._read_torque, self._write_torque, None),
            ("中位调整", "读写", self._read_offset, self._write_offset, None),
            ("波特率", "读写", self._read_baudrate, self._write_baudrate, self._create_baudrate_widget),
        ]
        
        self.system_widgets = {}
        for i, (name, mode, read_func, write_func, widget_func) in enumerate(params):
            frame = ttk.Frame(scroll_frame)
            frame.pack(fill=tk.X, pady=3)
            
            ttk.Label(frame, text=name, width=18).pack(side=tk.LEFT, padx=5)
            
            # 值显示/输入
            if widget_func:
                widget_func(frame, name)
            else:
                var = StringVar()
                entry = ttk.Entry(frame, textvariable=var, width=12)
                entry.pack(side=tk.LEFT, padx=5)
                self.system_widgets[f"{name}_var"] = var
                self.system_widgets[f"{name}_entry"] = entry
            
            # 读取按钮
            if "读" in mode:
                ttk.Button(frame, text="读取", 
                          command=lambda f=read_func: self._safe_operation(f)).pack(side=tk.LEFT, padx=2)
            
            # 写入按钮
            if "写" in mode:
                ttk.Button(frame, text="写入", 
                          command=lambda f=write_func: self._safe_operation(f)).pack(side=tk.LEFT, padx=2)
    
    def _create_motor_tab(self, notebook):
        """电机控制选项卡"""
        tab = ttk.Frame(notebook)
        notebook.add(tab, text="电机控制")
        
        # 电机模式
        frame1 = ttk.Frame(tab)
        frame1.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame1, text="电机模式:", width=15).pack(side=tk.LEFT)
        
        self.motor_mode_var = StringVar(value="0x01")
        mode_combo = ttk.Combobox(frame1, textvariable=self.motor_mode_var, 
                                  values=["0x01:舵机模式", "0x00:电机模式"], width=20)
        mode_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(frame1, text="读取", command=self._read_motor_mode).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame1, text="写入", command=self._write_motor_mode).pack(side=tk.LEFT, padx=5)
        
        # 电机方向
        frame2 = ttk.Frame(tab)
        frame2.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame2, text="电机方向:", width=15).pack(side=tk.LEFT)
        
        self.motor_dir_var = StringVar(value="0x01")
        dir_combo = ttk.Combobox(frame2, textvariable=self.motor_dir_var,
                                 values=["0x01:正方向", "0x00:反方向"], width=20)
        dir_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(frame2, text="读取", command=self._read_motor_dir).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame2, text="写入", command=self._write_motor_dir).pack(side=tk.LEFT, padx=5)
        
        # 扭矩开关
        frame3 = ttk.Frame(tab)
        frame3.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame3, text="扭矩开关:", width=15).pack(side=tk.LEFT)
        
        self.torque_var = StringVar(value="开启")
        torque_combo = ttk.Combobox(frame3, textvariable=self.torque_var,
                                    values=["开启", "关闭"], width=20)
        torque_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(frame3, text="读取", command=self._read_torque_switch).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame3, text="写入", command=self._write_torque_switch).pack(side=tk.LEFT, padx=5)
        
        # 速度调整
        frame4 = ttk.Frame(tab)
        frame4.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame4, text="速度调整 (0-100):", width=15).pack(side=tk.LEFT)
        
        self.speed_adj_var = StringVar(value="0")
        ttk.Entry(frame4, textvariable=self.speed_adj_var, width=10).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame4, text="读取", command=self._read_speed_adjust).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame4, text="写入", command=self._write_speed_adjust).pack(side=tk.LEFT, padx=5)
        
        # 恢复出厂
        frame5 = ttk.Frame(tab)
        frame5.pack(fill=tk.X, pady=20, padx=10)
        ttk.Button(frame5, text="⚠ 恢复出厂设置", 
                  command=self._cmd_reset, width=20).pack(side=tk.LEFT, padx=5)
    
    def _create_position_tab(self, notebook):
        """位置控制选项卡"""
        tab = ttk.Frame(notebook)
        notebook.add(tab, text="位置控制")
        
        # 目标位置
        frame1 = ttk.Frame(tab)
        frame1.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame1, text="目标位置 (0-4095):", width=18).pack(side=tk.LEFT)
        
        self.target_pos_var = StringVar(value="2048")
        ttk.Entry(frame1, textvariable=self.target_pos_var, width=10).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame1, text="读取", command=self._read_target_pos).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame1, text="写入", command=self._write_target_pos).pack(side=tk.LEFT, padx=5)
        
        # 运行时间
        frame2 = ttk.Frame(tab)
        frame2.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame2, text="运行时间 (ms):", width=18).pack(side=tk.LEFT)
        
        self.move_time_var = StringVar(value="1000")
        ttk.Entry(frame2, textvariable=self.move_time_var, width=10).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame2, text="读取", command=self._read_move_time).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame2, text="写入", command=self._write_move_time).pack(side=tk.LEFT, padx=5)
        
        # 当前位置 (只读)
        frame3 = ttk.Frame(tab)
        frame3.pack(fill=tk.X, pady=10, padx=10)
        ttk.Label(frame3, text="当前位置:", width=18).pack(side=tk.LEFT)
        self.present_pos_var = StringVar(value="--")
        ttk.Label(frame3, textvariable=self.present_pos_var, font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame3, text="刷新", command=self._read_present_pos).pack(side=tk.LEFT, padx=5)
        
        # 当前速度 (只读)
        frame4 = ttk.Frame(tab)
        frame4.pack(fill=tk.X, pady=5, padx=10)
        ttk.Label(frame4, text="当前速度 (度/秒):", width=18).pack(side=tk.LEFT)
        self.present_speed_var = StringVar(value="--")
        ttk.Label(frame4, textvariable=self.present_speed_var, font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame4, text="刷新", command=self._read_present_speed).pack(side=tk.LEFT, padx=5)
        
        # 转动按钮
        frame5 = ttk.Frame(tab)
        frame5.pack(fill=tk.X, pady=20, padx=10)
        ttk.Button(frame5, text="▶ 转动", command=self._cmd_move, width=15).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame5, text="■ 停止", command=self._cmd_stop, width=15).pack(side=tk.LEFT, padx=5)
    
    def _create_readonly_tab(self, notebook):
        """只读参数选项卡"""
        tab = ttk.Frame(notebook)
        notebook.add(tab, text="状态监控")
        
        # 参数列表
        params = [
            ("当前电流 (mA)", self._read_current, "current_var"),
            ("当前电压 (V)", self._read_voltage, "voltage_var"),
            ("当前温度 (°C)", self._read_temp, "temp_var"),
        ]
        
        for i, (name, read_func, var_name) in enumerate(params):
            frame = ttk.Frame(tab)
            frame.pack(fill=tk.X, pady=5, padx=10)
            
            ttk.Label(frame, text=name, width=20).pack(side=tk.LEFT)
            var = StringVar(value="--")
            ttk.Label(frame, textvariable=var, font=("Arial", 10, "bold"), width=10).pack(side=tk.LEFT, padx=5)
            ttk.Button(frame, text="刷新", command=lambda f=read_func, v=var: self._safe_readonly(f, v)).pack(side=tk.LEFT, padx=5)
            setattr(self, var_name, var)
        
        # 批量刷新
        frame_btn = ttk.Frame(tab)
        frame_btn.pack(fill=tk.X, pady=20, padx=10)
        ttk.Button(frame_btn, text="刷新所有状态", 
                  command=self._refresh_all_status, width=20).pack(side=tk.LEFT, padx=5)
    
    def _create_test_tab(self, notebook):
        """测试示例选项卡"""
        tab = ttk.Frame(notebook)
        notebook.add(tab, text="测试示例")
        
        # 测试示例列表
        test_frame = ttk.LabelFrame(tab, text="协议测试示例", padding="10")
        test_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # 示例列表
        examples = [
            ("恢复出厂设置", self._test_reset),
            ("读取软件版本", self._test_version),
            ("读取/设置ID", self._test_id),
            ("读取/设置堵转保护", self._test_stall),
            ("读取/设置角度限制", self._test_angle),
            ("读取/设置温度阈值", self._test_temp),
            ("读取/设置电压范围", self._test_voltage),
            ("读取/设置扭矩", self._test_torque),
            ("读取/设置电机模式", self._test_motor_mode),
            ("读取/设置波特率", self._test_baudrate),
            ("位置控制测试", self._test_position),
            ("读取所有状态", self._test_status),
        ]
        
        # 创建按钮网格
        for i, (name, func) in enumerate(examples):
            row = i // 4
            col = i % 4
            frame = ttk.Frame(test_frame)
            frame.grid(row=row, column=col, padx=5, pady=5, sticky="w")
            ttk.Button(frame, text=name, command=func, width=18).pack()
    
    # ==================== 辅助函数 ====================
    
    def _log(self, message: str, tag: str = "info"):
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, f"[{timestamp}] ", "info")
        self.log_text.insert(tk.END, f"{message}\n", tag)
        self.log_text.see(tk.END)
    
    def _safe_operation(self, func):
        """安全执行操作，捕获异常"""
        if not self._check_connected():
            return
        try:
            func()
        except Exception as e:
            self._log(f"操作失败: {e}", "error")
    
    def _safe_readonly(self, func, var):
        """安全执行只读操作"""
        if not self._check_connected():
            return
        try:
            result = func()
            var.set(str(result))
        except Exception as e:
            self._log(f"读取失败: {e}", "error")
            var.set("错误")
    
    def _check_connected(self) -> bool:
        if self.servo is None:
            self._log("请先连接舵机", "error")
            return False
        return True
    
    def _get_servo_id(self) -> int:
        try:
            return int(self.servo_id_var.get())
        except ValueError:
            raise ValueError("舵机ID必须是数字")
    
    def _get_value(self, var, name: str, min_val=None, max_val=None):
        """获取输入值"""
        try:
            val = int(var.get())
            if min_val is not None and val < min_val:
                raise ValueError(f"{name}不能小于{min_val}")
            if max_val is not None and val > max_val:
                raise ValueError(f"{name}不能大于{max_val}")
            return val
        except ValueError as e:
            raise ValueError(f"{name}无效: {e}")
    
    def _update_com_ports(self):
        ports = serial.tools.list_ports.comports()
        port_list = [p.device for p in ports]
        self.port_combo['values'] = port_list
        if port_list and not self.port_var.get():
            self.port_var.set(port_list[0])
    
    def _toggle_connect(self):
        if self.servo is None:
            try:
                port = self.port_var.get()
                baud = int(self.baud_var.get())
                self.protocol = DSEServoProtocol(port, baud, log_callback=self._log)
                self.protocol.open()
                self.servo = self.protocol
                self.connect_btn.config(text="断开")
                self.status_label.config(text="● 已连接", foreground="green")
                self._log(f"已连接到 {port} @ {baud}bps", "info")
            except Exception as e:
                self._log(f"连接失败: {e}", "error")
                messagebox.showerror("错误", f"连接失败: {e}")
        else:
            try:
                self.protocol.close()
            except:
                pass
            self.protocol = None
            self.servo = None
            self.connect_btn.config(text="连接")
            self.status_label.config(text="● 未连接", foreground="red")
            self._log("已断开连接", "info")
    
    # ==================== 系统参数操作 ====================
    
    def _read_version(self):
        sid = self._get_servo_id()
        ver = self.protocol.get_version(sid)
        self._log(f"软件版本: {ver}", "info")
        self.system_widgets["软件版本_var"].set(ver)
    
    def _read_id(self):
        sid = self._get_servo_id()
        val = self.protocol.get_id(sid)
        self._log(f"舵机ID: {val}", "info")
        self.system_widgets["舵机ID_var"].set(str(val))
    
    def _write_id(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["舵机ID_var"], "舵机ID", 1, 250)
        self.protocol.set_id(sid, val)
        self._log(f"舵机ID已设置为: {val}", "info")
    
    def _create_id_widget(self, parent, name):
        var = StringVar()
        entry = ttk.Entry(parent, textvariable=var, width=12)
        entry.pack(side=tk.LEFT, padx=5)
        self.system_widgets[f"{name}_var"] = var
    
    def _read_stall(self):
        sid = self._get_servo_id()
        val = self.protocol.get_stall_protect(sid)
        self._log(f"堵转保护时间: {val}秒", "info")
        self.system_widgets["堵转保护时间(s)_var"].set(str(val))
    
    def _write_stall(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["堵转保护时间(s)_var"], "堵转保护时间", 0, 255)
        self.protocol.set_stall_protect(sid, val)
        self._log(f"堵转保护时间已设置为: {val}秒", "info")
    
    def _read_min_angle(self):
        sid = self._get_servo_id()
        val = self.protocol.get_min_angle(sid)
        self._log(f"最小角度: {val}", "info")
        self.system_widgets["最小角度_var"].set(str(val))
    
    def _write_min_angle(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["最小角度_var"], "最小角度", 0, 4095)
        self.protocol.set_min_angle(sid, val)
        self._log(f"最小角度已设置为: {val}", "info")
    
    def _read_max_angle(self):
        sid = self._get_servo_id()
        val = self.protocol.get_max_angle(sid)
        self._log(f"最大角度: {val}", "info")
        self.system_widgets["最大角度_var"].set(str(val))
    
    def _write_max_angle(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["最大角度_var"], "最大角度", 0, 4095)
        self.protocol.set_max_angle(sid, val)
        self._log(f"最大角度已设置为: {val}", "info")
    
    def _read_temp_thresh(self):
        sid = self._get_servo_id()
        val = self.protocol.get_temp_threshold(sid)
        self._log(f"温度阈值: {val}°C", "info")
        self.system_widgets["温度阈值(°C)_var"].set(str(val))
    
    def _write_temp_thresh(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["温度阈值(°C)_var"], "温度阈值", 30, 150)
        self.protocol.set_temp_threshold(sid, val)
        self._log(f"温度阈值已设置为: {val}°C", "info")
    
    def _read_voltage_max(self):
        sid = self._get_servo_id()
        val = self.protocol.get_voltage_max(sid)
        self._log(f"电压上限: {val}V", "info")
        self.system_widgets["电压上限(V)_var"].set(str(val))
    
    def _write_voltage_max(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["电压上限(V)_var"], "电压上限", 0, 255)
        self.protocol.set_voltage_max(sid, val)
        self._log(f"电压上限已设置为: {val}V", "info")
    
    def _read_voltage_min(self):
        sid = self._get_servo_id()
        val = self.protocol.get_voltage_min(sid)
        self._log(f"电压下限: {val}V", "info")
        self.system_widgets["电压下限(V)_var"].set(str(val))
    
    def _write_voltage_min(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["电压下限(V)_var"], "电压下限", 0, 255)
        self.protocol.set_voltage_min(sid, val)
        self._log(f"电压下限已设置为: {val}V", "info")
    
    def _read_torque(self):
        sid = self._get_servo_id()
        val = self.protocol.get_max_torque(sid)
        self._log(f"最大扭矩: {val}", "info")
        self.system_widgets["最大扭矩_var"].set(str(val))
    
    def _write_torque(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["最大扭矩_var"], "最大扭矩", 0, 1000)
        self.protocol.set_max_torque(sid, val)
        self._log(f"最大扭矩已设置为: {val}", "info")
    
    def _read_offset(self):
        sid = self._get_servo_id()
        val = self.protocol.get_offset(sid)
        self._log(f"中位调整: {val}", "info")
        self.system_widgets["中位调整_var"].set(str(val))
    
    def _write_offset(self):
        sid = self._get_servo_id()
        val = self._get_value(self.system_widgets["中位调整_var"], "中位调整", -32768, 32767)
        self.protocol.set_offset(sid, val)
        self._log(f"中位调整已设置为: {val}", "info")
    
    def _read_baudrate(self):
        sid = self._get_servo_id()
        code = self.protocol.get_baudrate(sid)
        baud = self.BAUDRATE_MAP.get(code, code)
        self._log(f"波特率代码: {code} ({baud}bps)", "info")
        self.system_widgets["波特率_var"].set(str(code))
    
    def _write_baudrate(self):
        sid = self._get_servo_id()
        code = self._get_value(self.system_widgets["波特率_var"], "波特率代码", 0, 9)
        self.protocol.set_baudrate(sid, code)
        baud = self.BAUDRATE_MAP.get(code, code)
        self._log(f"波特率已设置为代码: {code} ({baud}bps)，需要重启生效", "info")
    
    def _create_baudrate_widget(self, parent, name):
        var = StringVar()
        combo = ttk.Combobox(parent, textvariable=var, width=12,
                             values=["1=9600", "2=38400", "3=57600", "4=76800",
                                     "5=115200", "6=128000", "7=250000", 
                                     "8=500000", "9=1000000"])
        combo.pack(side=tk.LEFT, padx=5)
        self.system_widgets[f"{name}_var"] = var
    
    # ==================== 电机控制操作 ====================
    
    def _read_motor_mode(self):
        sid = self._get_servo_id()
        val = self.protocol.get_motor_mode(sid)
        mode = "舵机模式" if val == 0x01 else "电机模式"
        self._log(f"电机模式: 0x{val:02X} ({mode})", "info")
        self.motor_mode_var.set(f"0x{val:02X}:{mode}")
    
    def _write_motor_mode(self):
        sid = self._get_servo_id()
        val_str = self.motor_mode_var.get()
        if "0x01" in val_str:
            val = 0x01
        else:
            val = 0x00
        self.protocol.set_motor_mode(sid, val)
        self._log(f"电机模式已设置: 0x{val:02X}", "info")
    
    def _read_motor_dir(self):
        sid = self._get_servo_id()
        val = self.protocol.get_motor_dir(sid)
        dir_str = "正方向" if val == 0x01 else "反方向"
        self._log(f"电机方向: 0x{val:02X} ({dir_str})", "info")
        self.motor_dir_var.set(f"0x{val:02X}:{dir_str}")
    
    def _write_motor_dir(self):
        sid = self._get_servo_id()
        val_str = self.motor_dir_var.get()
        if "0x01" in val_str:
            val = 0x01
        else:
            val = 0x00
        self.protocol.set_motor_dir(sid, val)
        self._log(f"电机方向已设置: 0x{val:02X}", "info")
    
    def _read_torque_switch(self):
        sid = self._get_servo_id()
        val = self.protocol.get_torque(sid)
        state = "开启" if val != 0 else "关闭"
        self._log(f"扭矩开关: {state}", "info")
        self.torque_var.set(state)
    
    def _write_torque_switch(self):
        sid = self._get_servo_id()
        enable = "开启" in self.torque_var.get()
        self.protocol.set_torque(sid, enable)
        self._log(f"扭矩开关已{'开启' if enable else '关闭'}", "info")
    
    def _read_speed_adjust(self):
        sid = self._get_servo_id()
        val = self.protocol.get_speed_adjust(sid)
        self._log(f"速度调整: {val}", "info")
        self.speed_adj_var.set(str(val))
    
    def _write_speed_adjust(self):
        sid = self._get_servo_id()
        val = self._get_value(self.speed_adj_var, "速度调整", 0, 100)
        self.protocol.set_speed_adjust(sid, val)
        self._log(f"速度调整已设置为: {val}", "info")
    
    def _cmd_reset(self):
        if not self._check_connected():
            return
        if not messagebox.askyesno("确认", "确定要恢复出厂设置吗？"):
            return
        try:
            sid = self._get_servo_id()
            self.protocol.reset(sid)
            self._log(f"舵机{sid}已恢复出厂设置", "info")
        except Exception as e:
            self._log(f"恢复出厂失败: {e}", "error")
    
    # ==================== 位置控制操作 ====================
    
    def _read_target_pos(self):
        sid = self._get_servo_id()
        val = self.protocol.get_target_position(sid)
        self._log(f"目标位置: {val}", "info")
        self.target_pos_var.set(str(val))
    
    def _write_target_pos(self):
        sid = self._get_servo_id()
        pos = self._get_value(self.target_pos_var, "目标位置", 0, 4095)
        self.protocol.set_target_position(sid, pos)
        self._log(f"目标位置已设置为: {pos}", "info")
    
    def _read_move_time(self):
        sid = self._get_servo_id()
        val = self.protocol.get_move_time(sid)
        self._log(f"运行时间: {val}ms", "info")
        self.move_time_var.set(str(val))
    
    def _write_move_time(self):
        sid = self._get_servo_id()
        val = self._get_value(self.move_time_var, "运行时间", 0, 65535)
        self.protocol.write_register(sid, self.protocol.ADDR_MOVE_TIME, 
                                     self.protocol.int16_to_bytes(val))
        self._log(f"运行时间已设置为: {val}ms", "info")
    
    def _read_present_pos(self):
        sid = self._get_servo_id()
        val = self.protocol.get_present_position(sid)
        self._log(f"当前位置: {val}", "info")
        self.present_pos_var.set(str(val))
    
    def _read_present_speed(self):
        sid = self._get_servo_id()
        val = self.protocol.get_present_speed(sid)
        self._log(f"当前速度: {val}度/秒", "info")
        self.present_speed_var.set(str(val))
    
    def _cmd_move(self):
        if not self._check_connected():
            return
        try:
            sid = self._get_servo_id()
            pos = self._get_value(self.target_pos_var, "目标位置", 0, 4095)
            move_time = self._get_value(self.move_time_var, "运行时间", 0, 65535)
            self.protocol.set_target_position(sid, pos, move_time)
            self._log(f"舵机{sid}转动到位置{pos}, 时间{move_time}ms", "info")
        except Exception as e:
            self._log(f"转动失败: {e}", "error")
    
    def _cmd_stop(self):
        if not self._check_connected():
            return
        try:
            sid = self._get_servo_id()
            pos = self.protocol.get_present_position(sid)
            self.protocol.set_target_position(sid, pos, 0)
            self._log(f"舵机{sid}已停止", "info")
        except Exception as e:
            self._log(f"停止失败: {e}", "error")
    
    # ==================== 只读参数操作 ====================
    
    def _read_current(self):
        sid = self._get_servo_id()
        val = self.protocol.get_current(sid)
        self._log(f"当前电流: {val}mA", "info")
        return val
    
    def _read_voltage(self):
        sid = self._get_servo_id()
        val = self.protocol.get_present_voltage(sid)
        self._log(f"当前电压: {val}V", "info")
        return val
    
    def _read_temp(self):
        sid = self._get_servo_id()
        val = self.protocol.get_present_temp(sid)
        self._log(f"当前温度: {val}°C", "info")
        return val
    
    def _refresh_all_status(self):
        if not self._check_connected():
            return
        try:
            sid = self._get_servo_id()
            
            pos = self.protocol.get_present_position(sid)
            self.present_pos_var.set(str(pos))
            
            speed = self.protocol.get_present_speed(sid)
            self.present_speed_var.set(str(speed))
            
            current = self.protocol.get_current(sid)
            self.current_var.set(str(current))
            
            voltage = self.protocol.get_present_voltage(sid)
            self.voltage_var.set(str(voltage))
            
            temp = self.protocol.get_present_temp(sid)
            self.temp_var.set(str(temp))
            
            self._log(f"所有状态已刷新: 位置={pos}, 速度={speed}, 电流={current}mA, 电压={voltage}V, 温度={temp}°C", "info")
        except Exception as e:
            self._log(f"刷新状态失败: {e}", "error")
    
    # ==================== 测试示例 ====================
    
    def _test_reset(self):
        self._cmd_reset()
    
    def _test_version(self):
        self._read_version()
    
    def _test_id(self):
        self._read_id()
        # 写回原值（不做实际修改）
        self._log("ID读取测试完成", "info")
    
    def _test_stall(self):
        self._read_stall()
        self._log("堵转保护测试完成", "info")
    
    def _test_angle(self):
        self._read_min_angle()
        self._read_max_angle()
        self._log("角度限制测试完成", "info")
    
    def _test_temp(self):
        self._read_temp_thresh()
        self._log("温度阈值测试完成", "info")
    
    def _test_voltage(self):
        self._read_voltage_max()
        self._read_voltage_min()
        self._log("电压范围测试完成", "info")
    
    def _test_torque(self):
        self._read_torque()
        self._log("扭矩测试完成", "info")
    
    def _test_motor_mode(self):
        self._read_motor_mode()
        self._read_motor_dir()
        self._log("电机模式测试完成", "info")
    
    def _test_baudrate(self):
        self._read_baudrate()
        self._log("波特率测试完成", "info")
    
    def _test_position(self):
        sid = self._get_servo_id()
        try:
            pos = self.protocol.get_present_position(sid)
            self._log(f"当前位置: {pos}", "info")
            # 转动到当前位置+100（如果不超过4095）
            new_pos = min(pos + 100, 4095)
            self.protocol.set_target_position(sid, new_pos, 500)
            self._log(f"转动到: {new_pos}, 时间500ms", "info")
        except Exception as e:
            self._log(f"位置测试失败: {e}", "error")
    
    def _test_status(self):
        self._refresh_all_status()


# ============================================================================
# 程序入口
# ============================================================================

def main():
    root = tk.Tk()
    app = ServoApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()