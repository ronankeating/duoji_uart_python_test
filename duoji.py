import serial
import serial.tools.list_ports
import struct
import time
from typing import Optional, List, Tuple
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
from tkinter import font as tkfont

class DSEServoProtocol:
    """德晟串口智能舵机协议封装"""
    
    # 指令类型
    CMD_PING = 0x01
    CMD_READ = 0x02
    CMD_WRITE = 0x03
    CMD_REG_WRITE = 0x04
    CMD_ACTION = 0x05
    CMD_RESET = 0x06
    CMD_SYNC_WRITE = 0x83
    
    # 地址定义
    ADDR_SW_VERSION = 0x03
    ADDR_ID = 0x05
    ADDR_STALL_PROTECT = 0x06
    ADDR_MIN_ANGLE = 0x09
    ADDR_MAX_ANGLE = 0x0A
    ADDR_TEMP_THRESHOLD = 0x0C
    ADDR_VOLTAGE_MAX = 0x0E
    ADDR_VOLTAGE_MIN = 0x0F
    ADDR_MAX_TORQUE = 0x10
    ADDR_OFFSET = 0x15
    ADDR_POSITION_1 = 0x17
    ADDR_POSITION_2 = 0x19
    ADDR_POSITION_3 = 0x1B
    ADDR_MOTOR_MODE = 0x1C
    ADDR_MOTOR_DIR = 0x1D
    ADDR_BAUDRATE = 0x1E
    ADDR_TORQUE_SWITCH = 0x28
    ADDR_TARGET_POS = 0x2A
    ADDR_MOVE_TIME = 0x2C
    ADDR_CURRENT = 0x2E
    ADDR_PRESENT_POS = 0x38
    ADDR_PRESENT_SPEED = 0x3A
    ADDR_RUN_SAVED_POS = 0x3C
    ADDR_PRESENT_VOLTAGE = 0x3E
    ADDR_PRESENT_TEMP = 0x3F
    ADDR_REG_FLAG = 0x40
    ADDR_SPEED_ADJUST = 0x41
    
    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self._lock = threading.Lock()
        self._response_callback = None
    
    def open(self):
        """打开串口"""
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
        """关闭串口"""
        if self.ser and self.ser.is_open:
            self.ser.close()
    
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open
    
    @staticmethod
    def calc_checksum(data: bytes) -> int:
        """计算校验和求和后取反"""
        total = sum(data) & 0xFF
        checksum = (~total) & 0xFF
        return checksum
    
    @staticmethod
    def int16_to_bytes(value: int) -> bytes:
        """将16位整数转为大端字节序"""
        return struct.pack('>H', value & 0xFFFF)
    
    @staticmethod
    def int16_from_bytes(data: bytes) -> int:
        """从大端字节序解析16位整数"""
        return struct.unpack('>H', data)[0]
    
    @staticmethod
    def build_packet(servo_id: int, cmd: int, params: bytes = b'') -> bytes:
        """
        构建数据包
        servo_id: 舵机ID (1-250, 254为广播)
        cmd: 指令类型
        params: 参数数据
        """
        if servo_id not in range(1, 251) and servo_id != 254:
            raise ValueError("舵机ID必须在1-250之间，或使用254广播ID")
        
        # 数据长度 = ID(1) + 指令类型(1) + 参数长度
        data_len = 2 + len(params)
        packet = b'\xFF\xFF'  # 字头
        packet += bytes([servo_id, data_len, cmd])
        packet += params
        
        # 计算校验和 (ID + 数据长度 + 指令类型 + 参数)
        checksum = (servo_id + data_len + cmd + sum(params)) & 0xFF
        packet += bytes([checksum])
        
        return packet
    
    @staticmethod
    def parse_response(data: bytes) -> Tuple[int, int, int, bytes, int]:
        """
        解析舵机应答包
        返回: (舵机ID, 数据长度, 舵机状态, 参数, 校验和)
        """
        if len(data) < 6:
            raise ValueError("数据包长度不足")
        
        # 查找字头 0xFF 0xFF
        if data[0] != 0xFF or data[1] != 0xFF:
            raise ValueError("无效数据包头")
        
        servo_id = data[2]
        data_len = data[3]
        status = data[4]
        params = data[5:-1]
        checksum = data[-1]
        
        # 验证校验和
        calc_sum = (servo_id + data_len + status + sum(params)) & 0xFF
        if calc_sum != checksum:
            raise ValueError(f"校验和不匹配: 期望{checksum}, 实际{calc_sum}")
        
        return servo_id, data_len, status, params, checksum
    
    def send_and_receive(self, packet: bytes, timeout: float = 1.0) -> Optional[bytes]:
        """发送数据包并接收应答"""
        with self._lock:
            if not self.is_open():
                raise Exception("串口未打开")
            
            # 清空缓冲区
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            
            # 发送数据
            self.ser.write(packet)
            
            # 等待应答
            start_time = time.time()
            response = b''
            
            while time.time() - start_time < timeout:
                if self.ser.in_waiting > 0:
                    response += self.ser.read(self.ser.in_waiting)
                    # 检查是否有完整包
                    if len(response) >= 6:
                        # 查找字头
                        try:
                            idx = response.index(b'\xFF\xFF')
                            # 至少需要6字节
                            if len(response) >= idx + 6:
                                # 检查数据长度
                                data_len = response[idx + 3]
                                total_len = idx + 5 + data_len + 1  # 字头2 + ID1 + 长度1 + 状态1 + 参数N + 校验1
                                if len(response) >= total_len:
                                    return response[idx:total_len]
                        except ValueError:
                            pass
                time.sleep(0.001)
            
            return None
    
    # ==================== 指令封装 ====================
    
    def ping(self, servo_id: int) -> Tuple[int, int, int]:
        """
        查询舵机
        返回: (舵机状态, 参数, 校验和)
        """
        if servo_id == 254:
            raise ValueError("PING指令不能使用广播ID")
        
        packet = self.build_packet(servo_id, self.CMD_PING)
        response = self.send_and_receive(packet)
        
        if response is None:
            raise TimeoutError("PING超时")
        
        servo_id_resp, data_len, status, params, checksum = self.parse_response(response)
        return status, params, checksum
    
    def read_data(self, servo_id: int, address: int, length: int) -> bytes:
        """
        读数据
        address: 起始地址
        length: 读取字节数
        """
        if servo_id == 254:
            raise ValueError("READ指令不能使用广播ID")
        
        params = bytes([address, length])
        packet = self.build_packet(servo_id, self.CMD_READ, params)
        response = self.send_and_receive(packet)
        
        if response is None:
            raise TimeoutError(f"读取地址0x{address:02X}超时")
        
        servo_id_resp, data_len, status, params_resp, checksum = self.parse_response(response)
        if status != 0:
            raise Exception(f"舵机状态异常: 0x{status:02X}")
        
        return params_resp
    
    def write_data(self, servo_id: int, address: int, data: bytes):
        """
        写数据
        address: 起始地址
        data: 要写入的数据
        """
        params = bytes([address]) + data
        packet = self.build_packet(servo_id, self.CMD_WRITE, params)
        response = self.send_and_receive(packet)
        
        if response is None:
            raise TimeoutError(f"写入地址0x{address:02X}超时")
        
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"写入失败，舵机状态: 0x{status:02X}")
    
    def reg_write(self, servo_id: int, target_pos: int, move_time: int = 0):
        """
        异步写 - 设置目标位置和运行时间
        target_pos: 目标位置 (0-4095)
        move_time: 运行时间 (ms)，0为最快速度
        """
        if servo_id == 254:
            raise ValueError("REG_WRITE指令不能使用广播ID")
        
        if not 0 <= target_pos <= 4095:
            raise ValueError("目标位置必须在0-4095之间")
        
        params = bytes([self.ADDR_TARGET_POS]) + self.int16_to_bytes(target_pos) + self.int16_to_bytes(move_time)
        packet = self.build_packet(servo_id, self.CMD_REG_WRITE, params)
        response = self.send_and_receive(packet)
        
        if response is None:
            raise TimeoutError(f"异步写超时")
        
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"异步写失败，舵机状态: 0x{status:02X}")
    
    def action(self):
        """执行异步写"""
        packet = self.build_packet(254, self.CMD_ACTION)
        self.send_and_receive(packet)  # 广播指令，无应答
    
    def sync_write(self, targets: List[Tuple[int, int, int]]):
        """
        同步写 - 同时控制多个舵机
        targets: [(舵机ID, 目标位置, 运行时间), ...]
        """
        if not targets:
            raise ValueError("至少需要一组目标参数")
        
        # 构建参数: 地址 + 每舵机数据长度
        params = bytes([self.ADDR_TARGET_POS, 0x04])  # 目标位置2字节+运行时间2字节=4字节
        
        for servo_id, pos, move_time in targets:
            if not 0 <= pos <= 4095:
                raise ValueError(f"舵机{servo_id}目标位置必须在0-4095之间")
            params += bytes([servo_id])
            params += self.int16_to_bytes(pos)
            params += self.int16_to_bytes(move_time)
        
        packet = self.build_packet(254, self.CMD_SYNC_WRITE, params)
        self.send_and_receive(packet)  # 广播指令，无应答
    
    def reset(self, servo_id: int):
        """恢复出厂设置"""
        packet = self.build_packet(servo_id, self.CMD_RESET)
        response = self.send_and_receive(packet)
        
        if response is None:
            raise TimeoutError("恢复出厂设置超时")
        
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"恢复出厂设置失败，舵机状态: 0x{status:02X}")
    
    # ==================== 便捷方法 ====================
    
    def get_present_position(self, servo_id: int) -> int:
        """获取当前位置"""
        data = self.read_data(servo_id, self.ADDR_PRESENT_POS, 2)
        return self.int16_from_bytes(data)
    
    def set_target_position(self, servo_id: int, position: int, move_time: int = 0):
        """设置目标位置"""
        if not 0 <= position <= 4095:
            raise ValueError("目标位置必须在0-4095之间")
        self.write_data(servo_id, self.ADDR_TARGET_POS, self.int16_to_bytes(position))
        if move_time > 0:
            self.write_data(servo_id, self.ADDR_MOVE_TIME, self.int16_to_bytes(move_time))
    
    def get_id(self, servo_id: int) -> int:
        """获取舵机ID"""
        data = self.read_data(servo_id, self.ADDR_ID, 1)
        return data[0]
    
    def set_id(self, servo_id: int, new_id: int):
        """设置舵机ID"""
        if not 1 <= new_id <= 250:
            raise ValueError("新ID必须在1-250之间")
        self.write_data(servo_id, self.ADDR_ID, bytes([new_id]))
    
    def get_voltage(self, servo_id: int) -> int:
        """获取当前电压 (V)"""
        data = self.read_data(servo_id, self.ADDR_PRESENT_VOLTAGE, 1)
        return data[0]
    
    def get_temperature(self, servo_id: int) -> int:
        """获取当前温度 (°C)"""
        data = self.read_data(servo_id, self.ADDR_PRESENT_TEMP, 1)
        return data[0]
    
    def get_current(self, servo_id: int) -> int:
        """获取当前电流 (mA)"""
        data = self.read_data(servo_id, self.ADDR_CURRENT, 2)
        return self.int16_from_bytes(data)
    
    def set_torque(self, servo_id: int, enable: bool):
        """设置扭矩开关"""
        self.write_data(servo_id, self.ADDR_TORQUE_SWITCH, bytes([0x01 if enable else 0x00]))


class ServoApp:
    """舵机调试工具GUI"""
    
    def __init__(self, root):
        self.root = root
        self.root.title("德晟智能舵机调试工具 v4.01")
        self.root.geometry("1000x700")
        
        self.servo = None
        self.protocol = None
        self.running = False
        
        self._create_widgets()
        self._update_com_ports()
    
    def _create_widgets(self):
        """创建界面组件"""
        # 主框架
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # ===== 串口设置区域 =====
        port_frame = ttk.LabelFrame(main_frame, text="串口设置", padding="5")
        port_frame.pack(fill=tk.X, pady=5)
        
        # 第一行：端口、波特率、连接按钮
        row1 = ttk.Frame(port_frame)
        row1.pack(fill=tk.X, pady=2)
        
        ttk.Label(row1, text="端口:").pack(side=tk.LEFT, padx=5)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(row1, textvariable=self.port_var, width=12)
        self.port_combo.pack(side=tk.LEFT, padx=5)
        
        ttk.Label(row1, text="波特率:").pack(side=tk.LEFT, padx=5)
        self.baud_var = tk.StringVar(value="115200")
        self.baud_combo = ttk.Combobox(row1, textvariable=self.baud_var, 
                                       values=["9600", "38400", "57600", "76800", 
                                               "115200", "128000", "250000", "500000", "1000000"],
                                       width=10)
        self.baud_combo.pack(side=tk.LEFT, padx=5)
        
        self.connect_btn = ttk.Button(row1, text="连接", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=10)
        
        # 刷新端口按钮
        ttk.Button(row1, text="刷新端口", command=self._update_com_ports).pack(side=tk.LEFT, padx=5)
        
        # 第二行：舵机ID、目标位置
        row2 = ttk.Frame(port_frame)
        row2.pack(fill=tk.X, pady=2)
        
        ttk.Label(row2, text="舵机ID:").pack(side=tk.LEFT, padx=5)
        self.servo_id_var = tk.StringVar(value="1")
        ttk.Entry(row2, textvariable=self.servo_id_var, width=8).pack(side=tk.LEFT, padx=5)
        
        ttk.Label(row2, text="目标位置:").pack(side=tk.LEFT, padx=5)
        self.target_pos_var = tk.StringVar(value="2048")
        ttk.Entry(row2, textvariable=self.target_pos_var, width=8).pack(side=tk.LEFT, padx=5)
        
        ttk.Label(row2, text="运行时间(ms):").pack(side=tk.LEFT, padx=5)
        self.move_time_var = tk.StringVar(value="1000")
        ttk.Entry(row2, textvariable=self.move_time_var, width=8).pack(side=tk.LEFT, padx=5)
        
        ttk.Button(row2, text="转动", command=self._cmd_move).pack(side=tk.LEFT, padx=5)
        ttk.Button(row2, text="停止", command=self._cmd_stop).pack(side=tk.LEFT, padx=5)
        
        # 第三行：操作按钮
        row3 = ttk.Frame(port_frame)
        row3.pack(fill=tk.X, pady=2)
        
        ttk.Button(row3, text="PING", command=self._cmd_ping).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取位置", command=self._cmd_read_pos).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取电压", command=self._cmd_read_voltage).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取温度", command=self._cmd_read_temp).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取电流", command=self._cmd_read_current).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取ID", command=self._cmd_read_id).pack(side=tk.LEFT, padx=5)
        
        # 第四行：更多操作
        row4 = ttk.Frame(port_frame)
        row4.pack(fill=tk.X, pady=2)
        
        ttk.Label(row4, text="新ID:").pack(side=tk.LEFT, padx=5)
        self.new_id_var = tk.StringVar(value="2")
        ttk.Entry(row4, textvariable=self.new_id_var, width=6).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="设置ID", command=self._cmd_set_id).pack(side=tk.LEFT, padx=5)
        
        ttk.Button(row4, text="扭矩开", command=lambda: self._cmd_torque(True)).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="扭矩关", command=lambda: self._cmd_torque(False)).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="恢复出厂", command=self._cmd_reset).pack(side=tk.LEFT, padx=5)
        
        # 第五行：同步写
        row5 = ttk.Frame(port_frame)
        row5.pack(fill=tk.X, pady=2)
        
        ttk.Label(row5, text="同步写(ID:位置:时间,用空格分隔):").pack(side=tk.LEFT, padx=5)
        self.sync_var = tk.StringVar(value="1:2048:1000 2:1024:1500")
        ttk.Entry(row5, textvariable=self.sync_var, width=40).pack(side=tk.LEFT, padx=5)
        ttk.Button(row5, text="同步转动", command=self._cmd_sync).pack(side=tk.LEFT, padx=5)
        
        # ===== 状态显示区域 =====
        status_frame = ttk.LabelFrame(main_frame, text="舵机状态", padding="5")
        status_frame.pack(fill=tk.X, pady=5)
        
        self.status_text = tk.StringVar(value="就绪")
        ttk.Label(status_frame, textvariable=self.status_text, font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=10)
        
        # ===== 日志区域 =====
        log_frame = ttk.LabelFrame(main_frame, text="日志", padding="5")
        log_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        self.log_text = scrolledtext.ScrolledText(log_frame, height=15, font=("Courier New", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        
        # 日志按钮
        log_btn_frame = ttk.Frame(log_frame)
        log_btn_frame.pack(fill=tk.X, pady=2)
        ttk.Button(log_btn_frame, text="清空日志", command=lambda: self.log_text.delete(1.0, tk.END)).pack(side=tk.RIGHT, padx=5)
        
        # 绑定回车事件
        self.root.bind('<Return>', lambda e: self._cmd_move())
        
        # 状态标签
        self.status_label = ttk.Label(status_frame, text="● 未连接", foreground="red")
        self.status_label.pack(side=tk.RIGHT, padx=10)
    
    def _update_com_ports(self):
        """更新串口列表"""
        ports = serial.tools.list_ports.comports()
        port_list = [p.device for p in ports]
        self.port_combo['values'] = port_list
        if port_list and not self.port_var.get():
            self.port_var.set(port_list[0])
    
    def _toggle_connect(self):
        """切换连接状态"""
        if self.servo is None:
            try:
                port = self.port_var.get()
                baud = int(self.baud_var.get())
                self.protocol = DSEServoProtocol(port, baud)
                self.protocol.open()
                self.servo = self.protocol
                self.connect_btn.config(text="断开")
                self.status_label.config(text="● 已连接", foreground="green")
                self._log(f"已连接到 {port} @ {baud}bps")
            except Exception as e:
                self._log(f"连接失败: {e}")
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
            self._log("已断开连接")
    
    def _log(self, message: str):
        """添加日志"""
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, f"[{timestamp}] {message}\n")
        self.log_text.see(tk.END)
    
    def _get_servo_id(self) -> int:
        """获取舵机ID"""
        try:
            return int(self.servo_id_var.get())
        except ValueError:
            raise ValueError("舵机ID必须是数字")
    
    def _get_target_pos(self) -> int:
        """获取目标位置"""
        try:
            val = int(self.target_pos_var.get())
            if not 0 <= val <= 4095:
                raise ValueError
            return val
        except ValueError:
            raise ValueError("目标位置必须是0-4095之间的数字")
    
    def _check_connected(self) -> bool:
        """检查是否已连接"""
        if self.servo is None:
            self._log("请先连接舵机")
            return False
        return True
    
    def _cmd_ping(self):
        """PING指令"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            status, params, checksum = self.protocol.ping(servo_id)
            self._log(f"PING舵机{servo_id}成功，状态: 0x{status:02X}, 校验: 0x{checksum:02X}")
            self._update_status(status)
        except Exception as e:
            self._log(f"PING失败: {e}")
    
    def _cmd_move(self):
        """转动舵机"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            pos = self._get_target_pos()
            move_time = int(self.move_time_var.get() or "0")
            self.protocol.set_target_position(servo_id, pos, move_time)
            self._log(f"舵机{servo_id}转动到位置{pos}, 时间{move_time}ms")
        except Exception as e:
            self._log(f"转动失败: {e}")
    
    def _cmd_stop(self):
        """停止舵机（设置目标位置为当前位置）"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            pos = self.protocol.get_present_position(servo_id)
            self.protocol.set_target_position(servo_id, pos, 0)
            self._log(f"舵机{servo_id}已停止")
        except Exception as e:
            self._log(f"停止失败: {e}")
    
    def _cmd_read_pos(self):
        """读取位置"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            pos = self.protocol.get_present_position(servo_id)
            self._log(f"舵机{servo_id}当前位置: {pos}")
        except Exception as e:
            self._log(f"读取位置失败: {e}")
    
    def _cmd_read_voltage(self):
        """读取电压"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            v = self.protocol.get_voltage(servo_id)
            self._log(f"舵机{servo_id}当前电压: {v}V")
        except Exception as e:
            self._log(f"读取电压失败: {e}")
    
    def _cmd_read_temp(self):
        """读取温度"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            t = self.protocol.get_temperature(servo_id)
            self._log(f"舵机{servo_id}当前温度: {t}°C")
        except Exception as e:
            self._log(f"读取温度失败: {e}")
    
    def _cmd_read_current(self):
        """读取电流"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            c = self.protocol.get_current(servo_id)
            self._log(f"舵机{servo_id}当前电流: {c}mA")
        except Exception as e:
            self._log(f"读取电流失败: {e}")
    
    def _cmd_read_id(self):
        """读取ID"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            actual_id = self.protocol.get_id(servo_id)
            self._log(f"舵机{servo_id}实际ID: {actual_id}")
            # 更新输入框
            self.servo_id_var.set(str(actual_id))
        except Exception as e:
            self._log(f"读取ID失败: {e}")
    
    def _cmd_set_id(self):
        """设置ID"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            new_id = int(self.new_id_var.get())
            if not 1 <= new_id <= 250:
                raise ValueError("新ID必须在1-250之间")
            self.protocol.set_id(servo_id, new_id)
            self._log(f"舵机{servo_id}ID已设置为{new_id}")
            self.servo_id_var.set(str(new_id))
        except Exception as e:
            self._log(f"设置ID失败: {e}")
    
    def _cmd_torque(self, enable: bool):
        """扭矩控制"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            self.protocol.set_torque(servo_id, enable)
            self._log(f"舵机{servo_id}扭矩{'开启' if enable else '关闭'}")
        except Exception as e:
            self._log(f"扭矩控制失败: {e}")
    
    def _cmd_reset(self):
        """恢复出厂设置"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            self.protocol.reset(servo_id)
            self._log(f"舵机{servo_id}已恢复出厂设置")
        except Exception as e:
            self._log(f"恢复出厂设置失败: {e}")
    
    def _cmd_sync(self):
        """同步写"""
        if not self._check_connected():
            return
        try:
            targets_text = self.sync_var.get().strip()
            if not targets_text:
                raise ValueError("请输入目标参数")
            
            targets = []
            for item in targets_text.split():
                parts = item.split(':')
                if len(parts) != 3:
                    raise ValueError(f"格式错误: {item}，应为 ID:位置:时间")
                servo_id = int(parts[0])
                pos = int(parts[1])
                move_time = int(parts[2])
                if not 0 <= pos <= 4095:
                    raise ValueError(f"舵机{servo_id}位置必须在0-4095之间")
                targets.append((servo_id, pos, move_time))
            
            self.protocol.sync_write(targets)
            self._log(f"同步转动: {len(targets)}个舵机")
        except Exception as e:
            self._log(f"同步转动失败: {e}")
    
    def _update_status(self, status: int):
        """解析并显示舵机状态"""
        status_map = {
            0x01: "堵转保护中",
            0x02: "过流保护中", 
            0x04: "过温保护中",
            0x08: "过压保护中",
            0x10: "欠压保护中",
        }
        if status == 0:
            self.status_text.set("正常运行")
        else:
            msgs = []
            for bit, msg in status_map.items():
                if status & bit:
                    msgs.append(msg)
            self.status_text.set(" | ".join(msgs) if msgs else f"未知状态: 0x{status:02X}")


def main():
    root = tk.Tk()
    app = ServoApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
