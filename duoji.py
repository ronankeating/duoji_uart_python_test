# ============================================================================
# 德晟串口智能舵机调试工具
# 协议版本: v4.01 (FZ协议)
# 支持接口: TTL / RS-485
# 功能: 串口舵机控制、参数读写、状态监控、十六进制数据监视
# ============================================================================

import serial  # 串口通信库
import serial.tools.list_ports  # 自动检测串口设备
import struct  # 数据打包/解包（用于多字节数据的字节序转换）
import time  # 延时和超时控制
from typing import Optional, List, Tuple  # 类型提示，提高代码可读性
import threading  # 多线程支持（保证串口操作线程安全）
import tkinter as tk  # GUI界面库
from tkinter import ttk, scrolledtext, messagebox  # GUI组件

# ============================================================================
# 第一部分：协议封装类
# ============================================================================

class DSEServoProtocol:
    """
    德晟串口智能舵机协议封装类
    
    协议特点:
    - 半双工主从问答式通信
    - 一帧数据: 1位起始位 + 8位数据位 + 1位停止位，无奇偶校验
    - 大端模式处理多字节数据（高字节在前）
    - 校验和: 求和后取反 (~sum) & 0xFF
    
    数据包格式:
    +--------+--------+--------+--------+--------+----------+--------+
    | 字头(2)| ID(1)  | 长度(1)| 指令(1)| 状态(1)| 参数(N)  | 校验(1)|
    +--------+--------+--------+--------+--------+----------+--------+
    字头: 0xFF 0xFF 表示数据包开始
    ID:   1-250 舵机ID, 254 广播ID
    长度: ID + 指令 + 参数的字节总数
    指令: 0x01 PING, 0x02 READ, 0x03 WRITE, 0x04 REG_WRITE, 
          0x05 ACTION, 0x06 RESET, 0x83 SYNC_WRITE
    状态: 舵机应答时返回的状态码
    参数: 指令附带的数据
    校验: 所有数据求和后取反
    """
    
    # ==================== 指令类型常量 ====================
    # 这些常量对应协议文档 2.3 章节的指令类型表
    
    CMD_PING = 0x01        # 查询指令 - 快速查询舵机是否在线
    CMD_READ = 0x02        # 读指令 - 读取指定地址的数据
    CMD_WRITE = 0x03       # 写指令 - 向指定地址写入数据
    CMD_REG_WRITE = 0x04   # 异步写指令 - 预写数据，收到ACTION后才执行
    CMD_ACTION = 0x05      # 执行异步写指令 - 触发REG_WRITE执行
    CMD_RESET = 0x06       # 恢复出厂设置 - 恢复所有寄存器到默认值
    CMD_SYNC_WRITE = 0x83  # 同步写指令 - 同时控制多个舵机
    
    # ==================== 寄存器地址常量 ====================
    # 对应协议文档 第三章 "命令地址控制表"
    
    # ---- 系统参数 (只读/读写) ----
    ADDR_SW_VERSION = 0x03      # 软件版本 (只读) - 格式 vA.B
    ADDR_ID = 0x05              # 舵机ID (读写) - 有效范围 1-250
    ADDR_STALL_PROTECT = 0x06   # 堵转保护时间 (读写) - 单位:秒
    ADDR_MIN_ANGLE = 0x09       # 最小角度限制 (读写) - 0-4095
    ADDR_MAX_ANGLE = 0x0A       # 最大角度限制 (读写) - 0-4095
    ADDR_TEMP_THRESHOLD = 0x0C  # 温度保护阈值 (读写) - 30-150°C
    ADDR_VOLTAGE_MAX = 0x0E     # 电压上限 (读写) - 单位:V
    ADDR_VOLTAGE_MIN = 0x0F     # 电压下限 (读写) - 单位:V
    ADDR_MAX_TORQUE = 0x10      # 最大扭矩 (读写) - 0-1000
    ADDR_OFFSET = 0x15          # 中位调整 (读写) - 位置偏移量
    
    # ---- 预设位置 (读写) ----
    ADDR_POSITION_1 = 0x17      # 预设位置一 - 可保存当前位置
    ADDR_POSITION_2 = 0x19      # 预设位置二
    ADDR_POSITION_3 = 0x1B      # 预设位置三
    
    # ---- 电机控制参数 (读写) ----
    ADDR_MOTOR_MODE = 0x1C      # 电机模式 - 0x00:电机模式, 0x01:舵机模式
    ADDR_MOTOR_DIR = 0x1D       # 电机方向 - 0x00:反方向, 0x01:正方向
    ADDR_BAUDRATE = 0x1E        # 波特率设置 - 修改后需重启生效
    ADDR_TORQUE_SWITCH = 0x28   # 扭矩开关 - 0:关闭, 非0:开启
    
    # ---- 运动控制参数 (读写) ----
    ADDR_TARGET_POS = 0x2A      # 目标位置 (读写) - 0-4095
    ADDR_MOVE_TIME = 0x2C       # 运行时间 (读写) - 单位:ms, 0为最快
    
    # ---- 实时状态 (只读) ----
    ADDR_CURRENT = 0x2E         # 当前电流 (只读) - 单位:mA
    ADDR_PRESENT_POS = 0x38     # 当前位置 (只读) - 0-4095
    ADDR_PRESENT_SPEED = 0x3A   # 当前速度 (只读) - 度/秒
    ADDR_PRESENT_VOLTAGE = 0x3E # 当前电压 (只读) - 单位:V
    ADDR_PRESENT_TEMP = 0x3F    # 当前温度 (只读) - 单位:°C
    
    # ---- 特殊功能 ----
    ADDR_RUN_SAVED_POS = 0x3C   # 运行到预设位置 (只写) - 参数1/2/3
    ADDR_REG_FLAG = 0x40        # 异步写标志 (只读) - REG_WRITE时置1, ACTION时置0
    ADDR_SPEED_ADJUST = 0x41    # 速度调整 (读写) - 电机模式下PWM占空比 0-100
    
    # ==================== 初始化方法 ====================
    
    def __init__(self, port: str, baudrate: int = 115200, log_callback=None):
        """
        初始化舵机协议对象
        
        参数:
            port: 串口端口名称 (如 'COM3' 或 '/dev/ttyUSB0')
            baudrate: 波特率，默认115200 (与舵机默认波特率一致)
            log_callback: 日志回调函数，用于显示十六进制数据
        """
        self.port = port
        self.baudrate = baudrate
        self.ser = None  # 串口对象，连接后创建
        self._lock = threading.Lock()  # 线程锁，保证串口操作原子性
        self.log_callback = log_callback  # 日志回调函数
    
    def _log_hex(self, direction: str, data: bytes, description: str = ""):
        """
        以十六进制格式输出数据到日志
        
        参数:
            direction: 方向标识 ("发送" 或 "接收")
            data: 要显示的数据
            description: 附加描述信息
        """
        if self.log_callback:
            # 将数据转换为十六进制字符串，每字节用空格分隔
            hex_str = ' '.join([f'{b:02X}' for b in data])
            self.log_callback(f"[{direction}] {description} [{len(data)}字节] {hex_str}")
    
    # ==================== 串口操作基础方法 ====================
    
    def open(self):
        """
        打开串口连接
        
        配置参数:
            - 8位数据位
            - 无奇偶校验
            - 1位停止位
            - 超时时间 1秒
        
        异常:
            Exception: 打开失败时抛出
        """
        try:
            self.ser = serial.Serial(
                port=self.port,           # 端口名称
                baudrate=self.baudrate,    # 波特率
                bytesize=serial.EIGHTBITS, # 8位数据位
                parity=serial.PARITY_NONE, # 无校验
                stopbits=serial.STOPBITS_ONE, # 1位停止位
                timeout=1.0                # 超时1秒
            )
            return True
        except Exception as e:
            raise Exception(f"打开串口失败: {e}")
    
    def close(self):
        """关闭串口连接"""
        if self.ser and self.ser.is_open:
            self.ser.close()
    
    def is_open(self) -> bool:
        """检查串口是否已打开"""
        return self.ser is not None and self.ser.is_open
    
    # ==================== 数据处理工具方法 ====================
    
    @staticmethod
    def bytes_to_hex(data: bytes) -> str:
        """
        将字节数据转换为十六进制字符串（用于显示）
        
        参数:
            data: 字节数据
        
        返回:
            十六进制字符串，如 "FF FF 01 02 01 FB"
        """
        return ' '.join([f'{b:02X}' for b in data])
    
    @staticmethod
    def int16_to_bytes(value: int) -> bytes:
        """
        将16位整数转换为大端字节序 (高字节在前)
        
        协议要求使用大端模式处理多字节数据
        
        示例: 0x07FF -> b'\x07\xFF'
        
        参数:
            value: 要转换的16位整数 (0-65535)
        
        返回:
            2字节的bytes对象
        """
        return struct.pack('>H', value & 0xFFFF)
    
    @staticmethod
    def int16_from_bytes(data: bytes) -> int:
        """
        从大端字节序解析16位整数
        
        示例: b'\x07\xFF' -> 0x07FF
        
        参数:
            data: 2字节的bytes数据
        
        返回:
            解析后的16位整数
        """
        return struct.unpack('>H', data)[0]
    
    # ==================== 数据包构建与解析 ====================
    
    @staticmethod
    def build_packet(servo_id: int, cmd: int, params: bytes = b''):
        """
        构建符合协议的数据包 (控制器下发指令)
        
        数据包格式:
            [0xFF][0xFF][ID][长度][指令][参数...][校验]
            
        校验和计算: Checksum = (~ (ID + 长度 + 指令 + 参数1 + ... + 参数N)) & 0xFF
        注意: 是求和后取反，不是直接取和
        
        参数:
            servo_id: 目标舵机ID (1-250) 或广播ID (254)
            cmd: 指令类型 (如 CMD_PING, CMD_READ 等)
            params: 参数字节数据 (可选)
        
        返回:
            完整的协议数据包 (bytes)
        
        异常:
            ValueError: 舵机ID无效时抛出
        """
        # 验证舵机ID是否有效
        if servo_id not in range(1, 251) and servo_id != 254:
            raise ValueError("舵机ID必须在1-250之间，或使用254广播ID")
        
        # 计算数据长度: ID(1字节) + 指令类型(1字节) + 参数长度
        data_len = 2 + len(params)
        
        # 构建数据包
        packet = b'\xFF\xFF'  # 字头: 0xFF 0xFF
        packet += bytes([servo_id, data_len, cmd])  # ID, 长度, 指令
        packet += params  # 参数数据
        
        # 计算校验和: 所有数据求和后取反
        # 注意: 这里不包括字头 (0xFF 0xFF)
        calc_sum = (servo_id + data_len + cmd + sum(params)) & 0xFF
        checksum = (~calc_sum) & 0xFF
        packet += bytes([checksum])
        
        return packet
    
    @staticmethod
    def parse_response(data: bytes):
        """
        解析舵机应答包
        
        应答包格式:
            [0xFF][0xFF][ID][长度][状态][参数...][校验]
            
        状态码 (bit位):
            bit0: 欠压保护中
            bit1: 过压保护中
            bit2: 过温保护中
            bit3: 过流保护中
            bit4: 堵转保护中
        
        参数:
            data: 接收到的原始数据
        
        返回:
            (舵机ID, 数据长度, 舵机状态, 参数字节, 校验和)
        
        异常:
            ValueError: 数据包格式错误或校验失败
        """
        # 检查数据包最小长度 (字头2 + ID1 + 长度1 + 状态1 + 校验1 = 6)
        if len(data) < 6:
            raise ValueError("数据包长度不足")
        
        # 检查字头
        if data[0] != 0xFF or data[1] != 0xFF:
            raise ValueError("无效数据包头")
        
        # 解析各字段
        servo_id = data[2]      # 舵机ID
        data_len = data[3]      # 数据长度
        status = data[4]        # 舵机状态
        params = data[5:-1]     # 参数数据 (排除最后一个校验字节)
        checksum = data[-1]     # 校验和
        
        # 验证校验和: 求和后取反
        calc_sum = (servo_id + data_len + status + sum(params)) & 0xFF
        calc_checksum = (~calc_sum) & 0xFF
        if calc_checksum != checksum:
            raise ValueError(f"校验和不匹配: 期望0x{checksum:02X}, 实际0x{calc_checksum:02X}")
        
        return servo_id, data_len, status, params, checksum
    
    # ==================== 发送与接收核心方法 ====================
    
    def send_and_receive(self, packet: bytes, timeout: float = 1.0, 
                         cmd_name: str = "", show_hex: bool = True):
        """
        发送数据包并接收舵机应答
        
        工作流程:
            1. 清空串口收发缓冲区
            2. 发送数据包
            3. 循环等待接收，直到收到完整数据包或超时
            4. 返回完整的数据包
        
        参数:
            packet: 要发送的数据包
            timeout: 接收超时时间 (秒)
            cmd_name: 指令名称 (用于日志显示)
            show_hex: 是否显示十六进制数据
        
        返回:
            接收到的完整数据包 (bytes) 或 None (超时)
        
        异常:
            Exception: 串口未打开时抛出
        """
        with self._lock:  # 线程安全
            if not self.is_open():
                raise Exception("串口未打开")
            
            # 清空缓冲区，确保没有旧数据干扰
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            
            # ---- 发送数据 ----
            self.ser.write(packet)
            
            # 显示发送的十六进制数据
            if show_hex and self.log_callback:
                hex_str = ' '.join([f'{b:02X}' for b in packet])
                self.log_callback(f"[发送] {cmd_name} [{len(packet)}字节] {hex_str}")
            
            # ---- 等待接收应答 ----
            start_time = time.time()
            response = b''
            
            while time.time() - start_time < timeout:
                if self.ser.in_waiting > 0:
                    # 读取所有可用数据
                    response += self.ser.read(self.ser.in_waiting)
                    
                    # 尝试解析完整的数据包
                    if len(response) >= 6:
                        try:
                            # 查找字头 0xFF 0xFF
                            idx = response.index(b'\xFF\xFF')
                            # 检查是否有足够的数据
                            if len(response) >= idx + 6:
                                # 从长度字段获取参数长度
                                data_len = response[idx + 3]
                                # 计算完整包长度: 字头2 + ID1 + 长度1 + 状态1 + 参数N + 校验1
                                total_len = idx + 5 + data_len + 1
                                if len(response) >= total_len:
                                    response_packet = response[idx:total_len]
                                    
                                    # 显示接收的十六进制数据
                                    if show_hex and self.log_callback:
                                        hex_str = ' '.join([f'{b:02X}' for b in response_packet])
                                        self.log_callback(f"[接收] 应答 [{len(response_packet)}字节] {hex_str}")
                                    
                                    return response_packet
                        except ValueError:
                            # 未找到字头，继续等待
                            pass
                time.sleep(0.001)  # 避免CPU占用过高
            
            # 超时
            if show_hex and self.log_callback:
                self.log_callback(f"[超时] {cmd_name} 无应答")
            
            return None  # 超时
    
    # ==================== 协议指令封装 ====================
    # 以下方法对应协议文档 2.3 章节的各类指令
    
    def ping(self, servo_id: int):
        """
        PING指令 - 查询舵机是否在线
        
        对应协议文档 2.3.1 章节
        
        注意: 该指令不能使用广播ID (254)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            (舵机ID, 数据长度, 舵机状态, 参数, 校验和)
        
        异常:
            ValueError: 使用了广播ID
            TimeoutError: 舵机无响应
        """
        if servo_id == 254:
            raise ValueError("PING指令不能使用广播ID")
        
        # 构建PING指令包 (无参数)
        packet = self.build_packet(servo_id, self.CMD_PING)
        response = self.send_and_receive(packet, cmd_name=f"PING ID={servo_id}")
        
        if response is None:
            raise TimeoutError("PING超时")
        
        # 解析应答
        return self.parse_response(response)
    
    def read_data(self, servo_id: int, address: int, length: int) -> bytes:
        """
        读指令 - 读取指定地址的数据
        
        对应协议文档 2.3.2 章节
        
        注意: 该指令不能使用广播ID (254)
        
        参数:
            servo_id: 目标舵机ID (1-250)
            address: 起始地址 (如 ADDR_PRESENT_POS)
            length: 要读取的字节数 (1或2)
        
        返回:
            读取到的数据 (bytes)
        
        异常:
            ValueError: 使用了广播ID
            TimeoutError: 舵机无响应
            Exception: 舵机状态异常
        """
        if servo_id == 254:
            raise ValueError("READ指令不能使用广播ID")
        
        # 构建读指令参数: [地址] + [长度]
        params = bytes([address, length])
        packet = self.build_packet(servo_id, self.CMD_READ, params)
        cmd_name = f"读取 0x{address:02X} ({length}字节)"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        
        if response is None:
            raise TimeoutError(f"读取地址0x{address:02X}超时")
        
        # 解析应答
        _, _, status, params_resp, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"舵机状态异常: 0x{status:02X}")
        
        return params_resp
    
    def write_data(self, servo_id: int, address: int, data: bytes):
        """
        写指令 - 向指定地址写入数据
        
        对应协议文档 2.3.3 章节
        
        参数:
            servo_id: 目标舵机ID (1-250) 或广播ID (254)
            address: 起始地址 (如 ADDR_TARGET_POS)
            data: 要写入的数据 (bytes)
        
        异常:
            TimeoutError: 舵机无响应
            Exception: 写入失败或状态异常
        """
        # 构建写指令参数: [地址] + [数据]
        params = bytes([address]) + data
        packet = self.build_packet(servo_id, self.CMD_WRITE, params)
        data_hex = ' '.join([f'{b:02X}' for b in data])
        cmd_name = f"写入 0x{address:02X} = {data_hex}"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        
        # 广播ID无应答，直接返回
        if servo_id == 254:
            return
        
        if response is None:
            raise TimeoutError(f"写入地址0x{address:02X}超时")
        
        # 解析应答
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"写入失败，舵机状态: 0x{status:02X}")
    
    def reg_write(self, servo_id: int, target_pos: int, move_time: int = 0):
        """
        异步写指令 - 预写目标位置，等待ACTION指令后才执行
        
        对应协议文档 2.3.4 章节
        
        特点:
            - 数据先存入临时缓存，不立即执行
            - 收到ACTION指令后统一执行
            - 新数据会覆盖旧数据
            - 主要用于多个舵机同时启动
        
        注意: 
            - 该指令仅支持地址 0x2A (目标位置)
            - 不能使用广播ID
        
        参数:
            servo_id: 目标舵机ID (1-250)
            target_pos: 目标位置 (0-4095)
            move_time: 运行时间 (ms)，0为最快速度
        
        异常:
            ValueError: 使用了广播ID 或 目标位置超出范围
            TimeoutError: 舵机无响应
            Exception: 写入失败
        """
        if servo_id == 254:
            raise ValueError("REG_WRITE指令不能使用广播ID")
        
        if not 0 <= target_pos <= 4095:
            raise ValueError("目标位置必须在0-4095之间")
        
        # 构建参数: [地址0x2A] + [目标位置2字节] + [运行时间2字节]
        params = bytes([self.ADDR_TARGET_POS]) + self.int16_to_bytes(target_pos) + self.int16_to_bytes(move_time)
        packet = self.build_packet(servo_id, self.CMD_REG_WRITE, params)
        cmd_name = f"异步写 ID={servo_id} 位置={target_pos} 时间={move_time}ms"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        
        if response is None:
            raise TimeoutError("异步写超时")
        
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"异步写失败，舵机状态: 0x{status:02X}")
    
    def action(self):
        """
        执行异步写指令 - 触发所有REG_WRITE写入的数据执行
        
        对应协议文档 2.3.5 章节
        
        注意: 只能使用广播ID (254)
        
        使用流程:
            1. 发送 REG_WRITE 指令给多个舵机
            2. 发送 ACTION 指令 (广播)
            3. 所有舵机同时开始转动
        
        异常:
            TimeoutError: 无应答 (广播指令正常无应答)
        """
        packet = self.build_packet(254, self.CMD_ACTION)
        self.send_and_receive(packet, cmd_name="ACTION (广播)", show_hex=True)
    
    def sync_write(self, targets: List[Tuple[int, int, int]]):
        """
        同步写指令 - 一条指令同时控制多个舵机
        
        对应协议文档 2.3.6 章节
        
        参数格式:
            [地址0x2A] [每舵机数据长度0x04] 
            [ID1] [位置1 2字节] [时间1 2字节]
            [ID2] [位置2 2字节] [时间2 2字节]
            ...
        
        注意: 
            - 只能使用广播ID (254)
            - 仅支持地址 0x2A (目标位置)
        
        参数:
            targets: 列表，每个元素为 (舵机ID, 目标位置, 运行时间)
                    目标位置范围: 0-4095
                    运行时间单位: ms，0为最快
        
        异常:
            ValueError: 参数无效
            TimeoutError: 舵机无响应 (广播指令正常无应答)
        """
        if not targets:
            raise ValueError("至少需要一组目标参数")
        
        # 构建参数头: [地址0x2A] + [每舵机数据长度4字节]
        # 每个舵机数据: 位置2字节 + 时间2字节 = 4字节
        params = bytes([self.ADDR_TARGET_POS, 0x04])
        
        # 添加每个舵机的数据
        target_desc = []
        for servo_id, pos, move_time in targets:
            if not 0 <= pos <= 4095:
                raise ValueError(f"舵机{servo_id}目标位置必须在0-4095之间")
            params += bytes([servo_id])          # 舵机ID
            params += self.int16_to_bytes(pos)   # 目标位置 (2字节)
            params += self.int16_to_bytes(move_time)  # 运行时间 (2字节)
            target_desc.append(f"{servo_id}:{pos}:{move_time}")
        
        packet = self.build_packet(254, self.CMD_SYNC_WRITE, params)
        cmd_name = f"同步写 [{', '.join(target_desc)}]"
        self.send_and_receive(packet, cmd_name=cmd_name, show_hex=True)
    
    def reset(self, servo_id: int):
        """
        恢复出厂设置指令 - 恢复所有寄存器到默认值
        
        对应协议文档 2.3.7 章节
        
        参数:
            servo_id: 目标舵机ID (1-250) 或广播ID (254)
        
        异常:
            TimeoutError: 舵机无响应
            Exception: 恢复失败
        """
        packet = self.build_packet(servo_id, self.CMD_RESET)
        cmd_name = f"恢复出厂 ID={servo_id}"
        response = self.send_and_receive(packet, cmd_name=cmd_name)
        
        # 广播ID无应答
        if servo_id == 254:
            return
        
        if response is None:
            raise TimeoutError("恢复出厂设置超时")
        
        _, _, status, _, _ = self.parse_response(response)
        if status != 0:
            raise Exception(f"恢复出厂设置失败，舵机状态: 0x{status:02X}")
    
    # ==================== 常用功能便捷方法 ====================
    # 以下方法简化了常用操作，隐藏了地址和字节序的细节
    
    def get_present_position(self, servo_id: int) -> int:
        """
        获取舵机当前位置
        
        读取地址 0x38 (当前位置)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            当前位置 (0-4095)
        """
        data = self.read_data(servo_id, self.ADDR_PRESENT_POS, 2)
        return self.int16_from_bytes(data)
    
    def set_target_position(self, servo_id: int, position: int, move_time: int = 0):
        """
        设置舵机目标位置 (立即执行)
        
        写入地址 0x2A (目标位置) 和 0x2C (运行时间)
        
        参数:
            servo_id: 目标舵机ID (1-250) 或广播ID (254)
            position: 目标位置 (0-4095)
            move_time: 运行时间 (ms)，0为最快速度
        """
        if not 0 <= position <= 4095:
            raise ValueError("目标位置必须在0-4095之间")
        
        # 写入目标位置 (必须)
        self.write_data(servo_id, self.ADDR_TARGET_POS, self.int16_to_bytes(position))
        
        # 写入运行时间 (可选)
        if move_time > 0:
            self.write_data(servo_id, self.ADDR_MOVE_TIME, self.int16_to_bytes(move_time))
    
    def get_id(self, servo_id: int) -> int:
        """
        读取舵机ID
        
        读取地址 0x05 (舵机ID)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            舵机实际ID
        """
        data = self.read_data(servo_id, self.ADDR_ID, 1)
        return data[0]
    
    def set_id(self, servo_id: int, new_id: int):
        """
        设置舵机ID
        
        写入地址 0x05 (舵机ID)
        
        注意: 
            - 设置后舵机ID立即改变
            - 建议先读取确认再操作
        
        参数:
            servo_id: 目标舵机ID (1-250)
            new_id: 新ID (1-250)
        """
        if not 1 <= new_id <= 250:
            raise ValueError("新ID必须在1-250之间")
        self.write_data(servo_id, self.ADDR_ID, bytes([new_id]))
    
    def get_voltage(self, servo_id: int) -> int:
        """
        获取当前电压
        
        读取地址 0x3E (当前电压)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            电压值 (V)
        """
        data = self.read_data(servo_id, self.ADDR_PRESENT_VOLTAGE, 1)
        return data[0]
    
    def get_temperature(self, servo_id: int) -> int:
        """
        获取当前温度
        
        读取地址 0x3F (当前温度)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            温度值 (°C)
        """
        data = self.read_data(servo_id, self.ADDR_PRESENT_TEMP, 1)
        return data[0]
    
    def get_current(self, servo_id: int) -> int:
        """
        获取当前电流
        
        读取地址 0x2E (当前电流)
        
        参数:
            servo_id: 目标舵机ID (1-250)
        
        返回:
            电流值 (mA)
        """
        data = self.read_data(servo_id, self.ADDR_CURRENT, 2)
        return self.int16_from_bytes(data)
    
    def set_torque(self, servo_id: int, enable: bool):
        """
        控制扭矩开关
        
        写入地址 0x28 (扭矩开关)
        
        参数:
            servo_id: 目标舵机ID (1-250) 或广播ID (254)
            enable: True=开启扭矩, False=关闭扭矩
        """
        self.write_data(servo_id, self.ADDR_TORQUE_SWITCH, bytes([0x01 if enable else 0x00]))


# ============================================================================
# 第二部分：图形用户界面 (GUI)
# ============================================================================

class ServoApp:
    """
    舵机调试工具图形界面
    
    功能:
        - 串口连接管理
        - 舵机控制 (PING, 转动, 停止)
        - 状态读取 (位置, 电压, 温度, 电流)
        - 参数设置 (ID, 扭矩)
        - 同步控制 (同步写)
        - 实时日志显示 (含十六进制数据)
    """
    
    def __init__(self, root):
        """
        初始化GUI应用程序
        
        参数:
            root: tkinter根窗口对象
        """
        self.root = root
        self.root.title("德晟智能舵机调试工具 v4.01 (十六进制监视版)")
        self.root.geometry("1100x750")
        
        # 状态变量
        self.servo = None          # 协议对象 (连接后创建)
        self.protocol = None       # 协议对象引用
        
        # 十六进制显示开关
        self.show_hex_var = tk.BooleanVar(value=True)
        
        # 创建界面组件
        self._create_widgets()
        
        # 自动检测并填充串口列表
        self._update_com_ports()
    
    def _create_widgets(self):
        """
        创建GUI界面组件
        
        布局:
            - 串口设置区 (端口/波特率/连接)
            - 控制区 (ID/位置/时间/按钮)
            - 操作区 (PING/读取/设置)
            - 状态显示区
            - 日志显示区 (含十六进制数据)
        """
        # 主框架 - 使用填充布局
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # ==================== 串口设置区域 ====================
        port_frame = ttk.LabelFrame(main_frame, text="串口设置", padding="5")
        port_frame.pack(fill=tk.X, pady=5)
        
        # 第一行: 端口、波特率、连接按钮
        row1 = ttk.Frame(port_frame)
        row1.pack(fill=tk.X, pady=2)
        
        ttk.Label(row1, text="端口:").pack(side=tk.LEFT, padx=5)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(row1, textvariable=self.port_var, width=12)
        self.port_combo.pack(side=tk.LEFT, padx=5)
        
        ttk.Label(row1, text="波特率:").pack(side=tk.LEFT, padx=5)
        self.baud_var = tk.StringVar(value="115200")
        self.baud_combo = ttk.Combobox(
            row1, 
            textvariable=self.baud_var, 
            values=["9600", "38400", "57600", "76800", 
                    "115200", "128000", "250000", "500000", "1000000"],
            width=10
        )
        self.baud_combo.pack(side=tk.LEFT, padx=5)
        
        self.connect_btn = ttk.Button(row1, text="连接", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=10)
        ttk.Button(row1, text="刷新端口", command=self._update_com_ports).pack(side=tk.LEFT, padx=5)
        
        # 十六进制显示开关
        ttk.Checkbutton(row1, text="显示十六进制", 
                       variable=self.show_hex_var).pack(side=tk.LEFT, padx=20)
        
        # ==================== 控制区域 ====================
        # 第二行: 舵机ID、目标位置、运行时间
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
        
        # 第三行: 查询和读取按钮
        row3 = ttk.Frame(port_frame)
        row3.pack(fill=tk.X, pady=2)
        
        ttk.Button(row3, text="PING", command=self._cmd_ping).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取位置", command=self._cmd_read_pos).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取电压", command=self._cmd_read_voltage).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取温度", command=self._cmd_read_temp).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取电流", command=self._cmd_read_current).pack(side=tk.LEFT, padx=5)
        ttk.Button(row3, text="读取ID", command=self._cmd_read_id).pack(side=tk.LEFT, padx=5)
        
        # 第四行: 设置和特殊功能
        row4 = ttk.Frame(port_frame)
        row4.pack(fill=tk.X, pady=2)
        
        ttk.Label(row4, text="新ID:").pack(side=tk.LEFT, padx=5)
        self.new_id_var = tk.StringVar(value="2")
        ttk.Entry(row4, textvariable=self.new_id_var, width=6).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="设置ID", command=self._cmd_set_id).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="扭矩开", command=lambda: self._cmd_torque(True)).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="扭矩关", command=lambda: self._cmd_torque(False)).pack(side=tk.LEFT, padx=5)
        ttk.Button(row4, text="恢复出厂", command=self._cmd_reset).pack(side=tk.LEFT, padx=5)
        
        # 第五行: 同步写功能
        row5 = ttk.Frame(port_frame)
        row5.pack(fill=tk.X, pady=2)
        
        ttk.Label(row5, text="同步写(ID:位置:时间):").pack(side=tk.LEFT, padx=5)
        self.sync_var = tk.StringVar(value="1:2048:1000 2:1024:1500")
        ttk.Entry(row5, textvariable=self.sync_var, width=40).pack(side=tk.LEFT, padx=5)
        ttk.Button(row5, text="同步转动", command=self._cmd_sync).pack(side=tk.LEFT, padx=5)
        
        # ==================== 状态显示区域 ====================
        status_frame = ttk.LabelFrame(main_frame, text="舵机状态", padding="5")
        status_frame.pack(fill=tk.X, pady=5)
        
        self.status_text = tk.StringVar(value="就绪")
        ttk.Label(status_frame, textvariable=self.status_text, font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=10)
        self.status_label = ttk.Label(status_frame, text="● 未连接", foreground="red")
        self.status_label.pack(side=tk.RIGHT, padx=10)
        
        # ==================== 日志显示区域 ====================
        log_frame = ttk.LabelFrame(main_frame, text="日志 (含十六进制数据)", padding="5")
        log_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        # 创建文本控件，使用等宽字体显示十六进制
        self.log_text = scrolledtext.ScrolledText(log_frame, height=18, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        
        # 配置文本标签样式 (用于高亮显示)
        self.log_text.tag_config("send", foreground="blue")
        self.log_text.tag_config("receive", foreground="green")
        self.log_text.tag_config("error", foreground="red")
        self.log_text.tag_config("info", foreground="black")
        self.log_text.tag_config("hex", foreground="purple")
        
        log_btn_frame = ttk.Frame(log_frame)
        log_btn_frame.pack(fill=tk.X, pady=2)
        ttk.Button(log_btn_frame, text="清空日志", command=lambda: self.log_text.delete(1.0, tk.END)).pack(side=tk.RIGHT, padx=5)
        
        # 绑定回车键到"转动"操作
        self.root.bind('<Return>', lambda e: self._cmd_move())
    
    def _update_com_ports(self):
        """
        更新串口列表
        
        自动检测系统中所有可用的串口设备
        """
        ports = serial.tools.list_ports.comports()
        port_list = [p.device for p in ports]
        self.port_combo['values'] = port_list
        if port_list and not self.port_var.get():
            self.port_var.set(port_list[0])
    
    def _toggle_connect(self):
        """
        切换连接状态
        
        点击"连接"按钮时:
            1. 如果未连接: 尝试连接舵机
            2. 如果已连接: 断开连接
        """
        if self.servo is None:
            # ---- 连接 ----
            try:
                port = self.port_var.get()
                baud = int(self.baud_var.get())
                
                # 创建协议对象并打开串口，传入日志回调
                self.protocol = DSEServoProtocol(port, baud, log_callback=self._log)
                self.protocol.open()
                self.servo = self.protocol
                
                # 更新UI状态
                self.connect_btn.config(text="断开")
                self.status_label.config(text="● 已连接", foreground="green")
                self._log(f"已连接到 {port} @ {baud}bps", "info")
            except Exception as e:
                self._log(f"连接失败: {e}", "error")
                messagebox.showerror("错误", f"连接失败: {e}")
        else:
            # ---- 断开 ----
            try:
                self.protocol.close()
            except:
                pass
            self.protocol = None
            self.servo = None
            self.connect_btn.config(text="连接")
            self.status_label.config(text="● 未连接", foreground="red")
            self._log("已断开连接", "info")
    
    def _log(self, message: str, tag: str = "info"):
        """
        添加日志信息到日志窗口
        
        参数:
            message: 要显示的日志信息
            tag: 标签类型 (send/receive/error/info/hex)
        """
        timestamp = time.strftime("%H:%M:%S")
        
        # 检测消息类型，自动设置标签
        if tag == "info":
            # 自动识别消息类型
            if "[发送]" in message:
                tag = "send"
            elif "[接收]" in message:
                tag = "receive"
            elif "[超时]" in message or "失败" in message or "错误" in message:
                tag = "error"
            elif "校验" in message:
                tag = "hex"
        
        # 插入带标签的文本
        self.log_text.insert(tk.END, f"[{timestamp}] ", "info")
        self.log_text.insert(tk.END, f"{message}\n", tag)
        self.log_text.see(tk.END)  # 自动滚动到底部
    
    def _get_servo_id(self) -> int:
        """从输入框获取舵机ID"""
        try:
            return int(self.servo_id_var.get())
        except ValueError:
            raise ValueError("舵机ID必须是数字")
    
    def _get_target_pos(self) -> int:
        """从输入框获取目标位置"""
        try:
            val = int(self.target_pos_var.get())
            if not 0 <= val <= 4095:
                raise ValueError
            return val
        except ValueError:
            raise ValueError("目标位置必须是0-4095之间的数字")
    
    def _check_connected(self) -> bool:
        """检查是否已连接到舵机"""
        if self.servo is None:
            self._log("请先连接舵机", "error")
            return False
        return True
    
    # ==================== 命令响应函数 ====================
    # 以下函数对应界面上各个按钮的点击事件
    
    def _cmd_ping(self):
        """PING指令 - 查询舵机是否在线"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            _, _, status, _, _ = self.protocol.ping(servo_id)
            self._log(f"PING舵机{servo_id}成功，状态: 0x{status:02X}", "info")
            self._update_status(status)
        except Exception as e:
            self._log(f"PING失败: {e}", "error")
    
    def _cmd_move(self):
        """转动舵机 - 设置目标位置和运行时间"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            pos = self._get_target_pos()
            move_time = int(self.move_time_var.get() or "0")
            self.protocol.set_target_position(servo_id, pos, move_time)
            self._log(f"舵机{servo_id}转动到位置{pos}, 时间{move_time}ms", "info")
        except Exception as e:
            self._log(f"转动失败: {e}", "error")
    
    def _cmd_stop(self):
        """停止舵机 - 将当前位置设为目标位置"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            # 读取当前位置
            pos = self.protocol.get_present_position(servo_id)
            # 设置目标位置为当前位置 (立即停止)
            self.protocol.set_target_position(servo_id, pos, 0)
            self._log(f"舵机{servo_id}已停止", "info")
        except Exception as e:
            self._log(f"停止失败: {e}", "error")
    
    def _cmd_read_pos(self):
        """读取当前位置"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            pos = self.protocol.get_present_position(servo_id)
            self._log(f"舵机{servo_id}当前位置: {pos}", "info")
        except Exception as e:
            self._log(f"读取位置失败: {e}", "error")
    
    def _cmd_read_voltage(self):
        """读取当前电压"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            v = self.protocol.get_voltage(servo_id)
            self._log(f"舵机{servo_id}当前电压: {v}V", "info")
        except Exception as e:
            self._log(f"读取电压失败: {e}", "error")
    
    def _cmd_read_temp(self):
        """读取当前温度"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            t = self.protocol.get_temperature(servo_id)
            self._log(f"舵机{servo_id}当前温度: {t}°C", "info")
        except Exception as e:
            self._log(f"读取温度失败: {e}", "error")
    
    def _cmd_read_current(self):
        """读取当前电流"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            c = self.protocol.get_current(servo_id)
            self._log(f"舵机{servo_id}当前电流: {c}mA", "info")
        except Exception as e:
            self._log(f"读取电流失败: {e}", "error")
    
    def _cmd_read_id(self):
        """读取舵机ID"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            actual_id = self.protocol.get_id(servo_id)
            self._log(f"舵机{servo_id}实际ID: {actual_id}", "info")
            # 自动更新输入框
            self.servo_id_var.set(str(actual_id))
        except Exception as e:
            self._log(f"读取ID失败: {e}", "error")
    
    def _cmd_set_id(self):
        """设置舵机ID"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            new_id = int(self.new_id_var.get())
            if not 1 <= new_id <= 250:
                raise ValueError("新ID必须在1-250之间")
            self.protocol.set_id(servo_id, new_id)
            self._log(f"舵机{servo_id}ID已设置为{new_id}", "info")
            # 自动更新输入框
            self.servo_id_var.set(str(new_id))
        except Exception as e:
            self._log(f"设置ID失败: {e}", "error")
    
    def _cmd_torque(self, enable: bool):
        """控制扭矩开关"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            self.protocol.set_torque(servo_id, enable)
            self._log(f"舵机{servo_id}扭矩{'开启' if enable else '关闭'}", "info")
        except Exception as e:
            self._log(f"扭矩控制失败: {e}", "error")
    
    def _cmd_reset(self):
        """恢复出厂设置"""
        if not self._check_connected():
            return
        try:
            servo_id = self._get_servo_id()
            self.protocol.reset(servo_id)
            self._log(f"舵机{servo_id}已恢复出厂设置", "info")
        except Exception as e:
            self._log(f"恢复出厂设置失败: {e}", "error")
    
    def _cmd_sync(self):
        """同步写 - 同时控制多个舵机"""
        if not self._check_connected():
            return
        try:
            targets_text = self.sync_var.get().strip()
            if not targets_text:
                raise ValueError("请输入目标参数")
            
            # 解析输入: "1:2048:1000 2:1024:1500"
            targets = []
            for item in targets_text.split():
                parts = item.split(':')
                if len(parts) != 3:
                    raise ValueError(f"格式错误: {item}，正确格式: ID:位置:时间")
                servo_id = int(parts[0])
                pos = int(parts[1])
                move_time = int(parts[2])
                if not 0 <= pos <= 4095:
                    raise ValueError(f"舵机{servo_id}位置必须在0-4095之间")
                targets.append((servo_id, pos, move_time))
            
            self.protocol.sync_write(targets)
            self._log(f"同步转动: {len(targets)}个舵机", "info")
        except Exception as e:
            self._log(f"同步转动失败: {e}", "error")
    
    def _update_status(self, status: int):
        """
        解析舵机状态码并显示
        
        状态码位定义 (参考协议文档 2.4 章节):
            bit0: 欠压保护中 (0x01)
            bit1: 过压保护中 (0x02)
            bit2: 过温保护中 (0x04)
            bit3: 过流保护中 (0x08)
            bit4: 堵转保护中 (0x10)
        
        参数:
            status: 舵机返回的状态码
        """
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


# ============================================================================
# 第三部分：程序入口
# ============================================================================

def main():
    """
    程序入口函数
    
    创建GUI窗口并启动主事件循环
    """
    root = tk.Tk()
    app = ServoApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()