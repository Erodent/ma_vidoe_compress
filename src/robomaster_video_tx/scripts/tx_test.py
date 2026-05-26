#!/usr/bin/env python3
"""
RoboMaster图传链路数据发送模块 - 串口测试脚本
用于验证串口连接和基本通信功能
"""

import serial
import time
import sys

def test_serial_connection(port, baud_rate):
    """测试串口连接"""
    print(f"正在测试串口连接: {port} @ {baud_rate} baud")
    
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud_rate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=1
        )
        
        print(f"✓ 串口 {port} 打开成功")
        print(f"  - 波特率: {ser.baudrate}")
        print(f"  - 数据位: {ser.bytesize}")
        print(f"  - 校验位: {ser.parity}")
        print(f"  - 停止位: {ser.stopbits}")
        
        # 发送测试数据
        test_data = bytes([0xA5, 0x04, 0x00, 0x00, 0x00, 0x10, 0x03, 0x00, 0x00, 0x00, 0x00])
        ser.write(test_data)
        print(f"✓ 发送测试数据: {test_data.hex()}")
        
        # 尝试读取数据
        time.sleep(0.1)
        if ser.in_waiting > 0:
            received = ser.read(ser.in_waiting)
            print(f"✓ 接收到数据: {received.hex()}")
        else:
            print("⚠ 未接收到响应数据（可能正常，取决于图传模块配置）")
        
        ser.close()
        print("✓ 串口测试完成")
        return True
        
    except serial.SerialException as e:
        print(f"✗ 串口连接失败: {e}")
        return False
    except Exception as e:
        print(f"✗ 测试过程中发生错误: {e}")
        return False

def main():
    if len(sys.argv) < 2:
        print("用法: python3 test_serial.py <串口设备> [波特率]")
        print("示例: python3 test_serial.py /dev/ttyUSB0 921600")
        print("      python3 test_serial.py COM1 921600")
        sys.exit(1)
    
    port = sys.argv[1]
    baud_rate = int(sys.argv[2]) if len(sys.argv) > 2 else 921600
    
    success = test_serial_connection(port, baud_rate)
    
    if success:
        print("\n✓ 串口测试通过，可以启动RoboMaster图传节点")
        sys.exit(0)
    else:
        print("\n✗ 串口测试失败，请检查硬件连接和权限")
        sys.exit(1)

if __name__ == "__main__":
    main()