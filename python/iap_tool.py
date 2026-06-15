#!/usr/bin/env python3
"""
GD32 IAP 一键升级工具 v3 (精简高效调试版 - 动态等待优化)
"""

import serial
import struct
import time
import os

# ====== 串口与文件配置 ======
COM_PORT    = "COM23"
BAUD        = 115200
BIN_FILE    = "gd32f427_demo.bin"

PKT_SIZE    = 256
BATCH_COUNT = 10
TIMEOUT     = 3.0
ACK_RETRIES = 3

def calc_crc(seq, pkt_type, data):
    """ 计算单包的异或校验和 """
    crc = seq ^ pkt_type ^ (len(data) & 0xFF) ^ ((len(data) >> 8) & 0xFF)
    for b in data:
        crc ^= b
    return crc & 0xFF

def build_packet(seq, pkt_type, data):
    """ 组装物理数据包: 0xAA + Seq + Type + Len(2B) + Payload + CRC """
    length = len(data)
    header = struct.pack('<BBBBB', 0xAA, seq, pkt_type, length & 0xFF, (length >> 8) & 0xFF)
    crc = calc_crc(seq, pkt_type, data)
    return header + data + bytes([crc])

def send_and_wait(ser, packet, expected_seq, pkt_desc="数据包"):
    """
    发送数据包并等待确认。
    如果在等待期间 MCU 通过 printf 输出了明文日志，将实时拦截并打印。
    """
    for retry in range(ACK_RETRIES):
        if retry == 0:
            print(f"\n---> 发送 {pkt_desc} (Seq={expected_seq})... ", end='', flush=True)
        else:
            print(f"\n---> 重试发送 {pkt_desc} (Seq={expected_seq}) [{retry+1}/{ACK_RETRIES}]... ", end='', flush=True)
        
        # 发送数据
        ser.write(packet)
        ser.flush()

        # 【核心策略】给 MCU 留出短暂的物理接收与硬件响应时间，避免连发冲垮下位机
        time.sleep(0.015) 

        log_line = b""
        deadline = time.time() + TIMEOUT
        
        while time.time() < deadline:
            if ser.in_waiting > 0:
                b = ser.read(1)[0]
                
                # 1. 检测是否为 MCU 的明文 ASCII 日志字符 (包含换行符)
                if (32 <= b <= 126) or b in (10, 13): 
                    if b in (10, 13): 
                        if log_line.strip():
                            # 捕获到了 MCU 的异常打印，强行换行输出
                            print(f"\n  [MCU日志] {log_line.decode('ascii', errors='ignore').strip()}")
                        log_line = b""
                    else:
                        log_line += bytes([b])
                    continue
                
                # 2. 检测协议控制字 (0xCC = ACK, 0xEE = NAK)
                if b in (0xCC, 0xEE):
                    # 紧接着读取 1 字节的序号
                    time.sleep(0.002) # 微调等待序号数据就绪
                    b2 = ser.read(1)[0] if ser.in_waiting > 0 else 0xFF
                    
                    if b == 0xCC and b2 == expected_seq:
                        print("【成功 ACK】", end='', flush=True)
                        return True
                    elif b == 0xEE and b2 == expected_seq:
                        print(f"\n  [!] MCU 明确返回了 NAK (Seq={b2})！", end='')
                        break # 跳出 while，直接触发下一次 retry 重发
                    else:
                        print(f"\n  [?] 收到错位协议控制包: 期待(Type={hex(b)}, Seq={expected_seq})，实际(Type={hex(b)}, Seq={b2})")
            else:
                time.sleep(0.002)
                
        # 打印最后没来得及换行的残留文本
        if log_line.strip():
            print(f"\n  [MCU日志] {log_line.decode('ascii', errors='ignore').strip()}")
            
        print("【无响应或校验失败】", end='', flush=True)
        time.sleep(0.1) # 重试前的缓冲延时

    return False

def wait_for_keyword(ser, keyword, timeout=15):
    """ 用于第一、二阶段等待 MCU 的明文握手关键字 """
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        if ser.in_waiting:
            ch = ser.read(1)
            buf += ch
            try: 
                print(ch.decode('ascii'), end='', flush=True)
            except: 
                pass
            if keyword.encode() in buf:
                return True
        else:
            time.sleep(0.005)
    return False

def main():
    if not os.path.exists(BIN_FILE):
        print(f"❌ 错误: 找不到固件文件 '{BIN_FILE}'，请确认文件路径。")
        return

    with open(BIN_FILE, 'rb') as f:
        file_data = f.read()
    file_size = len(file_data)
    total_pkts = (file_size + PKT_SIZE - 1) // PKT_SIZE

    print(f"=========================================")
    print(f" 固件文件 : {BIN_FILE}")
    print(f" 文件大小 : {file_size} Bytes")
    print(f" 数据总包 : {total_pkts} 包 (每包 {PKT_SIZE} 字节)")
    print(f"=========================================")

    input("\n>>> 请确保板子已上电，按 [Enter] 开始升级...")

    # 初始化串口
    ser = serial.Serial(COM_PORT, BAUD, timeout=0.1)
    time.sleep(0.2)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    # ===== Step 0: QUERY 查询当前程序状态 =====
    print("\n--- Step 0: 发送 QUERY 查询当前程序状态 ---")
    ser.reset_input_buffer()

    # 发送 QUERY 命令（发送多次确保可靠到达）
    ser.write(b"QUERY\r\n")
    ser.flush()
    time.sleep(0.05)

    # 等待并解析返回结果
    deadline = time.time() + 5
    buf = b""
    is_app = False
    is_boot = False
    while time.time() < deadline:
        if ser.in_waiting:
            ch = ser.read(1)
            buf += ch
            try:
                print(ch.decode('ascii'), end='', flush=True)
            except:
                pass
            text = buf.decode('ascii', errors='ignore')
            if "APP OK" in text:
                is_app = True
                break
            elif "BOOT OK" in text:
                is_boot = True
                break
        else:
            time.sleep(0.005)

    if not is_app and not is_boot:
        print("\n❌ 错误: 查询 MCU 状态超时或无法识别回复，升级终止。")
        ser.close()
        return

    if is_app:
        print("\n  [当前处于 APP 模式] 发送 IAPSTART 指令跳转到 Bootloader...")
        ser.reset_input_buffer()
        for _ in range(3):
            ser.write(b"IAPSTART\r\n")
            ser.flush()
            time.sleep(0.05)

        if not wait_for_keyword(ser, "OK", timeout=15):
            print("\n❌ 错误: IAPSTART 未收到 OK 回应，升级终止。")
            ser.close()
            return

        # ------------------ 修改的核心部分 ------------------
        print("\n  [动态等待] 等待 MCU 重启并切换至 Bootloader (最长 5 秒)...")
        # 传入 "BOOT OK" 作为终止符。如果 MCU 在 5 秒内发送了该关键字，函数立刻返回 True
        if not wait_for_keyword(ser, "BOOT OK", timeout=5):
            print("\n❌ 错误: 等待 MCU 返回 'BOOT OK' 超时，升级终止。")
            ser.close()
            return

        # 稍微缓冲一下，并清空可能存在的残余启动日志
        time.sleep(0.1)
        ser.reset_input_buffer()
        print("\n  [Bootloader 已成功启动，继续升级流程]")
        # ----------------------------------------------------
    else:
        print("\n  [当前处于 BOOT 模式] 直接开始升级流程...")

    # ===== Step 1: START =====
    print("\n--- Step 1: 发送 START 命令并等待擦除 ---")
    for _ in range(3):
        ser.write(b"START\r\n")
        ser.flush()
        time.sleep(0.05)

    if not wait_for_keyword(ser, "ERASE_OK", timeout=15):
        print("\n❌ 错误: 等待下位机返回 ERASE_OK 超时，升级终止。")
        ser.close()
        return

    # ===== Step 2: SIZE =====
    print("\n--- Step 2: 发送固件大小 SIZE ---")
    time.sleep(0.1)
    ser.reset_input_buffer() 
    ser.write(f"SIZE:{file_size}\r\n".encode())
    ser.flush()

    if not wait_for_keyword(ser, "SEND_BIN", timeout=5):
        print("\n❌ 错误: 等待下位机返回 SEND_BIN 超时，升级终止。")
        ser.close()
        return

    # ===== Step 3: 发送 BIN 数据 =====
    print(f"\n\n--- Step 3: 开始传输固件数据 ---")
    time.sleep(0.2) 
    ser.reset_input_buffer()

    seq = 0
    batch_crcs = []

    for pkt_idx in range(total_pkts):
        start = pkt_idx * PKT_SIZE
        end   = min(start + PKT_SIZE, file_size)
        chunk = file_data[start:end]

        # 1. 发送标准数据包
        pkt = build_packet(seq, 0x01, chunk)
        if not send_and_wait(ser, pkt, seq, f"DataPkt[{pkt_idx+1}/{total_pkts}]"):
            print(f"\n\n❌ 错误: 第 {pkt_idx+1} 包数据传输失败，升级终止。")
            ser.close()
            return

        batch_crcs.append(calc_crc(seq, 0x01, chunk))
        seq = (seq + 1) & 0xFF

        # 2. 每 10 包或最后一包，发送批次校验包
        if len(batch_crcs) >= BATCH_COUNT or pkt_idx == total_pkts - 1:
            # 如果最后一批不足 10 包，后面补 0x00
            while len(batch_crcs) < BATCH_COUNT:
                batch_crcs.append(0x00)

            pkt = build_packet(seq, 0x02, bytes(batch_crcs))
            if not send_and_wait(ser, pkt, seq, "BatchCrcPkt"):
                print(f"\n\n❌ 错误: 批次 CRC 校验未通过，升级终止。")
                ser.close()
                return

            seq = (seq + 1) & 0xFF
            batch_crcs = []

    # ===== Step 4: END =====
    print("\n\n--- Step 4: 发送结束标记包 END ---")
    time.sleep(0.1)
    ser.reset_input_buffer()
    
    pkt = build_packet(seq, 0x03, struct.pack('<I', file_size))
    if not send_and_wait(ser, pkt, seq, "EndPkt"):
        print("\n❌ 错误: 结束包发送确认失败。")
        ser.close()
        return

    # ===== Step 5: 最终校验 =====
    print("\n\n--- Step 5: 等待 MCU 最终运行校验结果 ---")
    if wait_for_keyword(ser, "OK", timeout=5):
        print(f"\n\n✅ 【升级成功】固件已成功写入并完成跳转运行！")
    else:
        print(f"\n\n❌ 错误: MCU 最终 App 校验失败。")

    ser.close()

if __name__ == "__main__":
    main()