#!/usr/bin/env python3
"""底盘 UART 联调工具，支持回显检查、只读监听和轮速测试。"""

import argparse
import binascii
import math
import struct
import sys
import time

def show_received(data):
    print(f"接收 {len(data)} 字节：{data!r} | HEX {data.hex(' ').upper()}", flush=True)


def check_echo(uart):
    message = b"hello\n"
    print(f"发送：{message!r}", flush=True)
    uart.write(message)
    reply = uart.read(len(message))
    show_received(reply)
    if reply != message:
        print("回显不匹配，请检查底盘是否运行回显固件。", file=sys.stderr)
        return 1
    print("回显通过，串口收发正常。")
    return 0


def listen(uart):
    print("只读监听中，按 Ctrl+C 退出。", flush=True)
    while True:
        data = uart.read(min(uart.in_waiting or 1, 256))
        if data:
            show_received(data)


def speed_frame(sequence, left, right):
    body = struct.pack("<BBBhh", 0x01, 4, sequence, left, right)
    return b"\xAA\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def speed_tenths(value):
    rpm = float(value)
    if not math.isfinite(rpm) or not -100 <= rpm <= 100:
        raise argparse.ArgumentTypeError("轮速必须在 -100 至 100 RPM 之间")
    return round(rpm * 10)


def drive(uart, left, right, seconds):
    sequence = 0

    def send(left, right):
        nonlocal sequence
        uart.write(speed_frame(sequence, left, right))
        sequence = (sequence + 1) & 0xFF

    # 等上一次串口会话超时，再从双零命令开始。
    time.sleep(0.3)
    print(f"发送目标：左 {left / 10:g}、右 {right / 10:g} RPM，持续 {seconds:g} 秒。", flush=True)
    try:
        send(0, 0)
        time.sleep(0.02)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(left, right)
            time.sleep(0.02)
    finally:
        send(0, 0)
        uart.flush()
        print("已发送双零停车命令。", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("echo", "listen", "drive"), help="回显、监听或轮速测试")
    parser.add_argument("--port", default="/dev/ttyS1", help="串口设备，默认 /dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--left", type=speed_tenths, default=0, help="左轮目标 RPM")
    parser.add_argument("--right", type=speed_tenths, default=0, help="右轮目标 RPM")
    parser.add_argument("--seconds", type=float, default=2.0, help="轮速测试时长，默认 2 秒")
    args = parser.parse_args()
    if args.mode == "drive" and not 0 < args.seconds <= 10:
        parser.error("轮速测试时长必须大于 0 且不超过 10 秒")

    try:
        import serial
    except ImportError:
        print("缺少 pyserial。Debian/Ubuntu 可执行：sudo apt install python3-serial", file=sys.stderr)
        return 2

    try:
        with serial.serial_for_url(args.port, baudrate=args.baud, timeout=2, write_timeout=2) as uart:
            if args.mode == "echo":
                return check_echo(uart)
            if args.mode == "drive":
                drive(uart, args.left, args.right, args.seconds)
            else:
                listen(uart)
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        print(f"串口操作失败（{args.port}）：{error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
