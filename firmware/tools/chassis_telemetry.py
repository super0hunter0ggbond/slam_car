"""香橙派串口合帧解码器：默认只读打印，不发送速度命令。"""
import argparse
import binascii
import math
import struct

FRAME_SIZE = 36
PREFIX = b"\xaa\x55\x81\x1d"


class TelemetryDecoder:
    """增量解析，支持拆包、粘包、噪声、坏CRC及载荷中的AA55。"""

    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        output = []
        while True:
            start = self.buffer.find(PREFIX)
            if start < 0:
                # 保留最多3字节，防止帧头跨两次read出现。
                del self.buffer[:-3]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break
            frame = bytes(self.buffer[:FRAME_SIZE])
            expected = struct.unpack_from("<H", frame, 34)[0]
            if binascii.crc_hqx(frame[2:34], 0xFFFF) != expected:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            del self.buffer[:FRAME_SIZE]
            values = struct.unpack_from("<BBBBIii6hHH", frame, 2)
            _, _, seq, flags, t_ms, left, right, gx, gy, gz, ax, ay, az, enc_age, imu_age = values
            output.append({
                "seq": seq, "flags": flags, "t_ms": t_ms,
                "enc_l": left, "enc_r": right,
                "gyro_i16": (gx, gy, gz), "acc_raw": (ax, ay, az),
                "gyro_dps": tuple(v * 0.01 for v in (gx, gy, gz)),
                "gyro_rad_s": tuple(v * 0.01 * math.pi / 180.0 for v in (gx, gy, gz)),
                "acc_g": tuple(v * 0.000244 for v in (ax, ay, az)),
                "acc_m_s2": tuple(v * 0.000244 * 9.80665 for v in (ax, ay, az)),
                "enc_age_ms": enc_age, "imu_age_ms": imu_age,
                "enc_t_ms": None if enc_age == 65535 else (t_ms - enc_age) & 0xFFFFFFFF,
                "imu_t_ms": None if imu_age == 65535 else (t_ms - imu_age) & 0xFFFFFFFF,
                "enc_valid": bool(flags & 1), "enc_new": bool(flags & 2),
                "imu_valid": bool(flags & 4), "imu_new": bool(flags & 8),
                "calibrated": bool(flags & 16), "attitude_valid": bool(flags & 32),
                "enc_overrun": bool(flags & 64), "gyro_clipped": bool(flags & 128),
            })
        return output


def make_speed_frame(seq, left_rpm, right_rpm):
    """原有下行协议；仅构造字节，不自动发送。先双零帧，再连续下发。"""
    if not all(math.isfinite(v) and -100 <= v <= 100 for v in (left_rpm, right_rpm)):
        raise ValueError("每轮速度必须在-100到100 RPM")
    body = struct.pack("<BBBhh", 1, 4, seq & 255, round(left_rpm * 10), round(right_rpm * 10))
    return b"\xaa\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--print-every", type=int, default=10, help="每N帧打印一次，默认10")
    args = parser.parse_args()
    if args.print_every < 1:
        parser.error("--print-every必须大于0")
    try:
        import serial
    except ImportError:
        parser.exit(1, "缺少pyserial，请执行：sudo apt install python3-serial\n")
    decoder = TelemetryDecoder()
    count = 0
    try:
        with serial.Serial(args.port, args.baud, timeout=0.2, exclusive=True) as uart:
            while True:
                # 等第一个字节，其余立即读已到达的内容，避免为凑满256字节增加延迟。
                for item in decoder.feed(uart.read(min(uart.in_waiting or 1, 256))):
                    count += 1
                    if count % args.print_every:
                        continue
                    print(
                        f"seq={item['seq']:3} t={item['t_ms']:10} "
                        f"L={item['enc_l']:10} R={item['enc_r']:10} "
                        f"gyro={tuple(round(v, 2) for v in item['gyro_dps'])} "
                        f"acc={tuple(round(v, 3) for v in item['acc_g'])} "
                        f"age={item['enc_age_ms']}/{item['imu_age_ms']}ms "
                        f"flags=0x{item['flags']:02X} CRC错误={decoder.crc_errors}",
                        flush=True,
                    )
    except KeyboardInterrupt:
        pass
    except serial.SerialException as error:
        parser.exit(1, f"串口错误：{error}\n")


if __name__ == "__main__":
    main()
