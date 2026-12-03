"""验证交付给香橙派的同一份Python解码器。"""
from pathlib import Path
import binascii
import importlib.util
import random
import struct

root = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("codec", root / "tools/chassis_telemetry.py")
codec = importlib.util.module_from_spec(spec)
spec.loader.exec_module(codec)


def packet(seq=42, t_ms=1000):
    body = struct.pack("<BBBBIii6hHH", 0x81, 29, seq, 0x3F, t_ms, 1234, -5678,
                       125, -250, 0, 0, 0, 4098, 2, 1)
    return b"\xaa\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


frame = packet()
assert len(frame) == 36
for split in range(37):
    parser = codec.TelemetryDecoder()
    result = parser.feed(frame[:split]) + parser.feed(frame[split:])
    assert len(result) == 1
    data = result[0]
    assert data["enc_l"] == 1234 and data["enc_r"] == -5678
    assert data["gyro_dps"] == (1.25, -2.5, 0.0)
    assert data["enc_t_ms"] == 998 and data["imu_t_ms"] == 999
    assert data["imu_valid"] and data["calibrated"] and not data["gyro_clipped"]
    assert abs(data["acc_g"][2] - 0.999912) < 1e-9
bad = bytearray(frame)
bad[20] ^= 1
parser = codec.TelemetryDecoder()
assert len(parser.feed(b"hello\r\n" + bad + frame + frame)) == 2
assert parser.crc_errors >= 1
parser = codec.TelemetryDecoder()
noise = random.Random(42).randbytes(100000)
result = parser.feed(noise + frame)
assert result[-1]["seq"] == 42 and len(parser.buffer) < 36
body = bytearray(frame[2:34])
body[16:18] = b"\xaa\x55"  # 有效载荷内部也可能出现帧头。
embedded = b"\xaa\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))
assert len(codec.TelemetryDecoder().feed(embedded + frame)) == 2
assert codec.make_speed_frame(1, 30, -30).hex(" ") == "aa 55 01 04 01 2c 01 d4 fe 21 7d"
print("PASS: Python telemetry all split positions/noise/CRC/embedded-header, signed values, units and speed codec")
print("协议测试帧：", frame.hex(" "))
