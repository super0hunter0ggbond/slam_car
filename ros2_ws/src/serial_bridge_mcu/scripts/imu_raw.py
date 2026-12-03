#!/usr/bin/env python3
"""不依赖 ROS，直接读 /dev/ttyS1 解析 M0 遥测，原地刷新显示 IMU 原始数据和 flags。

用法：python3 ~/robot_ws/src/serial_bridge_mcu/scripts/imu_raw.py [串口]
注意：运行时不能同时开着 mcu_serial_node（会抢串口数据）。Ctrl+C 退出。
"""
import binascii
import os
import struct
import sys
import termios
import time

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyS1'
FLAG_NAMES = [
    (0x01, '编码器有效'), (0x02, '编码器新样本'), (0x04, 'IMU有效'), (0x08, 'IMU新样本'),
    (0x10, '陀螺已校准'), (0x20, 'M0姿态有效'), (0x40, '编码器积压'), (0x80, '陀螺饱和'),
]


def open_port(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY)
    attr = termios.tcgetattr(fd)
    attr[0] = 0                                   # iflag
    attr[1] = 0                                   # oflag
    attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attr[3] = 0                                   # lflag
    attr[4] = attr[5] = termios.B115200
    attr[6][termios.VMIN] = 0
    attr[6][termios.VTIME] = 1
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def main():
    fd = open_port(PORT)
    buf = bytearray()
    frames = crc_err = 0
    last = None
    calib_since = None
    t0 = time.time()
    last_draw = 0.0
    sys.stdout.write('\033[?25l\033[2J')
    try:
        while True:
            buf += os.read(fd, 512)
            while True:
                i = buf.find(b'\xaa\x55\x81\x1d')
                if i < 0:
                    del buf[:max(0, len(buf) - 3)]
                    break
                if len(buf) - i < 36:
                    del buf[:i]
                    break
                f = bytes(buf[i:i + 36])
                if binascii.crc_hqx(f[2:34], 0xFFFF) == struct.unpack_from('<H', f, 34)[0]:
                    frames += 1
                    last = f
                    del buf[:i + 36]
                else:
                    crc_err += 1
                    del buf[:i + 1]

            now = time.time()
            if now - last_draw < 0.05:
                continue
            last_draw = now
            L = ['M0 IMU 原始数据（%s，Ctrl+C 退出）  运行 %.0fs' % (PORT, now - t0), '─' * 70]
            if last is None:
                L.append('等待遥测帧……（收到 0 帧：M0 没上电、接线不对，或串口被别的程序占用）')
            else:
                seq, flags, t_ms = last[4], last[5], struct.unpack_from('<I', last, 6)[0]
                encl, encr = struct.unpack_from('<ii', last, 10)
                g = struct.unpack_from('<hhh', last, 18)
                a = struct.unpack_from('<hhh', last, 24)
                ea, ia = struct.unpack_from('<HH', last, 30)
                calibrated = bool(flags & 0x10)
                if calibrated and calib_since is None:
                    calib_since = now - t0
                L.append('帧数 %d  CRC错 %d  seq=%3d  M0开机 %.1f s' % (frames, crc_err, seq, t_ms / 1000))
                L.append('')
                L.append('flags = 0x%02X' % flags)
                for mask, name in FLAG_NAMES:
                    L.append('  %s %s' % ('■' if flags & mask else '□', name))
                L.append('')
                L.append('陀螺 原始 gx=%6d gy=%6d gz=%6d' % g)
                L.append('     °/s  gx=%+7.2f gy=%+7.2f gz=%+7.2f' % tuple(v * 0.01 for v in g))
                L.append('加速 原始 ax=%6d ay=%6d az=%6d' % a)
                ag = tuple(v * 0.000244 for v in a)
                L.append('     g    ax=%+7.3f ay=%+7.3f az=%+7.3f  模长 %.3f'
                         % (ag + ((ag[0] ** 2 + ag[1] ** 2 + ag[2] ** 2) ** 0.5,)))
                L.append('编码器   L=%d  R=%d   年龄 enc=%dms imu=%dms' % (encl, encr, ea, ia))
                L.append('')
                if calibrated:
                    L.append('✔ 陀螺已校准' + ('（本工具运行第 %.1f 秒看到）' % calib_since))
                else:
                    L.append('✘ 陀螺未校准：保持小车静止。M0 开机已 %.1f s，正常应在约 3 s 内完成'
                             % (t_ms / 1000))
            sys.stdout.write('\033[H' + '\n'.join(x + '\033[K' for x in L) + '\n\033[J')
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write('\033[?25h\n')
        os.close(fd)


if __name__ == '__main__':
    main()
