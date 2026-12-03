#!/usr/bin/env python3
"""原地刷新的实时监视器：不滚屏，用来观察 IMU 响应速度。

订阅 /imu/data_raw、/imu/data、/odom、/odometry/filtered，
默认每秒刷新 20 次。用法：
  ros2 run serial_bridge_mcu imu_monitor.py
  ros2 run serial_bridge_mcu imu_monitor.py --ros-args -p refresh_hz:=30.0
"""
import collections
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

DEG = 180.0 / math.pi
SPARK = ' ▁▂▃▄▅▆▇█'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rpy_of(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch, yaw_of(q)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stamp_sec(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def bar(value, full_scale, width=31):
    """以中间为 0 的横条，左负右正。"""
    half = width // 2
    n = int(round(max(-1.0, min(1.0, value / full_scale)) * half))
    cells = [' '] * width
    cells[half] = '│'
    if n > 0:
        for i in range(half + 1, half + 1 + n):
            cells[i] = '█'
    elif n < 0:
        for i in range(half + n, half):
            cells[i] = '█'
    return '[' + ''.join(cells) + ']'


def spark(values, full_scale):
    if not values:
        return ''
    out = []
    for v in values:
        level = min(1.0, abs(v) / full_scale)
        out.append(SPARK[int(round(level * (len(SPARK) - 1)))])
    return ''.join(out)


class Rate:
    """最近 1 秒的消息频率。"""

    def __init__(self):
        self.times = collections.deque()

    def tick(self, t):
        self.times.append(t)

    def hz(self, now):
        while self.times and now - self.times[0] > 1.0:
            self.times.popleft()
        return len(self.times)


class Monitor(Node):

    def __init__(self):
        super().__init__('imu_monitor')
        self.refresh_hz = self.declare_parameter('refresh_hz', 20.0).value
        self.gyro_scale = self.declare_parameter('gyro_full_scale_dps', 200.0).value

        self.raw = None
        self.raw_rate = Rate()
        self.raw_latency = collections.deque(maxlen=100)
        self.gz_hist = collections.deque(maxlen=60)  # 约 3 秒（20Hz 抽样）
        self.gz_peak = collections.deque()           # (时间, |gz|)，保留 1 秒

        self.filt = None
        self.filt_yaw0 = None
        self.filt_rate = Rate()
        self.odom = None
        self.odom_rate = Rate()
        self.ekf = None
        self.ekf_rate = Rate()
        self.ekf_yaw0 = None

        self.create_subscription(Imu, '/imu/data_raw', self.on_raw, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.on_filt, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 20)
        self.create_timer(1.0 / self.refresh_hz, self.draw)
        self.started = time.time()

        sys.stdout.write('\033[?25l\033[2J')  # 隐藏光标、清屏一次

    # ---- 回调 ----
    def on_raw(self, m):
        now = time.time()
        self.raw = m
        self.raw_rate.tick(now)
        self.raw_latency.append(now - stamp_sec(m))
        gz = m.angular_velocity.z * DEG
        self.gz_peak.append((now, abs(gz)))

    def on_filt(self, m):
        self.filt = m
        self.filt_rate.tick(time.time())
        if self.filt_yaw0 is None:
            self.filt_yaw0 = yaw_of(m.orientation)

    def on_odom(self, m):
        self.odom = m
        self.odom_rate.tick(time.time())

    def on_ekf(self, m):
        self.ekf = m
        self.ekf_rate.tick(time.time())
        if self.ekf_yaw0 is None:
            self.ekf_yaw0 = yaw_of(m.pose.pose.orientation)

    # ---- 绘制 ----
    def draw(self):
        now = time.time()
        L = []
        L.append('IMU 实时监视（原地刷新，Ctrl+C 退出）   运行 %.0fs   刷新 %.0fHz'
                 % (now - self.started, self.refresh_hz))
        L.append('─' * 78)

        if self.raw is None:
            L.append('等待 /imu/data_raw ……请先启动 chassis.launch.py')
        else:
            g = self.raw.angular_velocity
            a = self.raw.linear_acceleration
            gx, gy, gz = g.x * DEG, g.y * DEG, g.z * DEG
            ax, ay, az = a.x / 9.80665, a.y / 9.80665, a.z / 9.80665
            while self.gz_peak and now - self.gz_peak[0][0] > 1.0:
                self.gz_peak.popleft()
            peak = max((p for _, p in self.gz_peak), default=0.0)
            self.gz_hist.append(gz)
            lat = sorted(self.raw_latency)
            lat_med = lat[len(lat) // 2] * 1000 if lat else float('nan')
            age = (now - stamp_sec(self.raw)) * 1000

            L.append('/imu/data_raw  %3d Hz   延迟 中位 %5.1f ms   最新一帧距今 %6.1f ms'
                     % (self.raw_rate.hz(now), lat_med, age))
            L.append('')
            L.append('角速度 °/s（横条满量程 ±%.0f）' % self.gyro_scale)
            L.append('  gx %+9.2f   %s' % (gx, bar(gx, self.gyro_scale)))
            L.append('  gy %+9.2f   %s' % (gy, bar(gy, self.gyro_scale)))
            L.append('  gz %+9.2f   %s   1秒峰值 %6.1f' % (gz, bar(gz, self.gyro_scale), peak))
            L.append('  gz 近3秒 |%s|' % spark(self.gz_hist, self.gyro_scale).ljust(60))
            L.append('')
            L.append('加速度 g')
            L.append('  ax %+7.3f   %s' % (ax, bar(ax, 2.0)))
            L.append('  ay %+7.3f   %s' % (ay, bar(ay, 2.0)))
            L.append('  az %+7.3f   %s   模长 %.3f g'
                     % (az, bar(az, 2.0), math.sqrt(ax * ax + ay * ay + az * az)))

        L.append('─' * 78)
        if self.filt is not None and self.filt_rate.hz(now) > 0:
            r, p, y = rpy_of(self.filt.orientation)
            y = wrap(y - self.filt_yaw0)
            L.append('Madgwick %3d Hz   横滚 %+7.1f°   俯仰 %+7.1f°   航向 %+7.1f°（相对启动）'
                     % (self.filt_rate.hz(now), r * DEG, p * DEG, y * DEG))
        else:
            L.append('Madgwick   未收到 /imu/data')

        if self.odom is not None and self.odom_rate.hz(now) > 0:
            o = self.odom
            L.append('轮式     %3d Hz   线速度 %+6.3f m/s   角速度 %+7.1f °/s   航向 %+7.1f°'
                     % (self.odom_rate.hz(now), o.twist.twist.linear.x,
                        o.twist.twist.angular.z * DEG, yaw_of(o.pose.pose.orientation) * DEG))
        else:
            L.append('轮式       未收到 /odom')

        if self.ekf is not None and self.ekf_rate.hz(now) > 0:
            e = self.ekf
            yaw = wrap(yaw_of(e.pose.pose.orientation) - self.ekf_yaw0)
            L.append('EKF融合  %3d Hz   线速度 %+6.3f m/s   角速度 %+7.1f °/s   航向 %+7.1f°'
                     % (self.ekf_rate.hz(now), e.twist.twist.linear.x,
                        e.twist.twist.angular.z * DEG, yaw * DEG))
            L.append('                  位置 x=%+.3f m  y=%+.3f m'
                     % (e.pose.pose.position.x, e.pose.pose.position.y))
        else:
            L.append('EKF融合    未收到 /odometry/filtered')

        # 回到左上角逐行覆盖，行尾清除残留字符，避免闪烁
        sys.stdout.write('\033[H' + '\n'.join(line + '\033[K' for line in L) + '\n\033[J')
        sys.stdout.flush()


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write('\033[?25h\n')  # 恢复光标
        sys.stdout.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
