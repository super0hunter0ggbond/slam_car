#!/usr/bin/env python3
"""把镭神 N10_P 的 /scan 整形成固定点数的 /scan_fixed，供 slam_toolbox 使用。

N10_P 驱动发布的 LaserScan 有两个问题，slam_toolbox 会丢弃每一帧：
  1. 双回波格式：ranges 有 2×count_num 个点（前一半第一回波、后一半第二回波），
     而 angle_min/max/increment 只描述一圈 count_num 个点
  2. count_num 每帧在 439~442 之间变化，slam_toolbox 要求点数固定

处理：按角度重新分到固定 num_bins 个格子（默认 440，与原生分辨率相当），
每格取第一回波（默认丢弃第二回波，多为噪声；可用参数 use_second_echo:=true 打开补点）。输出一圈 0~2π（不含 2π）。
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanNormalizer(Node):

    def __init__(self):
        super().__init__('scan_normalizer')
        self.num_bins = int(self.declare_parameter('num_bins', 440).value)
        # 第二回波多为噪声，近处的假点会被代价地图当成障碍，默认不用
        self.use_second_echo = bool(self.declare_parameter('use_second_echo', False).value)
        self.pub = self.create_publisher(LaserScan, 'scan_fixed', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.warned = False
        self.get_logger().info('/scan -> /scan_fixed，固定 %d 点' % self.num_bins)

    def on_scan(self, msg):
        if msg.angle_increment <= 0.0 or not msg.ranges:
            return
        span = msg.angle_max - msg.angle_min
        per_rev = int(round(span / msg.angle_increment))  # 一圈的点数（count_num）
        n = len(msg.ranges)
        if n >= 2 * per_rev:
            echoes = [(0, per_rev)]  # 双回波：前一半为第一回波
            if self.use_second_echo:
                echoes.append((per_rev, 2 * per_rev))
        else:
            echoes = [(0, n)]
            if not self.warned:
                self.get_logger().info('输入为单回波格式（%d 点）' % n)
                self.warned = True

        nb = self.num_bins
        inc_out = 2.0 * math.pi / nb
        out = [math.inf] * nb
        out_i = [0.0] * nb
        have_int = len(msg.intensities) == n
        rmin, rmax = msg.range_min, msg.range_max

        for echo_idx, (a, b) in enumerate(echoes):
            for k in range(a, b):
                r = msg.ranges[k]
                if not math.isfinite(r) or r < rmin or r > rmax or r <= 0.0:
                    continue
                ang = msg.angle_min + (k - a) * msg.angle_increment
                j = int(round(ang / inc_out)) % nb
                if echo_idx == 0:
                    if r < out[j]:  # 同一格多个第一回波点取最近的
                        out[j] = r
                        out_i[j] = msg.intensities[k] if have_int else 0.0
                elif not math.isfinite(out[j]):  # 第一回波缺失时才用第二回波
                    out[j] = r
                    out_i[j] = msg.intensities[k] if have_int else 0.0

        s = LaserScan()
        s.header = msg.header
        s.angle_min = 0.0
        s.angle_increment = inc_out
        s.angle_max = inc_out * (nb - 1)
        s.time_increment = 0.0
        s.scan_time = msg.scan_time
        s.range_min = msg.range_min
        s.range_max = msg.range_max
        s.ranges = out
        s.intensities = out_i
        self.pub.publish(s)


def main():
    rclpy.init()
    node = ScanNormalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
