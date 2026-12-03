#!/usr/bin/env python3
"""手柄 -> /cmd_vel（差速小车）。

替代 teleop_twist_joy，增加角速度起步值：小车低于某个角速度转不动，
所以右摇杆一离开中位就直接给 angular_min，推满为 angular_max。

  按住 LB：左摇杆上下 = 线速度，右摇杆左右 = 角速度（向左为正 = 左转）
  松开 LB：发一帧 0 后停止发送

/cmd_vel 按 ROS 标准：linear.x 单位 m/s，angular.z 单位 rad/s。
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


class JoyTeleop(Node):

    def __init__(self):
        super().__init__('joy_teleop')
        p = self.declare_parameter
        self.enable_button = p('enable_button', 9).value          # LB
        self.require_enable = p('require_enable_button', True).value
        self.axis_linear = p('axis_linear', 1).value              # 左摇杆上下
        self.axis_angular = p('axis_angular', 2).value            # 右摇杆左右
        self.linear_max = p('linear_max', 0.3498).value           # m/s，满杆
        self.angular_min = math.radians(p('angular_min_dps', 45.0).value)
        self.angular_max = math.radians(p('angular_max_dps', 90.0).value)
        # 摇杆值小于此阈值视为回中（joy 节点已做过 deadzone，这里再兜底）
        self.stick_deadzone = p('stick_deadzone', 0.02).value

        if not 0.0 <= self.angular_min <= self.angular_max:
            raise ValueError('需要 0 <= angular_min_dps <= angular_max_dps')

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.sent_stop = True
        self.get_logger().info(
            '按住 buttons[%d] 使能 | 线速度 axes[%d] 满杆 %.3f m/s | '
            '角速度 axes[%d] 起步 %.0f°/s 满杆 %.0f°/s'
            % (self.enable_button, self.axis_linear, self.linear_max, self.axis_angular,
               math.degrees(self.angular_min), math.degrees(self.angular_max)))

    @staticmethod
    def _get(seq, i):
        return seq[i] if 0 <= i < len(seq) else 0

    def shape_angular(self, a):
        """摇杆 [-1, 1] -> 角速度：回中为 0，离开中位从 angular_min 线性增大到 angular_max。"""
        if abs(a) < self.stick_deadzone:
            return 0.0
        mag = min(1.0, abs(a))
        # 去掉兜底死区后重新归一化，保证刚离开死区就是 angular_min
        mag = (mag - self.stick_deadzone) / (1.0 - self.stick_deadzone)
        w = self.angular_min + (self.angular_max - self.angular_min) * mag
        return math.copysign(w, a)

    def on_joy(self, msg):
        enabled = (not self.require_enable) or self._get(msg.buttons, self.enable_button) == 1
        if not enabled:
            if not self.sent_stop:
                self.pub.publish(Twist())  # 松开使能键：发一帧 0
                self.sent_stop = True
            return

        lin = self._get(msg.axes, self.axis_linear)
        ang = self._get(msg.axes, self.axis_angular)
        t = Twist()
        if abs(lin) >= self.stick_deadzone:
            t.linear.x = self.linear_max * max(-1.0, min(1.0, lin))
        t.angular.z = self.shape_angular(ang)
        self.pub.publish(t)
        self.sent_stop = False


def main():
    rclpy.init()
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())  # 退出时发 0
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
