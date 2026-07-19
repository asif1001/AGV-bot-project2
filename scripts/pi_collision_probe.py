#!/usr/bin/env python3
"""Publish cmd_vel_nav and record cmd_vel for collision-monitor verification."""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class Probe(Node):
    def __init__(self):
        super().__init__('collision_probe')
        self.pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.samples = []
        self.states = []
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        try:
            from nav2_msgs.msg import CollisionMonitorState
            self.create_subscription(
                CollisionMonitorState, 'collision_monitor_state', self._on_state, 10)
        except Exception:
            pass

    def _on_cmd(self, msg):
        self.samples.append((time.monotonic(), msg.linear.x, msg.angular.z))

    def _on_state(self, msg):
        self.states.append((time.monotonic(), str(msg)))


def main():
    rclpy.init()
    node = Probe()
    end = time.monotonic() + 14.0
    cmd = Twist()
    cmd.linear.x = 0.12
    print('Publishing 0.12 m/s on /cmd_vel_nav for 12s')
    print('>>> Hold hand ~20cm in FRONT of LiDAR now <<<')
    t0 = time.monotonic()
    while time.monotonic() < end:
        if time.monotonic() - t0 < 12.0:
            node.pub.publish(cmd)
        else:
            node.pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'cmd_vel samples: {len(node.samples)}')
    if node.samples:
        xs = [s[1] for s in node.samples]
        print(f'linear.x min={min(xs):.3f} max={max(xs):.3f} last={xs[-1]:.3f}')
        # show first/mid/last few
        for s in node.samples[:: max(1, len(node.samples)//8)]:
            print(f'  t={s[0]-t0:.1f}s  vx={s[1]:.3f}')
        zeros = sum(1 for x in xs if abs(x) < 0.01)
        print(f'near-zero samples: {zeros}/{len(xs)}')
    print(f'collision states: {len(node.states)}')
    for s in node.states[:5]:
        print(' ', s[1][:120])
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
