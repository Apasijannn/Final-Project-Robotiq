"""Node explorer: baca /scan, jalankan state machine, kirim /cmd_vel (Pemilik: #5 Explorer Node).

Dipakai di Fase 1 (bersama SLAM Toolbox) supaya robot memetakan world sendiri.
Referensi awal: github.com/DaffaAufaAfif/TurtleBot (obstacle_avoider), dikembangkan
jadi state machine + wall following + recovery + safety layer + parameter.
"""
import signal

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from tb3_explorer.explorer_logic import Memory, Params, step
from tb3_explorer.lidar_perception import apply_safety, extract_sectors


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        defaults = Params()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.params = Params(**{
            name: self.get_parameter(name).value for name in vars(defaults)
        })

        self.mem = Memory(since=self._now())
        self.scan = None
        self.distance = 0.0  # perkiraan jarak tempuh (m), untuk statistik akhir

        # TurtleBot3 di Jazzy (bridge ros_gz) memakai TwistStamped, bukan Twist.
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/explorer/state', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.period = 0.1
        self.create_timer(self.period, self._loop)
        self.get_logger().info(f'Explorer siap. Parameter: {self.params}')

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_scan(self, msg):
        self.scan = msg

    def _loop(self):
        if self.scan is None:
            return  # belum ada data LiDAR, jangan gerak
        s = self.scan
        sec = extract_sectors(
            s.ranges, s.angle_min, s.angle_increment,
            range_max=s.range_max, range_min=s.range_min)

        prev_state = self.mem.state
        linear, angular = step(
            self.mem, self._now(), sec.front, sec.left, sec.right,
            self.params, rear=sec.rear)
        linear, angular = apply_safety(linear, angular, sec)

        if self.mem.state != prev_state:
            self.get_logger().info(
                f'{prev_state} -> {self.mem.state} '
                f'(depan={sec.front:.2f} kiri={sec.left:.2f} '
                f'kanan={sec.right:.2f} belakang={sec.rear:.2f})')

        self.distance += abs(linear) * self.period
        self._publish(linear, angular)
        self.state_pub.publish(String(data=self.mem.state))

    def _publish(self, linear, angular):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = float(linear)
        cmd.twist.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

    def stop(self):
        self._publish(0.0, 0.0)
        self.get_logger().info(
            f'Berhenti. Jarak tempuh: {self.distance:.1f} m, '
            f'recovery: {self.mem.recoveries}x')


def main(args=None):
    # Sinyal ditangani sendiri supaya kecepatan nol terkirim sebelum rclpy dimatikan.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    running = True

    def _request_stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    # Pakai timeout, bukan spin(): saat Ctrl+C di ros2 launch, Gazebo ikut mati dan
    # /clock berhenti, jadi spin() akan menunggu selamanya dan node menggantung.
    while running:
        executor.spin_once(timeout_sec=0.1)

    node.stop()
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
