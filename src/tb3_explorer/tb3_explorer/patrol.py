"""Node patrol: kirim daftar waypoint ke Nav2 satu per satu (Pemilik: #8 Patrol Mission).

Dipakai di Fase 2 (peta dari Fase 1 + Nav2). Parameter (config/patrol.yaml):
  initial_pose : [x, y, yaw]          posisi awal robot di peta (= titik spawn)
  waypoints    : [x1, y1, yaw1, x2, y2, yaw2, ...]  (yaw dalam radian)
  names        : nama tiap waypoint, untuk log
  loops        : jumlah putaran patroli
  goal_timeout : detik maksimum per waypoint sebelum dibatalkan
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from tb3_explorer.patrol_utils import (
    parse_waypoints,
    validate_mission_params,
    yaw_to_quaternion_zw,
)


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    qz, qw = yaw_to_quaternion_zw(yaw)
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator(node_name='patrol')
    nav.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
    nav.declare_parameter('waypoints', [1.0, 0.0, 0.0])
    nav.declare_parameter('names', [''])
    nav.declare_parameter('loops', 1)
    nav.declare_parameter('goal_timeout', 60.0)

    (x0, y0, yaw0), loops, timeout = validate_mission_params(
        nav.get_parameter('initial_pose').value,
        nav.get_parameter('loops').value,
        nav.get_parameter('goal_timeout').value,
    )
    route = parse_waypoints(
        nav.get_parameter('waypoints').value,
        nav.get_parameter('names').value,
    )

    nav.setInitialPose(make_pose(nav, x0, y0, yaw0))
    nav.waitUntilNav2Active()  # tunggu AMCL + bt_navigator aktif

    results = {'sukses': 0, 'gagal': 0, 'batal': 0, 'ditolak': 0}
    try:
        for loop in range(1, loops + 1):
            for name, (x, y, yaw) in route:
                nav.info(f'[Putaran {loop}/{loops}] Menuju {name} ({x:.2f}, {y:.2f})')
                accepted = nav.goToPose(make_pose(nav, x, y, yaw))
                if not accepted:
                    results['ditolak'] += 1
                    nav.warn(f'{name}: goal ditolak Nav2, lanjut ke waypoint berikutnya')
                    continue

                start = nav.get_clock().now()
                canceled = False
                while not nav.isTaskComplete():  # isTaskComplete() ikut spin node
                    elapsed = (nav.get_clock().now() - start).nanoseconds / 1e9
                    if elapsed > timeout and not canceled:
                        nav.warn(f'{name}: lewat {timeout:.0f} s, dibatalkan')
                        nav.cancelTask()
                        canceled = True
                    feedback = nav.getFeedback()
                    if feedback is not None:
                        nav.debug(f'sisa jarak {feedback.distance_remaining:.2f} m')

                result = nav.getResult()
                if result == TaskResult.SUCCEEDED:
                    results['sukses'] += 1
                    nav.info(f'{name}: sampai')
                elif result == TaskResult.CANCELED:
                    results['batal'] += 1
                else:
                    results['gagal'] += 1
                    nav.warn(f'{name}: gagal, lanjut ke waypoint berikutnya')
    except KeyboardInterrupt:
        if rclpy.ok():
            nav.cancelTask()

    nav.info(f'Patroli selesai: {results}')
    nav.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
