#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class TaskPlannerNode(Node):
    def __init__(self):
        super().__init__('task_planner_node')

        self.tcp_sub = self.create_subscription(
            Float64MultiArray, '/tcp_pose', self._tcp_callback, 10
        )

        self.target_pub = self.create_publisher(
            Float64MultiArray, '/target_pose', 10
        )

        self.current_tcp = None

        self.get_logger().info("Task planner ready.")

        # ==================================================================
        # TEST: Move Z+10cm (debug only — uncomment to enable)
        # ==================================================================
        # self._test_move_z_10cm()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    #  PRODUCTION INTERFACE
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def send_target(self, x, y, z, rx, ry, rz):
        """
        Send Cartesian target [mm, deg] to motion_control_node.
        motion_control_node will use MoveIt2 KDL IK → ServoJ execution.
        """
        msg = Float64MultiArray(data=[x, y, z, rx, ry, rz])
        self.target_pub.publish(msg)
        self.get_logger().info(
            f"Target dispatched → X={x:.1f} Y={y:.1f} Z={z:.1f} "
            f"Rx={rx:.2f} Ry={ry:.2f} Rz={rz:.2f}"
        )

    def get_current_pose(self):
        """Return current TCP pose [x, y, z, rx, ry, rz] (mm, deg) or None."""
        return self.current_tcp

    def _tcp_callback(self, msg):
        self.current_tcp = list(msg.data)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    #  TEST CODE (debug only)
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def _test_move_z_10cm(self):
        self._test_done = False

        original_callback = self._tcp_callback

        def wrapper(msg):
            original_callback(msg)
            if self._test_done:
                return
            self._test_done = True

            tcp = list(msg.data)
            self.get_logger().info(f"[TEST] Current Z: {tcp[2]:.1f} mm")

            target = tcp.copy()
            target[2] += 100.0
            self.get_logger().info(f"[TEST] Moving to Z: {target[2]:.1f} mm")
            self.send_target(*target[:6])

        self.tcp_sub.destroy()
        self.tcp_sub = self.create_subscription(
            Float64MultiArray, '/tcp_pose', wrapper, 10
        )


def main(args=None):
    rclpy.init(args=args)
    node = TaskPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
