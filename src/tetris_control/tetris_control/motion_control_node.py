#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, Quaternion
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Header

from .fairino import Robot


def _rpy_to_quaternion(r, p, y):
    cr = math.cos(r * 0.5)
    sr = math.sin(r * 0.5)
    cp = math.cos(p * 0.5)
    sp = math.sin(p * 0.5)
    cy = math.cos(y * 0.5)
    sy = math.sin(y * 0.5)
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


class MotionControlNode(Node):
    def __init__(self):
        super().__init__('motion_control_node')
        self.get_logger().info("Connecting to FR5 robot (192.168.58.2)...")

        self.robot = Robot.RPC('192.168.58.2')
        self.robot.RobotEnable(1)
        self.robot.Mode(0)
        self.get_logger().info("Robot enabled in auto mode")

        self._cb_group = ReentrantCallbackGroup()

        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/fairino5_controller/follow_joint_trajectory',
            self._execute_trajectory,
            callback_group=self._cb_group,
        )

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.tcp_pub = self.create_publisher(Float64MultiArray, '/tcp_pose', 10)

        self.target_sub = self.create_subscription(
            Float64MultiArray,
            '/target_pose',
            self._on_target_pose,
            10,
        )

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')

        self.timer = self.create_timer(0.05, self._publish_state)
        self.get_logger().info("Motion control node ready (MoveIt2 IK).")

    def _publish_state(self):
        err, actual_deg = self.robot.GetActualJointPosDegree()
        if err == 0 and actual_deg:
            jmsg = JointState()
            jmsg.header = Header()
            jmsg.header.stamp = self.get_clock().now().to_msg()
            jmsg.name = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
            jmsg.position = [math.radians(p) for p in actual_deg]
            self.joint_pub.publish(jmsg)

        err, tcp = self.robot.GetActualTCPPose()
        if err == 0 and tcp:
            self.tcp_pub.publish(Float64MultiArray(data=list(tcp)))

    def _on_target_pose(self, msg):
        target = list(msg.data)
        if len(target) < 6:
            self.get_logger().error(f"Invalid target pose: {target}")
            return

        self.get_logger().info(
            f"Received Cartesian target: "
            f"X={target[0]:.1f} Y={target[1]:.1f} Z={target[2]:.1f} "
            f"Rx={target[3]:.2f} Ry={target[4]:.2f} Rz={target[5]:.2f}"
        )

        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("MoveIt2 /compute_ik not available")
            return

        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = "base_link"
        pose_stamped.pose.position.x = target[0] / 1000.0
        pose_stamped.pose.position.y = target[1] / 1000.0
        pose_stamped.pose.position.z = target[2] / 1000.0
        pose_stamped.pose.orientation = _rpy_to_quaternion(
            math.radians(target[3]),
            math.radians(target[4]),
            math.radians(target[5]),
        )

        request = GetPositionIK.Request()
        request.ik_request.group_name = "fairino5_v6_group"
        request.ik_request.ik_link_name = "wrist3_link"
        request.ik_request.pose_stamped = pose_stamped
        request.ik_request.timeout.sec = 1
        request.ik_request.avoid_collisions = True

        self.get_logger().info("Requesting MoveIt2 IK (KDL)...")

        future = self.ik_client.call_async(request)
        future.add_done_callback(
            lambda f, t=target: self._on_ik_response(f, t)
        )

    def _on_ik_response(self, future, target):
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f"IK service call failed: {e}")
            return

        if response.error_code.val != 1:
            self.get_logger().error(
                f"MoveIt2 IK failed (code {response.error_code.val})"
            )
            return

        joints_rad = list(response.solution.joint_state.position[:6])
        joints_deg = [math.degrees(j) for j in joints_rad]

        self.get_logger().info(
            f"IK solution [deg]: "
            + ", ".join(f"j{i+1}={joints_deg[i]:.1f}" for i in range(6))
        )

        err = self.robot.ServoJ(
            joint_pos=joints_deg,
            axisPos=[0.0] * 6,
            acc=30.0,
            vel=20.0,
        )
        if err != 0:
            self.get_logger().error(f"ServoJ failed (code {err})")
        else:
            self.get_logger().info("Motion dispatched via MoveIt2 plan.")

    def _execute_trajectory(self, goal_handle):
        self.get_logger().info("Received FollowJointTrajectory goal.")
        points = goal_handle.request.trajectory.points
        result = FollowJointTrajectory.Result()
        start_time = time.time()

        try:
            for point in points:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.robot.StopMotion()
                    return result

                target_deg = [math.degrees(p) for p in point.positions]

                err = self.robot.ServoJ(
                    joint_pos=target_deg,
                    axisPos=[0.0] * 6,
                    acc=30.0,
                    vel=20.0,
                )
                if err != 0:
                    raise RuntimeError(f"ServoJ returned error code {err}")

                target_time = (
                    point.time_from_start.sec
                    + point.time_from_start.nanosec * 1e-9
                )
                remain = target_time - (time.time() - start_time)
                if remain > 0.001:
                    time.sleep(min(remain, 0.02))
                    rclpy.spin_once(self, timeout_sec=0.001)

            goal_handle.succeed()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL

        except Exception as e:
            self.get_logger().error(f"Trajectory execution failed: {e}")
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED

        return result


def main(args=None):
    rclpy.init(args=args)
    node = MotionControlNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
