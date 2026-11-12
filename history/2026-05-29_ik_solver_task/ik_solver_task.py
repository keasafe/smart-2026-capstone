#!/usr/bin/env python3

import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory

from tf2_ros import Buffer, TransformListener


def quaternion_to_rotation_matrix(x, y, z, w):
    return np.array([
        [
            1.0 - 2.0 * y * y - 2.0 * z * z,
            2.0 * x * y - 2.0 * z * w,
            2.0 * x * z + 2.0 * y * w
        ],
        [
            2.0 * x * y + 2.0 * z * w,
            1.0 - 2.0 * x * x - 2.0 * z * z,
            2.0 * y * z - 2.0 * x * w
        ],
        [
            2.0 * x * z - 2.0 * y * w,
            2.0 * y * z + 2.0 * x * w,
            1.0 - 2.0 * x * x - 2.0 * y * y
        ]
    ])


class TaskSpaceCartesianLinearMove(Node):

    def __init__(self):
        super().__init__("task_space_cartesian_linear_move")

        self.base_frame = "base_link"

        # 왼팔
        self.group_name = "left_arm"
        self.ee_link = "L_end_link"

        # 오른팔 쓰려면 위 2줄 대신 아래 사용
        # self.group_name = "right_arm"
        # self.ee_link = "R_end_link"

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cartesian_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path"
        )

        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory"
        )

        self.get_logger().info("/compute_cartesian_path 서비스 대기 중...")
        while not self.cartesian_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("... /compute_cartesian_path 대기")

        self.get_logger().info("/execute_trajectory 액션 서버 대기 중...")
        while not self.execute_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /execute_trajectory 대기")

        self.get_logger().info("MoveIt Cartesian 실행 준비 완료")

    def wait_tf_buffer(self, wait_sec=3.0):
        start_time = time.time()
        while rclpy.ok() and time.time() - start_time < wait_sec:
            rclpy.spin_once(self, timeout_sec=0.1)

    def lookup_current_pose(self, timeout_sec=5.0):
        start_time = time.time()

        while rclpy.ok() and time.time() - start_time < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)

            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    self.ee_link,
                    rclpy.time.Time()
                )

                t = tf.transform.translation
                r = tf.transform.rotation

                pose = Pose()
                pose.position.x = t.x
                pose.position.y = t.y
                pose.position.z = t.z

                pose.orientation.x = r.x
                pose.orientation.y = r.y
                pose.orientation.z = r.z
                pose.orientation.w = r.w

                return pose

            except Exception as e:
                self.get_logger().warn(
                    f"TF 대기 중: {self.base_frame} -> {self.ee_link}, {e}"
                )

        self.get_logger().error("현재 EE pose 조회 실패")
        return None

    def make_task_z_minus_waypoints(self, start_pose, distance=0.10, steps=20):
        qx = start_pose.orientation.x
        qy = start_pose.orientation.y
        qz = start_pose.orientation.z
        qw = start_pose.orientation.w

        rot = quaternion_to_rotation_matrix(qx, qy, qz, qw)

        # EE local z축
        local_z_axis = rot[:, 2]

        start_pos = np.array([
            start_pose.position.x,
            start_pose.position.y,
            start_pose.position.z
        ])

        end_pos = start_pos - local_z_axis * float(distance)

        waypoints = []

        for i in range(1, steps + 1):
            ratio = i / steps

            p = start_pos + (end_pos - start_pos) * ratio

            pose = Pose()
            pose.position.x = float(p[0])
            pose.position.y = float(p[1])
            pose.position.z = float(p[2])

            # 자세는 처음 자세 그대로 유지
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw

            waypoints.append(pose)

        self.get_logger().info(
            f"현재 위치: x={start_pos[0]:.4f}, y={start_pos[1]:.4f}, z={start_pos[2]:.4f}"
        )
        self.get_logger().info(
            f"목표 위치: x={end_pos[0]:.4f}, y={end_pos[1]:.4f}, z={end_pos[2]:.4f}"
        )
        self.get_logger().info(
            f"EE local z축: x={local_z_axis[0]:.4f}, y={local_z_axis[1]:.4f}, z={local_z_axis[2]:.4f}"
        )

        return waypoints

    def compute_cartesian_path(self, waypoints):
        req = GetCartesianPath.Request()

        req.header.frame_id = self.base_frame
        req.header.stamp = self.get_clock().now().to_msg()

        req.group_name = self.group_name
        req.link_name = self.ee_link

        req.waypoints = waypoints

        # waypoint 사이 최대 간격
        # 작을수록 더 직선에 가까움
        req.max_step = 0.005

        # 관절이 갑자기 튀는 경로 방지
        req.jump_threshold = 0.0

        req.avoid_collisions = True

        self.get_logger().info("Cartesian path 계산 요청")

        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        res = future.result()

        if res is None:
            self.get_logger().error("Cartesian path 응답 없음")
            return None

        self.get_logger().info(f"Cartesian path fraction = {res.fraction:.3f}")

        if res.fraction < 0.95:
            self.get_logger().error(
                "Cartesian path가 충분히 계산되지 않음. 실행하지 않음."
            )
            return None

        return res.solution

    def execute_trajectory(self, trajectory):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory

        self.get_logger().info("Cartesian trajectory 실행 요청")

        send_future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("ExecuteTrajectory goal 거절")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()

        if result is None:
            self.get_logger().error("ExecuteTrajectory 결과 없음")
            return False

        error_code = result.result.error_code.val

        if error_code == 1:
            self.get_logger().info("Cartesian linear move 실행 성공")
            return True

        self.get_logger().error(f"실행 실패 error_code={error_code}")
        return False

    def move_task_z_minus_linear(self, distance=0.10):
        start_pose = self.lookup_current_pose()

        if start_pose is None:
            return False

        waypoints = self.make_task_z_minus_waypoints(
            start_pose=start_pose,
            distance=distance,
            steps=20
        )

        trajectory = self.compute_cartesian_path(waypoints)

        if trajectory is None:
            return False

        return self.execute_trajectory(trajectory)


def main():
    rclpy.init()

    node = TaskSpaceCartesianLinearMove()

    try:
        node.wait_tf_buffer(wait_sec=3.0)

        # EE task 좌표계 기준 z축 -10cm linear move
        node.move_task_z_minus_linear(distance=0.10)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()