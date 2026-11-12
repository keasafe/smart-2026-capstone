#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import time
import numpy as np

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    MotionPlanRequest,
)
from shape_msgs.msg import SolidPrimitive
from rclpy.action import ActionClient

from controller_manager_msgs.srv import SwitchController, ListControllers
from builtin_interfaces.msg import Duration as DurationMsg

from tf2_ros import Buffer, TransformListener


CTRL_LEFT = "left_arm_controller"
CTRL_RIGHT = "right_arm_controller"
CTRL_DUAL = "dual_arm_controller"


# ============================================================
# 리니어 이동 설정
# ============================================================
LINEAR_AXIS = "z"        # "x", "y", "z"
LINEAR_DIRECTION = "-"   # "+", "-"
LINEAR_DISTANCE = 0.10   # m

# fraction이 부족해도 가능한 거리까지만 실행할지 여부
ALLOW_PARTIAL_CARTESIAN = True

# 이 값보다 작으면 너무 짧아서 실행하지 않음
# 예: 0.05 = 전체 요청 거리의 5% 이상 계산되면 실행
MIN_CARTESIAN_FRACTION = 0.05
# ============================================================


def rpy_to_quaternion(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy

    return qx, qy, qz, qw


def quaternion_to_rotation_matrix(x, y, z, w):
    return np.array([
        [
            1.0 - 2.0 * y * y - 2.0 * z * z,
            2.0 * x * y - 2.0 * z * w,
            2.0 * x * z + 2.0 * y * w,
        ],
        [
            2.0 * x * y + 2.0 * z * w,
            1.0 - 2.0 * x * x - 2.0 * z * z,
            2.0 * y * z - 2.0 * x * w,
        ],
        [
            2.0 * x * z - 2.0 * y * w,
            2.0 * y * z + 2.0 * x * w,
            1.0 - 2.0 * x * x - 2.0 * y * y,
        ],
    ])


class GadianRRTPlanner(Node):
    def __init__(self):
        super().__init__("gadian_rrt_planner")

        self.base_frame = "base_link"

        self.last_group_name = None
        self.last_ee_link = None

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("MoveGroup 액션 서버 연결 대기 중...")
        while not self.move_group_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /move_action 준비 대기")
        self.get_logger().info("MoveGroup 액션 서버 연결됨.")

        self.cm_ns = "/controller_manager"
        self.cli_switch = self.create_client(
            SwitchController,
            f"{self.cm_ns}/switch_controller",
        )
        self.cli_list = self.create_client(
            ListControllers,
            f"{self.cm_ns}/list_controllers",
        )

        for cli, name in [
            (self.cli_switch, "switch_controller"),
            (self.cli_list, "list_controllers"),
        ]:
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f"{self.cm_ns}/{name} 서비스 대기 중...")

        self._wait_for_controllers(
            [CTRL_LEFT, CTRL_RIGHT, CTRL_DUAL],
            timeout_sec=12.0,
            poll=0.3,
        )

        self.left = {
            "group": "left_arm",
            "ee_link": "L_end_link",
            "controller": CTRL_LEFT,
        }

        self.right = {
            "group": "right_arm",
            "ee_link": "R_end_link",
            "controller": CTRL_RIGHT,
        }

        self.max_velocity_scaling_factor = 1.0
        self.max_acceleration_scaling_factor = 1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cartesian_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )

        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
        )

        self.get_logger().info("/compute_cartesian_path 서비스 대기 중...")
        while not self.cartesian_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("... /compute_cartesian_path 대기")

        self.get_logger().info("/execute_trajectory 액션 서버 대기 중...")
        while not self.execute_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /execute_trajectory 대기")

    def _list_controllers(self):
        req = ListControllers.Request()
        fut = self.cli_list.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result()

    def _known_controllers(self):
        res = self._list_controllers()
        if not res:
            return set()
        return {c.name for c in res.controller}

    def _is_active(self, name):
        res = self._list_controllers()
        if not res:
            return False

        for c in res.controller:
            if c.name == name:
                return c.state.lower() == "active"

        return False

    def _wait_for_controllers(self, names, timeout_sec=10.0, poll=0.2):
        deadline = time.time() + timeout_sec
        need = set(names)

        while time.time() < deadline:
            known = self._known_controllers()
            if need.issubset(known):
                self.get_logger().info(f"컨트롤러 확인 완료: {need}")
                return True
            time.sleep(poll)

        self.get_logger().warn(
            f"컨트롤러 로드 대기 시간 초과: 필요={need}, 현재={self._known_controllers()}"
        )
        return False

    def _to_duration(self, seconds):
        s = int(seconds)
        ns = int((seconds - s) * 1e9)
        return DurationMsg(sec=s, nanosec=ns)

    def _switch_controllers(
        self,
        activate_list=None,
        deactivate_list=None,
        timeout=3.0,
        strict=False,
    ):
        if activate_list is None:
            activate_list = []
        if deactivate_list is None:
            deactivate_list = []

        req = SwitchController.Request()
        req.activate_controllers = list(activate_list)
        req.deactivate_controllers = list(deactivate_list)

        try:
            req.strictness = (
                SwitchController.Request.STRICT
                if strict
                else SwitchController.Request.BEST_EFFORT
            )
        except Exception:
            req.strictness = 2 if strict else 1

        req.start_asap = True
        req.timeout = self._to_duration(float(timeout))

        fut = self.cli_switch.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        resp = fut.result()

        if resp is None:
            self.get_logger().warn("switch_controller 응답 없음")
            return False

        if hasattr(resp, "ok"):
            return bool(resp.ok)
        if hasattr(resp, "success"):
            return bool(resp.success)
        if hasattr(resp, "return_code"):
            return int(resp.return_code) == 0

        return True

    def _activate_controller_for_arm(self, choice):
        selected = choice["controller"]

        st_left = self._is_active(CTRL_LEFT)
        st_right = self._is_active(CTRL_RIGHT)
        st_dual = self._is_active(CTRL_DUAL)

        self.get_logger().info(
            f"[스위칭 전] left={st_left}, right={st_right}, dual={st_dual}"
        )

        activate = []
        deactivate = []

        if selected == CTRL_LEFT:
            if not st_left:
                activate.append(CTRL_LEFT)
            if st_right:
                deactivate.append(CTRL_RIGHT)
            if st_dual:
                deactivate.append(CTRL_DUAL)

        elif selected == CTRL_RIGHT:
            if not st_right:
                activate.append(CTRL_RIGHT)
            if st_left:
                deactivate.append(CTRL_LEFT)
            if st_dual:
                deactivate.append(CTRL_DUAL)

        else:
            self.get_logger().error(f"알 수 없는 컨트롤러 선택: {selected}")
            return False

        if not activate and not deactivate:
            self.get_logger().info(f"스위칭 불필요: {selected} 이미 단독 활성화 상태")
            return True

        self.get_logger().info(
            f"컨트롤러 스위칭 요청: activate={activate}, deactivate={deactivate}"
        )

        ok = self._switch_controllers(
            activate_list=activate,
            deactivate_list=deactivate,
            timeout=3.0,
            strict=False,
        )

        if not ok:
            self.get_logger().warn("컨트롤러 스위칭 실패: BEST_EFFORT 재시도")
            time.sleep(0.5)
            ok = self._switch_controllers(
                activate_list=activate,
                deactivate_list=deactivate,
                timeout=5.0,
                strict=False,
            )

        time.sleep(0.3)

        st_left = self._is_active(CTRL_LEFT)
        st_right = self._is_active(CTRL_RIGHT)
        st_dual = self._is_active(CTRL_DUAL)

        self.get_logger().info(
            f"[스위칭 후] left={st_left}, right={st_right}, dual={st_dual}"
        )

        if selected == CTRL_LEFT:
            return st_left and not st_right and not st_dual

        if selected == CTRL_RIGHT:
            return st_right and not st_left and not st_dual

        return False

    def choose_arm_by_x(self, target_xyz):
        x = float(target_xyz[0])

        if x >= 0.0:
            choice = self.left
        else:
            choice = self.right

        self.get_logger().info(
            f"x={x:.3f} → 선택={choice['group']}, controller={choice['controller']}"
        )

        return choice

    def _send_goal_pose(
        self,
        group_name,
        ee_link,
        px,
        py,
        pz,
        qx,
        qy,
        qz,
        qw,
        box_size=0.04,
        tol_r=0.1,
        tol_p=0.1,
        tol_yaw=0.1,
        plan_only=False,
    ):
        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = px
        pose.pose.position.y = py
        pose.pose.position.z = pz

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        goal = MoveGroup.Goal()
        req: MotionPlanRequest = goal.request

        req.group_name = group_name
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0

        req.max_velocity_scaling_factor = self.max_velocity_scaling_factor
        req.max_acceleration_scaling_factor = self.max_acceleration_scaling_factor

        req.start_state.is_diff = True

        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True

        constraints = Constraints()
        constraints.name = "goal_constraints"

        pos_c = PositionConstraint()
        pos_c.header.frame_id = self.base_frame
        pos_c.link_name = ee_link
        pos_c.target_point_offset.x = 0.0
        pos_c.target_point_offset.y = 0.0
        pos_c.target_point_offset.z = 0.0

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [box_size, box_size, box_size]

        pos_c.constraint_region.primitives = [box]
        pos_c.constraint_region.primitive_poses = [pose.pose]
        pos_c.weight = 1.0

        ori_c = OrientationConstraint()
        ori_c.header.frame_id = self.base_frame
        ori_c.link_name = ee_link
        ori_c.orientation = pose.pose.orientation
        ori_c.absolute_x_axis_tolerance = tol_r
        ori_c.absolute_y_axis_tolerance = tol_p
        ori_c.absolute_z_axis_tolerance = tol_yaw
        ori_c.weight = 1.0

        constraints.position_constraints.append(pos_c)
        constraints.orientation_constraints.append(ori_c)
        req.goal_constraints.append(constraints)

        self.get_logger().info(
            f"목표 전송: group={group_name}, link={ee_link}, "
            f"pos=({px:.3f}, {py:.3f}, {pz:.3f}), "
            f"tol=({tol_r:.3f}, {tol_p:.3f}, {tol_yaw:.3f})"
        )

        send_goal_fut = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_goal_fut)
        gh = send_goal_fut.result()

        if gh is None or not gh.accepted:
            self.get_logger().warn("경로계획 실패: 목표 미수락")
            return False

        result_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, result_fut)
        result_wrap = result_fut.result()

        if result_wrap is None:
            self.get_logger().warn("결과 수신 실패")
            return False

        error_code = result_wrap.result.error_code.val

        if error_code == 1:
            self.get_logger().info("IK 기반 목표 이동 성공")
            return True

        self.get_logger().warn(f"IK 기반 목표 이동 실패: error_code={error_code}")
        return False

    def lookup_current_pose(self, ee_link, timeout_sec=5.0):
        start_time = time.time()

        while rclpy.ok() and time.time() - start_time < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)

            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    ee_link,
                    rclpy.time.Time(),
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
                    f"TF 대기 중: {self.base_frame} -> {ee_link}, {e}"
                )

        self.get_logger().error("현재 EE pose 조회 실패")
        return None

    def make_task_axis_waypoints(
        self,
        start_pose,
        axis="z",
        direction="-",
        distance=0.10,
        steps=20,
    ):
        qx = start_pose.orientation.x
        qy = start_pose.orientation.y
        qz = start_pose.orientation.z
        qw = start_pose.orientation.w

        rot = quaternion_to_rotation_matrix(qx, qy, qz, qw)

        axis = axis.lower().strip()
        direction = direction.strip()

        if axis == "x":
            local_axis = rot[:, 0]
        elif axis == "y":
            local_axis = rot[:, 1]
        elif axis == "z":
            local_axis = rot[:, 2]
        else:
            self.get_logger().error("axis는 x, y, z 중 하나여야 합니다.")
            return []

        if direction == "+":
            sign = 1.0
        elif direction == "-":
            sign = -1.0
        else:
            self.get_logger().error("direction은 + 또는 - 여야 합니다.")
            return []

        start_pos = np.array([
            start_pose.position.x,
            start_pose.position.y,
            start_pose.position.z,
        ])

        end_pos = start_pos + local_axis * sign * float(distance)

        waypoints = []

        for i in range(1, steps + 1):
            ratio = i / steps
            p = start_pos + (end_pos - start_pos) * ratio

            pose = Pose()
            pose.position.x = float(p[0])
            pose.position.y = float(p[1])
            pose.position.z = float(p[2])

            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw

            waypoints.append(pose)

        self.get_logger().info(
            f"리니어 이동 요청: EE local {axis}{direction}, distance={distance:.3f} m"
        )
        self.get_logger().info(
            f"시작 위치: x={start_pos[0]:.4f}, y={start_pos[1]:.4f}, z={start_pos[2]:.4f}"
        )
        self.get_logger().info(
            f"요청 목표 위치: x={end_pos[0]:.4f}, y={end_pos[1]:.4f}, z={end_pos[2]:.4f}"
        )

        return waypoints

    def compute_cartesian_path(self, group_name, ee_link, waypoints):
        req = GetCartesianPath.Request()

        req.header.frame_id = self.base_frame
        req.header.stamp = self.get_clock().now().to_msg()

        req.group_name = group_name
        req.link_name = ee_link
        req.waypoints = waypoints

        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True

        self.get_logger().info("Cartesian path 계산 요청")

        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        res = future.result()

        if res is None:
            self.get_logger().error("Cartesian path 응답 없음")
            return None

        fraction = float(res.fraction)
        point_count = len(res.solution.joint_trajectory.points)

        self.get_logger().info(f"Cartesian path fraction = {fraction:.3f}")
        self.get_logger().info(f"Cartesian trajectory point 수 = {point_count}")

        if point_count == 0:
            self.get_logger().error("계산된 trajectory point가 없음. 실행하지 않음.")
            return None

        if fraction >= 0.95:
            self.get_logger().info("Cartesian path 충분히 계산됨. 전체 리니어 이동 실행")
            return res.solution

        if ALLOW_PARTIAL_CARTESIAN and fraction >= MIN_CARTESIAN_FRACTION:
            self.get_logger().warn(
                f"Cartesian path 일부만 계산됨. "
                f"요청 거리의 약 {fraction * 100.0:.1f}%까지만 실행"
            )
            return res.solution

        self.get_logger().error(
            f"Cartesian path 계산 비율이 너무 낮음. "
            f"fraction={fraction:.3f}, 실행하지 않음."
        )
        return None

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

        self.get_logger().error(f"Cartesian linear move 실행 실패 error_code={error_code}")
        return False

    def plan_and_execute(self, x, y, z):
        target_xyz = (x, y, z)
        choice = self.choose_arm_by_x(target_xyz)

        if not self._activate_controller_for_arm(choice):
            self.get_logger().error("선택된 팔 컨트롤러 활성화 실패")
            return False

        group_name = choice["group"]
        ee_link = choice["ee_link"]

        self.last_group_name = group_name
        self.last_ee_link = ee_link

        qx, qy, qz, qw = rpy_to_quaternion(
            -math.pi / 2,
            0.0,
            0.0,
        )

        return self._send_goal_pose(
            group_name,
            ee_link,
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
            box_size=0.01,
            tol_r=0.05,
            tol_p=0.05,
            tol_yaw=0.05,
            plan_only=False,
        )

    def linear_move(
        self,
        axis=LINEAR_AXIS,
        direction=LINEAR_DIRECTION,
        distance=LINEAR_DISTANCE,
    ):
        if self.last_group_name is None or self.last_ee_link is None:
            self.get_logger().error(
                "linear_move 실행 실패: 먼저 plan_and_execute가 성공해야 합니다."
            )
            return False

        start_pose = self.lookup_current_pose(self.last_ee_link)

        if start_pose is None:
            return False

        waypoints = self.make_task_axis_waypoints(
            start_pose=start_pose,
            axis=axis,
            direction=direction,
            distance=distance,
            steps=20,
        )

        if not waypoints:
            return False

        trajectory = self.compute_cartesian_path(
            group_name=self.last_group_name,
            ee_link=self.last_ee_link,
            waypoints=waypoints,
        )

        if trajectory is None:
            return False

        return self.execute_trajectory(trajectory)

    def move_direct(self, x, y, z):
        return self.plan_and_execute(x, y, z)


def main():
    rclpy.init()
    node = GadianRRTPlanner()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            try:
                x = float(input("목표 x 좌표 (m): ").strip())
                y = float(input("목표 y 좌표 (m): ").strip())
                z = float(input("목표 z 좌표 (m): ").strip())
            except ValueError:
                print("숫자를 입력하세요.")
                continue

            ok = node.plan_and_execute(x, y, z)

            if not ok:
                node.get_logger().warn("첫번째 IK 기반 이동 실패. 리니어 이동 생략")
                continue

            node.get_logger().info("첫번째 이동 완료. 1초 후 linear_move 실행")
            time.sleep(1.0)

            node.linear_move(
                axis=LINEAR_AXIS,
                direction=LINEAR_DIRECTION,
                distance=LINEAR_DISTANCE,
            )
            time.sleep(1.0)
            node.linear_move(
                axis="z",
                direction="+",
                distance=0.1,
            )
            time.sleep(1.0)
            node.linear_move(
                axis="x",
                direction="-",
                distance=0.15,
            )
            time.sleep(1.0)
            node.linear_move(
                axis="z",
                direction="-",
                distance=0.1,
            )
            time.sleep(1.0)
            node.linear_move(
                axis="y",
                direction="+",
                distance=0.04,
            )
            time.sleep(1.0)
            time.sleep(1.0)
            node.linear_move(
                axis="y",
                direction="-",
                distance=0.7,
            )
            time.sleep(1.0)
            

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()