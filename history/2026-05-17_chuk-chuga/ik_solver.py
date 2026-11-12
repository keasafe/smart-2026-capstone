#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, MotionPlanRequest
from shape_msgs.msg import SolidPrimitive
from rclpy.action import ActionClient

from controller_manager_msgs.srv import SwitchController, ListControllers
from builtin_interfaces.msg import Duration as DurationMsg


CTRL_LEFT = "left_arm_controller"
CTRL_RIGHT = "right_arm_controller"
CTRL_DUAL = "dual_arm_controller"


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


class GadianRRTPlanner(Node):
    def __init__(self):
        super().__init__("gadian_rrt_planner")

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("MoveGroup 액션 서버 연결 대기 중...")
        while not self.move_group_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /move_action 준비 대기")
        self.get_logger().info("MoveGroup 액션 서버 연결됨.")

        self.cm_ns = "/controller_manager"
        self.cli_switch = self.create_client(
            SwitchController,
            f"{self.cm_ns}/switch_controller"
        )
        self.cli_list = self.create_client(
            ListControllers,
            f"{self.cm_ns}/list_controllers"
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

        self.base_frame = "base_link"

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
        box_size=0.01,
        tol_r=0.08,
        tol_p=0.08,
        tol_yaw=math.pi,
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

        # 그리퍼 앞쪽면이 수직인 상태를 유지
        # roll/pitch는 강하게 제한, yaw는 자유롭게 허용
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
            if plan_only:
                self.get_logger().info("플래닝 성공")
            else:
                self.get_logger().info("플래닝 및 실행 성공")
            return True

        self.get_logger().warn(f"플래닝/실행 실패: error_code={error_code}")
        return False

    def plan_and_execute(self, x, y, z):
        target_xyz = (x, y, z)
        choice = self.choose_arm_by_x(target_xyz)

        if not self._activate_controller_for_arm(choice):
            self.get_logger().error("선택된 팔 컨트롤러 활성화 실패")
            return False

        group_name = choice["group"]
        ee_link = choice["ee_link"]

        # 그리퍼 앞쪽면이 수직인 자세
        qx, qy, qz, qw = rpy_to_quaternion(
            0.0,
            0.0,
            0.0
        )

        ok1 = self._send_goal_pose(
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
            tol_r=0.1,
            tol_p=0.1,
            tol_yaw=0.5,
            plan_only=False,
        )

        if not ok1:
            return False

        # ------------------------------------------------------------
        # 2번째 이동 주석 처리
        # 지금은 목표 좌표까지 한 번에 이동하는 것만 사용
        # ------------------------------------------------------------
        #
        # tf = self.lookup_ee_transform(ee_link, timeout_sec=1.0)
        # if tf is None:
        #     self.get_logger().warn("EE TF 조회 실패 → 2차 이동 생략")
        #     return True
        #
        # t = tf.transform.translation
        # r = tf.transform.rotation
        #
        # step = 0.08
        # nx = t.x + step
        # ny = t.y
        # nz = t.z
        #
        # ok2 = self._send_goal_pose(
        #     group_name,
        #     ee_link,
        #     nx,
        #     ny,
        #     nz,
        #     r.x,
        #     r.y,
        #     r.z,
        #     r.w,
        #     box_size=0.01,
        #     tol_r=0.08,
        #     tol_p=0.08,
        #     tol_yaw=math.pi,
        #     plan_only=False,
        # )
        #
        # return ok2

        return True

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

            node.plan_and_execute(x, y, z)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()