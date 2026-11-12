#!/usr/bin/env python3
import math
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, TwistStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    MotionPlanRequest,
)
from shape_msgs.msg import SolidPrimitive

from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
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

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def clamp(value, low, high):
    return max(low, min(high, value))


class GadianPlanThenServo(Node):
    def __init__(self):
        super().__init__("gadian_plan_then_servo")

        self.base_frame = "base_link"
        self.left = {"group": "left_arm", "ee_link": "L_end_link"}
        self.right = {"group": "right_arm", "ee_link": "R_end_link"}

        self.servo_twist_topic = "/servo_node/delta_twist_cmds"

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        while not self.move_group_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("move_action 대기 중...")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.servo_twist_pub = self.create_publisher(TwistStamped, self.servo_twist_topic, 10)

        self.create_subscription(PoseStamped, "/vision/target_pose", self.target_cb, 10)

        self.target_pose = None

    def target_cb(self, msg):
        self.target_pose = msg

    def get_ee(self, link):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, link, rclpy.time.Time(), timeout=Duration(seconds=0.5))
            t = tf.transform.translation
            return t.x, t.y, t.z
        except Exception:
            return None

    def choose_arm(self, x):
        return self.left if x >= 0 else self.right

    def send_goal(self, group, link, x, y, z):
        qx, qy, qz, qw = rpy_to_quaternion(0, 0, 0)

        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group

        constraints = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = link

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.01, 0.01, 0.01]

        pc.constraint_region.primitives = [box]
        pc.constraint_region.primitive_poses = [pose.pose]

        oc = OrientationConstraint()
        oc.header.frame_id = self.base_frame
        oc.link_name = link
        oc.orientation = pose.pose.orientation

        constraints.position_constraints.append(pc)
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)

        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        gh = future.result()

        if not gh.accepted:
            return False

        result = gh.get_result_async()
        rclpy.spin_until_future_complete(self, result)

        return True

    def publish_twist(self, vx, vy, vz):
        msg = TwistStamped()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        self.servo_twist_pub.publish(msg)

    def servo(self, link):
        self.get_logger().info("Servo 시작")

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.target_pose is None:
                continue

            ee = self.get_ee(link)
            if ee is None:
                continue

            tx = self.target_pose.pose.position.x
            ty = self.target_pose.pose.position.y
            tz = self.target_pose.pose.position.z

            ex = tx - ee[0]
            ey = ty - ee[1]
            ez = tz - ee[2]

            err = math.sqrt(ex**2 + ey**2 + ez**2)

            if err < 0.01:
                self.publish_twist(0, 0, 0)
                self.get_logger().info("Servo 완료")
                return

            vx = clamp(1.2 * ex, -0.05, 0.05)
            vy = clamp(1.2 * ey, -0.05, 0.05)
            vz = clamp(1.0 * ez, -0.05, 0.05)

            self.publish_twist(vx, vy, vz)

    def run(self, x, y, z):
        arm = self.choose_arm(x)

        if not self.send_goal(arm["group"], arm["ee_link"], x, y, z):
            self.get_logger().error("플래닝 실패")
            return

        self.get_logger().info("플래닝 완료 → Servo 시작")
        self.servo(arm["ee_link"])


def main():
    rclpy.init()
    node = GadianPlanThenServo()

    try:
        while rclpy.ok():
            x = float(input("x: "))
            y = float(input("y: "))
            z = float(input("z: "))

            node.run(x, y, z)

    except KeyboardInterrupt:
        pass

    rclpy.shutdown()


if __name__ == "__main__":
    main()