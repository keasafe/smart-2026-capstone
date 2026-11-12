#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

from moveit_msgs.msg import PlanningScene
from moveit_msgs.msg import PlanningSceneWorld

from rclpy.qos import QoSProfile
from std_msgs.msg import Header


class ObstaclePublisher(Node):

    def __init__(self):
        super().__init__("obstacle_publisher")

        qos = QoSProfile(depth=10)

        self.pub = self.create_publisher(
            PlanningScene,
            "/planning_scene",
            qos
        )

        self.timer = self.create_timer(1.0, self.publish_obstacle)

        self.sent = False

    def publish_obstacle(self):

        if self.sent:
            return

        collision_object = CollisionObject()

        collision_object.header.frame_id = "base_link"
        collision_object.id = "box_obstacle"

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX

        # 크기 [x, y, z] (미터)
        primitive.dimensions = [
            0.4, # x
            0.3,   # y
            0.7   # z
        ]

        pose = Pose()

        # 위치
        pose.position.x = 0.0
        pose.position.y = -0.155
        pose.position.z = 0.35

        pose.orientation.w = 1.0

        collision_object.primitives.append(primitive)
        collision_object.primitive_poses.append(pose)

        collision_object.operation = CollisionObject.ADD

        planning_scene = PlanningScene()

        planning_scene.world.collision_objects.append(
            collision_object
        )

        planning_scene.is_diff = True

        self.pub.publish(planning_scene)

        self.get_logger().info("Obstacle added")

        self.sent = True


def main(args=None):

    rclpy.init(args=args)

    node = ObstaclePublisher()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()