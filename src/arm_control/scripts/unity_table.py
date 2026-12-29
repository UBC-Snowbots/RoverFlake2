#!/usr/bin/env python3
# Tells MoveIt about the table in the Unity ArmScene, so it plans around it.
# Numbers are from ArmScene.unity (table "Cube (2)", arm "dev_arm"), relative to the arm base link_0.
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

SIZE = [1.50, 1.55, 0.10]  # m: forward, sideways, thick
CENTRE = [0.559, 0.091, -0.095]  # m: top surface is 4.5 cm below link_0


def main():
    rclpy.init()
    node = rclpy.create_node("unity_table")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    client.wait_for_service()

    table = CollisionObject(id="table", operation=CollisionObject.ADD)
    table.header.frame_id = "link_0"
    table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=SIZE)]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = CENTRE
    pose.orientation.w = 1.0
    table.primitive_poses = [pose]

    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [table]
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future)
    node.get_logger().info("table added: %s" % future.result().success)


if __name__ == "__main__":
    main()
