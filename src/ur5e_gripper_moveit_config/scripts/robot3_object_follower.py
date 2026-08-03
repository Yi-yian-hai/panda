#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

ENTITY = "dg_mcb_outfeed_test"
TOOL_FRAME = "right_robotiq_85_base_link"

def compute_offset(tool_xyz, object_xyz):
    return tuple(obj - tool for tool, obj in zip(tool_xyz, object_xyz))

def apply_offset(tool_xyz, offset):
    return tuple(tool + delta for tool, delta in zip(tool_xyz, offset))

class Robot3ObjectFollower(Node):
    def __init__(self):
        super().__init__("robot3_object_follower")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.get_client = self.create_client(GetEntityState, "/get_entity_state")
        self.set_client = self.create_client(SetEntityState, "/set_entity_state")

        self.locked = False
        self.offset = (0.0, 0.0, 0.0)
        self.object_pose = None
        self.get_future = None
        self.set_future = None

        self.create_service(
            Trigger, "/production_line/lock_robot3_mcb", self.lock_callback)
        self.create_service(
            Trigger, "/production_line/unlock_robot3_mcb", self.unlock_callback)
        self.create_timer(1.0 / 30.0, self.update)

    def tool_position(self):
        transform = self.tf_buffer.lookup_transform(
            "world", TOOL_FRAME, Time())
        translation = transform.transform.translation
        return (translation.x, translation.y, translation.z)

    def lock_callback(self, request, response):
        del request
        if self.object_pose is None:
            response.success = False
            response.message = "MCB pose unavailable"
            return response
        try:
            tool_xyz = self.tool_position()
        except Exception as error:
            response.success = False
            response.message = str(error)
            return response

        object_xyz = (
            self.object_pose.position.x,
            self.object_pose.position.y,
            self.object_pose.position.z)
        self.offset = compute_offset(tool_xyz, object_xyz)
        self.locked = True
        response.success = True
        response.message = "Robot3 MCB locked"
        return response

    def unlock_callback(self, request, response):
        del request
        self.locked = False
        response.success = True
        response.message = "Robot3 MCB unlocked"
        return response

    def update(self):
        if self.get_future is not None and self.get_future.done():
            try:
                result = self.get_future.result()
                if result.success:
                    self.object_pose = result.state.pose
            except Exception:
                pass
            self.get_future = None

        if self.get_future is None and self.get_client.service_is_ready():
            request = GetEntityState.Request()
            request.name = ENTITY
            request.reference_frame = "world"
            self.get_future = self.get_client.call_async(request)

        if self.set_future is not None:
            if not self.set_future.done():
                return
            self.set_future = None

        if not self.locked or self.object_pose is None:
            return

        if not self.set_client.service_is_ready():
            return

        try:
            target = apply_offset(self.tool_position(), self.offset)
        except Exception:
            return

        state = EntityState()
        state.name = ENTITY
        state.reference_frame = "world"
        state.pose.position.x = target[0]
        state.pose.position.y = target[1]
        state.pose.position.z = target[2]
        state.pose.orientation = self.object_pose.orientation

        request = SetEntityState.Request()
        request.state = state
        self.set_future = self.set_client.call_async(request)

def main():
    rclpy.init()
    node = Robot3ObjectFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
