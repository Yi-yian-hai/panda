#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

def keep_indices(names):
    return [i for i, name in enumerate(names)
            if name.startswith(("left_", "right_"))]

def select_values(values, indices, expected_size):
    if len(values) != expected_size:
        return []
    return [values[i] for i in indices]

class JointStateFilter(Node):
    def __init__(self):
        super().__init__("robot2_robot3_joint_state_filter")
        self.publisher = self.create_publisher(
            JointState, "/robot2_robot3/joint_states",
            qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            JointState, "/joint_states",
            self.forward_state, qos_profile_sensor_data)

    def forward_state(self, message):
        indices = keep_indices(message.name)
        if not indices:
            return
        output = JointState()
        output.header = message.header
        output.name = [message.name[i] for i in indices]
        output.position = select_values(message.position, indices, len(message.name))
        output.velocity = select_values(message.velocity, indices, len(message.name))
        output.effort = select_values(message.effort, indices, len(message.name))
        self.publisher.publish(output)

def main(args=None):
    rclpy.init(args=args)
    node = JointStateFilter()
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
