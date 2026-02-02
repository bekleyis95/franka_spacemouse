import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import pyspacemouse
import numpy as np


class SpaceMousePublisher(Node):
    """
    A ROS2 Node that publishes 3D mouse input as Twist messages.

    This class initializes a ROS2 publisher to publish geometry_msgs/Twist messages
    based on the input from a 3D SpaceMouse device. It uses the pyspacemouse library
    to read the device state and publishes the corresponding linear and angular
    velocities at a fixed rate.
    """

    def __init__(self):
        super().__init__("spacemouse_publisher")
        self.get_logger().info("Initializing SpaceMouse publisher...")

        self.declare_parameter("operator_position_front", True)
        self._operator_position_front = (
            self.get_parameter("operator_position_front").get_parameter_value().bool_value
        )
        self.get_logger().info(f"Operator position front: {self._operator_position_front}")

        self.declare_parameter("device_path", "")
        self._device_path = self.get_parameter("device_path").get_parameter_value().string_value

        self.declare_parameter("transformation_matrix", list(np.eye(3).flatten()))
        r_param = self.get_parameter("transformation_matrix").get_parameter_value().double_array_value
        self._transformation_matrix = np.array(r_param).reshape(3, 3) if r_param else np.eye(3)

        self.declare_parameter("linear_scale", 0.6)
        self._linear_scale = self.get_parameter("linear_scale").get_parameter_value().double_value

        self.declare_parameter("angular_scale", 0.6)
        self._angular_scale = self.get_parameter("angular_scale").get_parameter_value().double_value

        self._twist_publisher = self.create_publisher(
            Twist, "franka_controller/raw/target_cartesian_velocity_percent", 10
        )
        self._gripper_width_publisher = self.create_publisher(
            Float32, "gripper_client/raw/target_gripper_width_percent", 10
        )
        self._timer = self.create_timer(0.01, self._timer_callback)
        self._device_open_success = pyspacemouse.open(
            dof_callback=None,
            # button_callback_arr=[
            #     pyspacemouse.ButtonCallback([0], self._button_callback),  # Button 1
            #     pyspacemouse.ButtonCallback([1], self._button_callback),  # Button 2
            # ],
            path=self._device_path,
        )
        self.target_gripper_width_percent_msg = Float32()
        self.target_gripper_width_percent_msg.data = 1.0

    def _timer_callback(self):
        if not self._device_open_success:
            return

        state = pyspacemouse.read()

        # linear = np.array([-float(state.y) * self._linear_scale, float(state.x) * self._linear_scale, float(state.z) * self._linear_scale])
        # angular = np.array([-float(state.roll) * self._angular_scale, float(state.pitch) * self._angular_scale, float(state.yaw) * self._angular_scale])

        linear = np.array([float(state.x) * self._linear_scale, float(state.y) * self._linear_scale, float(state.z) * self._linear_scale])
        angular = np.array([-float(state.pitch) * self._angular_scale, float(state.roll) * self._angular_scale, -float(state.yaw) * self._angular_scale])

        # if not self._operator_position_front:
        #     linear[0] *= -1
        #     linear[1] *= -1
        #     angular[0] *= -1
        #     angular[1] *= -1

        linear = np.dot(self._transformation_matrix, linear)
        angular = np.dot(self._transformation_matrix, angular)

        twist_msg = Twist()
        twist_msg.linear.x = float(linear[0])
        twist_msg.linear.y = float(linear[1])
        twist_msg.linear.z = float(linear[2])
        twist_msg.angular.x = float(angular[0])
        twist_msg.angular.y = float(angular[1])
        twist_msg.angular.z = float(angular[2])

        self._twist_publisher.publish(twist_msg)

        if state.buttons[0] == 1.0:
            print("Button 1 pressed")
            self.target_gripper_width_percent_msg.data = 0.0

        elif state.buttons[1] == 1.0:
            print("Button 2 pressed")
            self.target_gripper_width_percent_msg.data = 1.0

        self._gripper_width_publisher.publish(self.target_gripper_width_percent_msg)

    # def _button_callback(self, state, buttons, pressed_buttons):
    #     target_gripper_width_percent_msg = Float32()
    #     if 0 in pressed_buttons:
    #         print("Button 1 pressed")
    #         target_gripper_width_percent_msg.data = 0.0

    #     elif 1 in pressed_buttons:
    #         print("Button 2 pressed")
    #         target_gripper_width_percent_msg.data = 1.0

    #     self._gripper_width_publisher.publish(target_gripper_width_percent_msg)


def main(args=None):
    rclpy.init(args=args)
    spacemouse_publisher = SpaceMousePublisher()
    rclpy.spin(spacemouse_publisher)
    spacemouse_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
