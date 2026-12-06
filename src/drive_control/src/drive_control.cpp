#include "drive_control.h"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <stdexcept>
#include <string>

DriveControlNode::DriveControlNode() : Node("drive_control_node") {

    RCLCPP_INFO(this->get_logger(), "DEBUG: Initializing Drive Control Node");

    rcl_interfaces::msg::ParameterDescriptor mapping_descriptor;
    mapping_descriptor.description = "Drive controller mapping (set at startup)";
    mapping_descriptor.read_only = true;
    const auto mapping = declare_parameter<std::string>("drive_mapping", "PS4_DRIVE", mapping_descriptor);
    if (mapping == "PS4_DRIVE") {
        game_controller = ArmControllerConfig::GameController::PS4_DRIVE;
    } else if (mapping == "PS4_JOY_LINUX") {
        game_controller = ArmControllerConfig::GameController::PS4_JOY_LINUX;
    } else if (mapping == "PS4_JOY_LINUX_ANDRES") {
        game_controller = ArmControllerConfig::GameController::PS4_JOY_LINUX_ANDRES;
    } else if (mapping == "SWITCH_PRO_CONTROLLER") {
        game_controller = ArmControllerConfig::GameController::SWITCH_PRO_CONTROLLER;
    } else if (mapping == "CYBORG_JOYSTICK") {
        game_controller = ArmControllerConfig::GameController::CYBORG_JOYSTICK;
    } else {
        RCLCPP_FATAL(get_logger(), "Unknown drive_mapping '%s'", mapping.c_str());
        throw std::invalid_argument("Unknown drive_mapping: " + mapping);
    }
    RCLCPP_INFO(get_logger(), "Drive mapping: %s", mapping.c_str());

    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "/joy", rclcpp::SensorDataQoS(),
    std::bind(&DriveControlNode::joyCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscribed to /joy topic");
}

void DriveControlNode::joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg) {
    std::size_t required_axes;
    std::size_t required_buttons;
    switch (game_controller) {
    case ArmControllerConfig::GameController::PS4_DRIVE:
        required_axes = ps4_index::axes::R2 + 1;
        required_buttons = ps4_index::buttons::X + 1;
        break;
    case ArmControllerConfig::GameController::PS4_JOY_LINUX:
    case ArmControllerConfig::GameController::PS4_JOY_LINUX_ANDRES:
        required_axes = ps4_index::axes::RIGHT_JOYSTICK_X + 1;
        required_buttons = ps4_index::buttons::X + 1;
        break;
    case ArmControllerConfig::GameController::SWITCH_PRO_CONTROLLER:
        required_axes = switch_index::axes::RIGHT_JOYSTICK_X + 1;
        required_buttons = switch_index::buttons::B + 1;
        break;
    case ArmControllerConfig::GameController::CYBORG_JOYSTICK:
        required_axes = cyborg_index::axes::JOYSTICK_Y + 1;
        required_buttons = cyborg_index::buttons::TRIGGER + 1;
        break;
    default:
        RCLCPP_ERROR(get_logger(), "Invalid drive controller mapping");
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
        return;
    }
    if (msg->axes.size() < required_axes || msg->buttons.size() < required_buttons) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
            "Joystick message has %zu axes and %zu buttons; mapping requires at least %zu and %zu",
            msg->axes.size(), msg->buttons.size(), required_axes, required_buttons);
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
        return;
    }

    // Map the raw joy message to standardized drive inputs for the selected controller
    ArmControllerConfig::DriveControlInput control_input = {};
    if (!ArmControllerConfig::process_joy_input(this->game_controller, msg, control_input)) {
        RCLCPP_ERROR(this->get_logger(), "Failure to parse gamepad input. Disregarding joy message");
        return;
    }

    geometry_msgs::msg::Twist twist_msg;
    float linear_speed = MAX_LINEAR_SPEED_MPS;
    float angular_speed = MAX_ANGULAR_SPEED_RADPS;
    if (control_input.turbo)
    {
        // Scale both so the turn radius stays constant at turbo speed
        linear_speed = linear_speed * TURBO_SPEED_MULTIPLIER;
        angular_speed = angular_speed * TURBO_SPEED_MULTIPLIER;
    }
    float linear = control_input.linear_forward - control_input.linear_backward;
    twist_msg.linear.x = linear * linear_speed * 1;
    twist_msg.angular.z = control_input.angular * angular_speed;

    cmd_vel_pub_->publish(twist_msg);
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DriveControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}