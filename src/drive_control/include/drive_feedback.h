#pragma once

#include <cmath>

#include <rover_moteus_common/motor_telem.h>
#include <rover_msgs/msg/drive_feedback.hpp>

inline void appendDriveFeedback(rover_msgs::msg::DriveFeedback& message,
                                const MotorTelem& telemetry,
                                double target_velocity_revs,
                                double wheel_circumference)
{
    message.valid_data.push_back(telemetry.connected);
    message.target_velocities.push_back(target_velocity_revs * wheel_circumference);
    message.actual_velocities.push_back(telemetry.velocity * wheel_circumference);
    message.actual_positions.push_back(telemetry.position * 2.0 * M_PI);
    message.torques.push_back(telemetry.torque);
    message.voltages.push_back(telemetry.voltage);
    message.q_currents.push_back(telemetry.q_current);
    message.powers.push_back(telemetry.power);
    message.temperatures.push_back(telemetry.temperature);
    message.modes.push_back(telemetry.mode);
    message.faults.push_back(telemetry.fault);
    message.limit_switches.push_back(telemetry.limit_switch);
}
