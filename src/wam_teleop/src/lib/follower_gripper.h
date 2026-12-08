#pragma once

#include <gripper/robotiq/robotiq_gripper.h>

#include <chrono>
#include <memory>

#include "teleop_config_loader.h"

enum class GripperCommand { open = -1, idle = 0, close = 1 };

struct GripperFeedback {
    double position = 0.0;
    double velocity = 0.0;
    double torque = 0.0;
    double current_a = -1.0;
    int object_status = -1;
    int fault = -1;
    bool valid = false;
};

class FollowerGripper {
public:
    explicit FollowerGripper(const GripperConfig& config);
    GripperFeedback update(GripperCommand command);

    static std::unique_ptr<FollowerGripper> open(const GripperConfig& config);

private:
    void activateForCommand(double speed, double force);

    GripperConfig settings;
    gripper::robotiq::RobotiqGripper device;
    gripper::robotiq::GripperStatus status;
    GripperFeedback feedback;
    std::chrono::steady_clock::time_point last_sample;
    std::chrono::steady_clock::time_point activation_after;
    GripperCommand applied = GripperCommand::idle;
    bool blocked = false;
    bool activation_requested = false;
};
