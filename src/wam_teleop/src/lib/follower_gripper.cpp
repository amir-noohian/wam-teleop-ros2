#include "follower_gripper.h"

#include <stdexcept>

using gripper::robotiq::RobotiqGripper;

FollowerGripper::FollowerGripper(const GripperConfig& config) : settings(config) {
    if (!device.connect(config.device, config.baud, config.slave_id)) {
        throw std::runtime_error("could not open Robotiq serial device " + config.device);
    }
}

GripperFeedback FollowerGripper::update(GripperCommand command) {
    if (command == GripperCommand::idle) {
        blocked = false;
        activation_requested = false;
        activation_after = {};
    }

    const double speed = settings.speed / 255.0;
    const double force = settings.force / 255.0;
    if (command == GripperCommand::idle || blocked) {
        if (applied != GripperCommand::idle && device.stop()) {
            applied = GripperCommand::idle;
        }
    } else if (status.valid) {
        if (status.ready && status.activated && status.fault_code == 0) {
            if (applied != command) {
                const int position = command == GripperCommand::open ?
                    settings.open_position : settings.close_position;
                applied = command;
                blocked = !device.setWidth(RobotiqGripper::widthFromRaw(position), speed, force);
            }
        } else if (!activation_requested && (status.fault_code == 0 || status.fault_code == 7)) {
            activateForCommand(speed, force);
        }
    }

    const auto previous = feedback;
    feedback = {};
    status = device.getStatus();
    if (!status.valid) {
        blocked = command != GripperCommand::idle;
        return feedback;
    }

    const auto now = std::chrono::steady_clock::now();
    feedback.object_status = status.object_status;
    feedback.fault = status.fault_code;
    feedback.position = status.actual_position / 255.0;
    feedback.current_a = status.motor_current * 0.01;
    if (previous.valid) {
        const double dt = std::chrono::duration<double>(now - last_sample).count();
        feedback.velocity = (feedback.position - previous.position) / dt;
    }
    last_sample = now;
    feedback.valid = true;
    if (status.fault_code >= 0x0a && command != GripperCommand::idle) {
        blocked = true;
    }
    return feedback;
}

void FollowerGripper::activateForCommand(double speed, double force) {
    const auto now = std::chrono::steady_clock::now();
    if (status.activated) {
        if (activation_after == std::chrono::steady_clock::time_point{}) {
            // A power cycle can leave rACT high while the gripper is not ready.
            blocked = !device.reset();
            if (!blocked) {
                applied = GripperCommand::idle;
                activation_after = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            }
        }
    } else if (now >= activation_after) {
        activation_requested = true;
        blocked = !device.requestActivation(speed, force);
    }
}

std::unique_ptr<FollowerGripper> FollowerGripper::open(const GripperConfig& config) {
    return config.usable ? std::make_unique<FollowerGripper>(config) : nullptr;
}
