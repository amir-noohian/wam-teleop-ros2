#pragma once

#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <thread>

#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/single_io.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include "follower_gripper.h"
#include "arm_state.h"
#include "teleop_config_loader.h"

template <size_t DOF>
class Follower : public barrett::systems::System {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

public:
    Input<jp_type> wamJPIn;
    Input<jv_type> wamJVIn;
    Input<boost::tuple<cp_type, Eigen::Quaterniond>> wamTPIn;
    Input<jt_type> dyngravcompTorqueIn;
    Input<jt_type> wamGravIn;
    Input<jt_type> wamDynIn;
    Input<jt_type> filteredEnvironmentTorqueIn;

    Output<jt_type> wamJTOutput;
    Output<jp_type> theirJPOutput;

    Follower(barrett::systems::ExecutionManager* em, FollowerGripper* gripper,
             const TeleopConfig& config, const std::string& sysName = "Follower")
        : System(sysName),
          wamJPIn(this), wamJVIn(this), wamTPIn(this), dyngravcompTorqueIn(this),
          wamGravIn(this), wamDynIn(this), filteredEnvironmentTorqueIn(this),
          wamJTOutput(this, &jtOutputValue), theirJPOutput(this, &theirJPOutputValue),
          mapping(config.sync_mapping), gripper(gripper),
          teleop(RosTeleopLink::Role::follower) {
        if (em != nullptr) {
            em->startManaging(*this);
        }
        if (gripper != nullptr) {
            io_running.store(true);
            io_thread = std::thread(&Follower::pollGripper, this);
        }
    }

    ~Follower() override {
        io_running.store(false);
        if (io_thread.joinable()) {
            io_thread.join();
        }
        this->mandatoryCleanUp();
    }

    bool inputsValid() override { return true; }
    bool isLinked() const { return linked.load(); }

    bool tryLink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        if (!wamJPIn.valueDefined() || !teleop.latest()) {
            return false;
        }
        theirJp = wamJPIn.getValue();
        theirJPOutputValue->setData(&theirJp);
        linked.store(true);
        return true;
    }

    void unlink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        stopFollowing();
    }

protected:
    void operate() override {
        const auto started = std::chrono::steady_clock::now();
        const auto& jp = wamJPIn.getValue();
        const auto& jv = wamJVIn.getValue();
        const auto& pose = wamTPIn.getValue();
        const auto& gravity = wamGravIn.getValue();
        const auto& dynamics = wamDynIn.getValue();

        const auto peer = teleop.latest();
        if (isLinked()) {
            if (!peer || (engaged.load() && !peer->state.linked)) {
                stopFollowing();
                std::cout << "Lost teleop link." << std::endl;
            } else if (peer->state.linked) {
                engaged.store(true);
                for (size_t joint = 0; joint < DOF; ++joint) {
                    theirJp[joint] = peer->state.joint_position[joint] * mapping.scales[joint] + mapping.offsets[joint];
                }
                theirJPOutputValue->setData(&theirJp);
                gripper_target.store(static_cast<GripperCommand>(peer->state.gripper_command));
            }
        }

        jt_type torque(0.0);
        jt_type filtered(0.0);
        if (dyngravcompTorqueIn.valueDefined()) {
            torque = dyngravcompTorqueIn.getValue();
        }
        if (filteredEnvironmentTorqueIn.valueDefined()) {
            filtered = filteredEnvironmentTorqueIn.getValue();
        }

        // Position tracking supplies joint feedback. Add dynamics beyond built-in gravity compensation.
        if (engaged.load()) {
            control = dynamics - gravity;
            control.template tail<3>().setZero();
        } else {
            control.setZero();
        }
        jtOutputValue->setData(&control);

        const auto& position = boost::get<0>(pose);
        const auto& orientation = boost::get<1>(pose);
        {
            std::unique_lock<std::mutex> lock(gripper_feedback_mutex, std::try_to_lock);
            if (lock.owns_lock()) {
                last_gripper_feedback = gripper_feedback;
            }
        }
        const auto& grip = last_gripper_feedback;
        auto state = packArmState<DOF>(jp.data(), jv.data(), torque.data(), torque.data(), filtered.data(),
                                        position.data(), orientation, isLinked(), started);
        state.gripper_command = static_cast<int8_t>(gripper_target.load());
        state.gripper_feedback_valid = grip.valid;
        state.gripper_position = grip.position;
        state.gripper_velocity = grip.velocity;
        state.gripper_torque = grip.torque;
        state.gripper_current_a = grip.current_a;
        state.gripper_object_status = grip.object_status;
        state.gripper_fault = grip.fault;
        teleop.send(state, peer);
    }

private:
    DISALLOW_COPY_AND_ASSIGN(Follower);

    void stopFollowing() {
        if (linked.exchange(false) && wamJPIn.valueDefined()) {
            theirJp = wamJPIn.getValue();
        }
        engaged.store(false);
        gripper_target.store(GripperCommand::idle);
    }

    void pollGripper() {
        GripperCommand last_command = GripperCommand::idle;
        GripperFeedback last_feedback{};
        while (io_running.load()) {
            const auto command = gripper_target.load();
            const auto state = gripper->update(command);
            if (command != GripperCommand::idle &&
                (command != last_command || state.valid != last_feedback.valid ||
                 state.fault != last_feedback.fault)) {
                std::cout << "Gripper: received "
                          << (command == GripperCommand::open ? "open" : "close");
                if (state.valid) {
                    std::cout << ", Robotiq fault " << state.fault << '\n';
                } else {
                    std::cout << ", Robotiq status unavailable\n";
                }
            }
            last_command = command;
            last_feedback = state;
            {
                std::lock_guard<std::mutex> lock(gripper_feedback_mutex);
                gripper_feedback = state;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        gripper->update(GripperCommand::idle);
    }

    typename Output<jt_type>::Value* jtOutputValue;
    typename Output<jp_type>::Value* theirJPOutputValue;
    jp_type theirJp{0.0};
    jt_type control{0.0};
    SyncMapping mapping;
    FollowerGripper* gripper;
    RosTeleopLink teleop;
    std::atomic<bool> linked{false};
    std::atomic<bool> engaged{false};
    std::atomic<bool> io_running{false};
    std::atomic<GripperCommand> gripper_target{GripperCommand::idle};
    std::mutex gripper_feedback_mutex;
    GripperFeedback gripper_feedback;
    GripperFeedback last_gripper_feedback;
    std::thread io_thread;
};
