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

enum class PolicyArmResult {
    armed, disabled, already_armed, start_unavailable, invalid_feedback, outside_limits, away_from_start, moving
};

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
          mapping(config.sync_mapping), gripper(gripper), policy_config(config.policy),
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
    bool policyEnabled() const { return teleop.policyEnabled(); }

    bool tryLink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        if (policyEnabled() || !wamJPIn.valueDefined() || !teleop.latest()) {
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

    std::optional<jp_type> policyStartPosition() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        return policyStartAt(policyNow());
    }

    PolicyArmResult armPolicy() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        if (!policyEnabled() || isLinked()) {
            return PolicyArmResult::disabled;
        }
        if (policy_session) {
            return PolicyArmResult::already_armed;
        }
        const auto now = policyNow();
        const auto start = policyStartAt(now);
        if (!start) {
            return PolicyArmResult::start_unavailable;
        }
        if (!wamJPIn.valueDefined() || !wamJVIn.valueDefined()) {
            return PolicyArmResult::invalid_feedback;
        }
        const auto& joints = wamJPIn.getValue();
        const auto& velocity = wamJVIn.getValue();
        if (!joints.allFinite() || !velocity.allFinite()) {
            return PolicyArmResult::invalid_feedback;
        }
        if (!policyPositionAllowed(joints.data())) {
            return PolicyArmResult::outside_limits;
        }
        if ((joints - *start).cwiseAbs().maxCoeff() > 0.03) {
            return PolicyArmResult::away_from_start;
        }
        if (velocity.cwiseAbs().maxCoeff() > 0.05) {
            return PolicyArmResult::moving;
        }
        theirJp = joints;
        theirJPOutputValue->setData(&theirJp);
        policy_session = policy_command_time = policy_reference_time = now;
        return PolicyArmResult::armed;
    }

    bool disarmPolicy() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        if (!policy_session) {
            return false;
        }
        holdPolicyPosition(wamJPIn.getValue());
        return true;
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
        if (policy_session) {
            updatePolicyReference(jp, policyNow());
        }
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
        teleop.send(state, peer, policy_session);
    }

private:
    DISALLOW_COPY_AND_ASSIGN(Follower);

    static uint64_t policyNow() {
        const auto time = std::chrono::steady_clock::now().time_since_epoch();
        return std::chrono::duration_cast<std::chrono::nanoseconds>(time).count();
    }

    bool policyPositionAllowed(const double* position) const {
        for (size_t joint = 0; joint < DOF; ++joint) {
            if (!std::isfinite(position[joint]) || position[joint] < policy_config.min_joint_rad[joint] ||
                position[joint] > policy_config.max_joint_rad[joint]) {
                return false;
            }
        }
        return true;
    }

    uint64_t policyTimeoutNs() const { return static_cast<uint64_t>(policy_config.timeout_ms) * 1000000; }

    std::optional<jp_type> policyStartAt(uint64_t now) {
        if (!policyEnabled() || policy_session || isLinked()) {
            return std::nullopt;
        }
        const auto start = teleop.latestPolicyTarget(true);
        if (!start || start->state_time_ns > now || now - start->state_time_ns >= policyTimeoutNs() ||
            !policyPositionAllowed(start->joint_position.data())) {
            return std::nullopt;
        }
        jp_type joints;
        std::copy_n(start->joint_position.data(), DOF, joints.data());
        return joints;
    }

    void holdPolicyPosition(const jp_type& measured) {
        if (policyPositionAllowed(measured.data())) {
            theirJp = measured;
        }
        policy_session = 0;
    }

    void advancePolicyReference(uint64_t now) {
        const double dt = std::min(0.02, (now - policy_reference_time) * 1e-9);
        policy_reference_time = now;
        if (policy_command_time == policy_session) {
            return;
        }
        const double alpha = std::min(1.0, double(now - policy_segment_time) / policy_segment_duration);
        const jp_type reference = policy_segment_start + alpha * (policy_requested - policy_segment_start);
        const double limit = policy_config.max_speed_rad_s * dt;
        for (size_t joint = 0; joint < DOF; ++joint) {
            theirJp[joint] += std::clamp(reference[joint] - theirJp[joint], -limit, limit);
        }
    }

    void updatePolicyReference(const jp_type& measured, uint64_t now) {
        const auto timeout = policyTimeoutNs();
        if (!policyPositionAllowed(measured.data()) || now - policy_command_time >= timeout ||
            (theirJp - measured).cwiseAbs().maxCoeff() > policy_config.max_error_rad) {
            holdPolicyPosition(measured);
            return;
        }
        advancePolicyReference(now);
        const auto command = teleop.latestPolicyTarget(false);
        if (!command || command->session != policy_session || command->state_time_ns <= policy_command_time ||
            command->state_time_ns > now || now - command->state_time_ns >= timeout) {
            return;
        }
        if (!policyPositionAllowed(command->joint_position.data())) {
            holdPolicyPosition(measured);
            return;
        }
        jp_type target;
        std::copy_n(command->joint_position.data(), DOF, target.data());
        if ((target - measured).cwiseAbs().maxCoeff() > policy_config.max_error_rad) {
            holdPolicyPosition(measured);
            return;
        }
        policy_requested = target;
        policy_segment_start = theirJp;
        policy_segment_time = now;
        policy_segment_duration = command->state_time_ns - policy_command_time;
        policy_command_time = command->state_time_ns;
    }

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
    PolicyConfig policy_config;
    uint64_t policy_session = 0;
    uint64_t policy_command_time = 0;
    uint64_t policy_reference_time = 0;
    uint64_t policy_segment_time = 0;
    uint64_t policy_segment_duration = 0;
    jp_type policy_requested{0.0};
    jp_type policy_segment_start{0.0};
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
