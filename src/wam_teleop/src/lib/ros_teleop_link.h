#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <wam_teleop/msg/arm_state.hpp>
#include <wam_teleop/msg/policy_state.hpp>
#include <wam_teleop/msg/policy_target.hpp>

using ArmState = wam_teleop::msg::ArmState;
using PolicyState = wam_teleop::msg::PolicyState;
using PolicyTarget = wam_teleop::msg::PolicyTarget;

class RosRuntime {
public:
    RosRuntime(int argc, char** argv);
    ~RosRuntime();
};

class RosTeleopLink {
public:
    enum class Role { leader, follower };

    struct Received {
        ArmState state;
        std::chrono::steady_clock::time_point received_at;
        uint64_t round_trip_sample_time_ns = 0;
        uint64_t round_trip_ns = 0;
    };

    explicit RosTeleopLink(Role role);
    ~RosTeleopLink();

    // These methods only access local fixed-size snapshots from Barrett's control loop.
    void send(const ArmState& state, const std::optional<Received>& peer, uint64_t policy_session = 0);
    std::optional<Received> latest();
    bool policyEnabled() const { return static_cast<bool>(policy_publisher); }
    std::optional<PolicyTarget> latestPolicyTarget(bool start);

private:
    struct Outgoing {
        ArmState state;
        uint64_t policy_session;
    };

    void receive(const ArmState& state);
    void receivePolicyTarget(const PolicyTarget& target);
    void runSender(bool spin_callbacks);
    void runReceiver();
    void requestStop();

    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<ArmState>::SharedPtr publisher;
    rclcpp::Subscription<ArmState>::SharedPtr subscriber;
    rclcpp::Publisher<PolicyState>::SharedPtr policy_publisher;
    rclcpp::Subscription<PolicyTarget>::SharedPtr policy_subscriber;
    std::mutex receive_mutex;
    std::optional<Received> incoming;
    std::optional<Received> cached;
    std::optional<PolicyTarget> policy_start;
    std::optional<PolicyTarget> policy_target;
    // Accessed by the subscription callback. Keep the first arrival time when an echo repeats.
    uint64_t last_echoed_sample_time_ns = 0;
    uint64_t last_round_trip_ns = 0;
    std::mutex send_mutex;
    std::condition_variable ready;
    std::optional<Outgoing> pending;
    std::atomic<bool> stopping{false};
    std::thread send_thread;
    std::thread receive_thread;
};
