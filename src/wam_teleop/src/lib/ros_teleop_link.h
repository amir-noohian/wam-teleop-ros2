#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <wam_teleop/msg/arm_state.hpp>

using ArmState = wam_teleop::msg::ArmState;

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
    void send(const ArmState& state, const std::optional<Received>& peer);
    std::optional<Received> latest();

private:
    void receive(const ArmState& state);
    void run();

    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<ArmState>::SharedPtr publisher;
    rclcpp::Subscription<ArmState>::SharedPtr subscriber;
    std::mutex receive_mutex;
    std::optional<Received> incoming;
    std::optional<Received> cached;
    // Accessed by the ROS worker. Keep the first arrival time when an echo repeats.
    uint64_t last_echoed_sample_time_ns = 0;
    uint64_t last_round_trip_ns = 0;
    std::mutex send_mutex;
    std::condition_variable ready;
    std::optional<ArmState> pending;
    bool stopping = false;
    std::thread worker;
};
