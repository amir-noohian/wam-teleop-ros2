#include "ros_teleop_link.h"

#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

RosRuntime::RosRuntime(int argc, char** argv) {
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
}

RosRuntime::~RosRuntime() {
    rclcpp::shutdown();
}

RosTeleopLink::RosTeleopLink(Role role)
    : node(rclcpp::Node::make_shared(role == Role::leader ? "leader" : "follower", "/wam")) {
    const bool leader = role == Role::leader;
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    publisher = node->create_publisher<ArmState>(leader ? "leader/state" : "follower/state", qos);
    subscriber = node->create_subscription<ArmState>(
        leader ? "follower/state" : "leader/state", qos,
        [this](const ArmState& state) { receive(state); });
    executor.add_node(node);
    worker = std::thread(&RosTeleopLink::run, this);
}

RosTeleopLink::~RosTeleopLink() {
    {
        std::lock_guard<std::mutex> lock(send_mutex);
        stopping = true;
    }
    ready.notify_one();
    worker.join();
}

void RosTeleopLink::send(const ArmState& state, const std::optional<Received>& peer) {
    {
        std::unique_lock<std::mutex> lock(send_mutex, std::try_to_lock);
        if (!lock.owns_lock()) {
            return;
        }
        pending = state;
        if (peer) {
            pending->echoed_sample_time_ns = peer->state.sample_time_ns;
            pending->round_trip_sample_time_ns = peer->round_trip_sample_time_ns;
            pending->round_trip_ns = peer->round_trip_ns;
        }
    }
    ready.notify_one();
}

std::optional<RosTeleopLink::Received> RosTeleopLink::latest() {
    {
        std::unique_lock<std::mutex> lock(receive_mutex, std::try_to_lock);
        if (lock.owns_lock() && incoming) {
            cached.swap(incoming);
            incoming.reset();
        }
    }
    if (cached && std::chrono::steady_clock::now() - cached->received_at <= 20ms) {
        return cached;
    }
    return std::nullopt;
}

void RosTeleopLink::receive(const ArmState& state) {
    const auto received_at = std::chrono::steady_clock::now();
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(state.joint_position.begin(), state.joint_position.end(), finite) ||
        state.gripper_command < -1 || state.gripper_command > 1) {
        return;
    }
    Received received{state, received_at};
    const auto received_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(received_at.time_since_epoch()).count());
    const auto echoed_ns = state.echoed_sample_time_ns;
    if (echoed_ns > last_echoed_sample_time_ns && echoed_ns < received_ns) {
        last_echoed_sample_time_ns = echoed_ns;
        last_round_trip_ns = received_ns - echoed_ns;
    }
    if (echoed_ns != 0 && echoed_ns == last_echoed_sample_time_ns) {
        received.round_trip_sample_time_ns = echoed_ns;
        received.round_trip_ns = last_round_trip_ns;
    }
    std::lock_guard<std::mutex> lock(receive_mutex);
    incoming = received;
}

void RosTeleopLink::run() {
    try {
        while (rclcpp::ok()) {
            std::optional<ArmState> outgoing;
            {
                std::unique_lock<std::mutex> lock(send_mutex);
                ready.wait_for(lock, 2ms, [this] { return stopping || pending.has_value(); });
                if (stopping) {
                    return;
                }
                outgoing.swap(pending);
            }
            if (outgoing) {
                publisher->publish(*outgoing);
            }
            executor.spin_some(1ms);
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "Teleop transport stopped: %s", error.what());
    }
}
