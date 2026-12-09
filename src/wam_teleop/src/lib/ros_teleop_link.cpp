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

    rcl_interfaces::msg::ParameterDescriptor mode;
    mode.read_only = true;
    if (!leader && node->declare_parameter("policy_mode", false, mode)) {
        policy_publisher = node->create_publisher<PolicyState>("follower/policy/state", qos);
        policy_subscriber = node->create_subscription<PolicyTarget>(
            "follower/policy/target", qos, [this](const PolicyTarget& target) { receivePolicyTarget(target); });
        RCLCPP_INFO(node->get_logger(), "Follower policy mode enabled");
    } else {
        subscriber = node->create_subscription<ArmState>(
            leader ? "follower/state" : "leader/state", qos,
            [this](const ArmState& state) { receive(state); });
    }
    executor.add_node(node);

    mode.description = "Run publishing and subscription callbacks on separate threads";
    const bool split_transport = node->declare_parameter("split_transport", false, mode);
    RCLCPP_INFO(node->get_logger(), "Teleop transport mode: %s",
                split_transport ? "split send and receive workers" : "combined worker");

    send_thread = std::thread(&RosTeleopLink::runSender, this, !split_transport);
    if (split_transport) {
        try {
            receive_thread = std::thread(&RosTeleopLink::runReceiver, this);
        } catch (...) {
            requestStop();
            send_thread.join();
            throw;
        }
    }
}

RosTeleopLink::~RosTeleopLink() {
    requestStop();
    send_thread.join();
    if (receive_thread.joinable()) {
        receive_thread.join();
    }
}

void RosTeleopLink::requestStop() {
    {
        std::lock_guard<std::mutex> lock(send_mutex);
        stopping.store(true);
    }
    ready.notify_one();
}

void RosTeleopLink::send(const ArmState& state, const std::optional<Received>& peer, uint64_t policy_session) {
    {
        std::unique_lock<std::mutex> lock(send_mutex, std::try_to_lock);
        if (!lock.owns_lock()) {
            return;
        }
        pending = Outgoing{state, policy_session};
        if (peer) {
            pending->state.echoed_sample_time_ns = peer->state.sample_time_ns;
            pending->state.round_trip_sample_time_ns = peer->round_trip_sample_time_ns;
            pending->state.round_trip_ns = peer->round_trip_ns;
        }
    }
    ready.notify_one();
}

std::optional<PolicyTarget> RosTeleopLink::latestPolicyTarget(bool start) {
    std::unique_lock<std::mutex> lock(receive_mutex, std::try_to_lock);
    if (!lock.owns_lock()) {
        return std::nullopt;
    }
    return start ? policy_start : policy_target;
}

void RosTeleopLink::receivePolicyTarget(const PolicyTarget& target) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const auto now_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
    if (target.state_time_ns == 0 || target.state_time_ns > now_ns) {
        return;
    }
    std::lock_guard<std::mutex> lock(receive_mutex);
    auto& latest_target = target.session == 0 ? policy_start : policy_target;
    if (!latest_target || target.state_time_ns > latest_target->state_time_ns) {
        latest_target = target;
    }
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

void RosTeleopLink::runSender(bool spin_callbacks) {
    try {
        while (rclcpp::ok()) {
            std::optional<Outgoing> outgoing;
            {
                std::unique_lock<std::mutex> lock(send_mutex);
                ready.wait_for(lock, 2ms, [this] { return stopping.load() || pending.has_value(); });
                if (stopping.load()) {
                    return;
                }
                outgoing.swap(pending);
            }
            if (outgoing) {
                publisher->publish(outgoing->state);
                if (policy_publisher) {
                    PolicyState state;
                    state.sample_time_ns = outgoing->state.sample_time_ns;
                    state.session = outgoing->policy_session;
                    state.joint_position = outgoing->state.joint_position;
                    state.joint_velocity = outgoing->state.joint_velocity;
                    policy_publisher->publish(state);
                }
            }
            if (spin_callbacks) {
                executor.spin_some(1ms);
            }
        }
    } catch (const std::exception& error) {
        requestStop();
        RCLCPP_ERROR(node->get_logger(), "Teleop send worker stopped: %s", error.what());
    }
}

void RosTeleopLink::runReceiver() {
    try {
        while (rclcpp::ok() && !stopping.load()) {
            // Incoming work wakes the executor immediately. The timeout lets it check shutdown.
            executor.spin_once(2ms);
        }
    } catch (const std::exception& error) {
        requestStop();
        RCLCPP_ERROR(node->get_logger(), "Teleop receive worker stopped: %s", error.what());
    }
}
