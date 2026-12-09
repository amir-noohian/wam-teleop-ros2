#include <cmath>
#include <stdexcept>

#include <barrett/systems.h>

#include "leader.h"
#include "follower.h"

using namespace barrett::systems;
using namespace std::chrono_literals;

// The WAM inputs and joint references use the same Systems connections as the arm programs.
BARRETT_UNITS_TEMPLATE_TYPEDEFS(7);

class JointReference : public System {
public:
    Input<jp_type> input{this};
    jp_type position{0.0};

    ~JointReference() override { mandatoryCleanUp(); }

protected:
    void operate() override { position = input.getValue(); }
};

struct SimulatedArm {
    using Pose = boost::tuple<cp_type, Eigen::Quaterniond>;
    ManualExecutionManager controller{0.002};
    ExposedOutput<jp_type> position;
    ExposedOutput<jv_type> velocity{jv_type(0.0)};
    ExposedOutput<jt_type> torque{jt_type(0.0)};
    ExposedOutput<Pose> pose{Pose(cp_type(0.0), Eigen::Quaterniond::Identity())};
    JointReference reference;

    explicit SimulatedArm(double second_joint) : position(jp_type(0.0)) {
        jp_type q(0.0);
        q[1] = second_joint;
        position.setValue(q);
    }

    template<typename Arm>
    void connectInputs(Arm& arm) {
        connect(position.output, arm.wamJPIn);
        connect(velocity.output, arm.wamJVIn);
        connect(pose.output, arm.wamTPIn);
        connect(torque.output, arm.dyngravcompTorqueIn);
        connect(torque.output, arm.wamGravIn);
        connect(torque.output, arm.wamDynIn);
    }

    void track(System::Output<jp_type>& output) {
        connect(output, reference.input);
        controller.startManaging(reference);
    }
};

bool near(double measured, double expected) {
    return std::abs(measured - expected) < 1e-6;
}

template<typename Predicate, typename Tick>
void waitFor(Predicate predicate, Tick tick, const char* error) {
    const auto deadline = std::chrono::steady_clock::now() + 4s;
    while (std::chrono::steady_clock::now() < deadline) {
        tick();
        if (predicate()) return;
    }
    throw std::runtime_error(error);
}

void testPolicy(SimulatedArm& slax, Follower<7>& follower) {
    auto node = rclcpp::Node::make_shared("policy_test");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    auto publisher = node->create_publisher<PolicyTarget>("/wam/follower/policy/target", qos);
    PolicyState state;
    auto subscription = node->create_subscription<PolicyState>(
        "/wam/follower/policy/state", qos, [&](const PolicyState& received) { state = received; });

    const auto tick = [&] {
        slax.controller.runExecutionCycle();
        std::this_thread::sleep_for(2ms);
        executor.spin_some();
    };
    const auto send = [&](uint64_t session, double joint) {
        PolicyTarget target;
        target.session = session;
        target.state_time_ns = state.sample_time_ns;
        target.joint_position[1] = joint;
        publisher->publish(target);
        tick();
    };

    waitFor([&] { return state.sample_time_ns > 0; }, tick, "No follower policy state");
    if (state.session != 0 || follower.tryLink() || follower.armPolicy() != PolicyArmResult::start_unavailable) {
        throw std::runtime_error("Policy mode accepted tracking without a valid start pose");
    }
    waitFor([&] { return follower.policyStartPosition().has_value(); },
        [&] { send(0, 0.40); }, "No advertised start pose reached the follower");
    jp_type joints(0.0);
    joints[1] = 0.425;
    slax.position.setValue(joints);
    tick();
    if (follower.armPolicy() != PolicyArmResult::away_from_start) {
        throw std::runtime_error("Follower ignored the configured start position tolerance");
    }
    joints[1] = 0.40;
    slax.position.setValue(joints);
    slax.velocity.setValue(jv_type(0.04));
    tick();
    if (follower.armPolicy() != PolicyArmResult::moving) {
        throw std::runtime_error("Follower ignored the configured start velocity tolerance");
    }
    slax.velocity.setValue(jv_type(0.0));
    tick();
    if (follower.armPolicy() != PolicyArmResult::armed) {
        throw std::runtime_error("Follower failed to arm at the start pose");
    }
    slax.track(follower.theirJPOutput);
    waitFor([&] { return state.session != 0; }, tick, "No armed session advertised");

    for (int i = 0; i < 5; ++i) send(state.session + 1, 0.45);
    if (!near(slax.reference.position[1], 0.40)) {
        throw std::runtime_error("Follower applied a target from another session");
    }
    const auto session = state.session;
    send(session, 0.45);
    waitFor([&] { return slax.reference.position[1] > 0.401; }, tick, "Policy reference did not advance");
    if (slax.reference.position[1] > 0.42) {
        throw std::runtime_error("Follower skipped policy interpolation");
    }
    waitFor([&] { return state.session == 0; }, tick, "Follower did not disarm on target timeout");
    tick();
    if (!near(slax.reference.position[1], 0.40)) {
        throw std::runtime_error("Follower did not hold its measured position");
    }
    waitFor([&] { return follower.policyStartPosition().has_value(); },
        [&] { send(0, 0.40); }, "No fresh start pose reached the follower");
    if (follower.armPolicy() != PolicyArmResult::armed) throw std::runtime_error("Follower failed to re-arm");
    waitFor([&] { return state.session != 0; }, tick, "No new session advertised");
    send(state.session, 0.8);
    for (int i = 0; i < 8; ++i) tick();
    if (state.session != 0 || !near(slax.reference.position[1], 0.40)) {
        throw std::runtime_error("Follower moved after rejecting the excessive step");
    }
    std::cout << "Follower policy required arming, interpolated valid targets, and held after unsafe or stale targets.\n";
}

int main(int argc, char** argv) {
    RosRuntime ros(argc, argv);
    TeleopConfig config{};
    config.sync_mapping.scales.assign(7, 1.0);
    config.sync_mapping.offsets.assign(7, 0.0);
    config.sync_mapping.scales[1] = 2.0;
    config.sync_mapping.offsets[1] = 0.1;
    config.policy.start_position_tolerance_rad = 0.02;
    config.policy.start_velocity_tolerance_rad_s = 0.03;

    SimulatedArm zeus(0.10), slax(0.40);
    Follower<7> follower(&slax.controller, nullptr, config);
    slax.connectInputs(follower);
    connect(slax.torque.output, follower.filteredEnvironmentTorqueIn);
    if (follower.policyEnabled()) {
        testPolicy(slax, follower);
        return 0;
    }
    Leader<7> leader(&zeus.controller, config);
    zeus.connectInputs(leader);
    connect(zeus.torque.output, leader.filteredHumanTorqueIn);

    auto observer = rclcpp::Node::make_shared("teleop_test_observer");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);
    uint64_t leader_rtt_ns = 0;
    uint64_t follower_rtt_ns = 0;
    const auto observeRtt = [&](const char* topic, uint64_t& rtt_ns) {
        return observer->create_subscription<ArmState>(
            topic, rclcpp::SensorDataQoS(),
            [&rtt_ns](const ArmState& state) {
                if (state.linked || !state.round_trip_sample_time_ns || !state.round_trip_ns) {
                    return;
                }
                if (!state.echoed_sample_time_ns || state.round_trip_sample_time_ns >= state.sample_time_ns) {
                    throw std::runtime_error("Invalid round-trip timestamps");
                }
                rtt_ns = state.round_trip_ns;
            });
    };
    const auto leader_subscription = observeRtt("/wam/leader/state", leader_rtt_ns);
    const auto follower_subscription = observeRtt("/wam/follower/state", follower_rtt_ns);

    const auto tickBoth = [&] {
        zeus.controller.runExecutionCycle();
        slax.controller.runExecutionCycle();
        std::this_thread::sleep_for(2ms);
    };

    waitFor([&] { return leader_rtt_ns && follower_rtt_ns; }, [&] {
        tickBoth();
        executor.spin_some();
    }, "Round-trip latency was unavailable before linking");
    std::cout << "Simulated round trips before linking: leader " << leader_rtt_ns / 1e6
              << " ms, follower " << follower_rtt_ns / 1e6 << " ms." << std::endl;

    waitFor([&] { return leader.tryLink(); }, tickBoth, "No follower state reached the leader");
    zeus.track(leader.theirJPOutput);
    for (int tick = 0; tick < 6; ++tick) tickBoth();
    if (!near(zeus.reference.position[1], 0.10)) {
        throw std::runtime_error("Leader followed before follower confirmed");
    }

    waitFor([&] { return follower.tryLink(); }, tickBoth, "No leader state reached the follower");
    slax.track(follower.theirJPOutput);
    waitFor([&] {
        return near(zeus.reference.position[1], 0.15) && near(slax.reference.position[1], 0.30);
    }, tickBoth, "Wrong bidirectional joint reference after both arms confirmed");

    waitFor([&] { return !follower.isLinked(); }, [&] {
        slax.controller.runExecutionCycle();
        std::this_thread::sleep_for(2ms);
    }, "Follower did not unlink after the leader stopped publishing");
    slax.controller.runExecutionCycle();
    if (!near(slax.reference.position[1], 0.40)) {
        throw std::runtime_error("Follower did not hold its measured position after peer timeout");
    }
    for (int tick = 0; tick < 15; ++tick) tickBoth();
    if (leader.isLinked() || follower.isLinked()) {
        throw std::runtime_error("Link became active without renewed operator confirmation");
    }
    std::cout << "Both ROS 2 arms followed the mapped references, then held on loss of peer state." << std::endl;
}
