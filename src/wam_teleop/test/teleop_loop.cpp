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

int main(int argc, char** argv) {
    RosRuntime ros(argc, argv);
    TeleopConfig config{};
    config.sync_mapping.scales.assign(7, 1.0);
    config.sync_mapping.offsets.assign(7, 0.0);
    config.sync_mapping.scales[1] = 2.0;
    config.sync_mapping.offsets[1] = 0.1;

    SimulatedArm zeus(0.10), slax(0.40);
    Leader<7> leader(&zeus.controller, config);
    Follower<7> follower(&slax.controller, nullptr, config);
    zeus.connectInputs(leader);
    slax.connectInputs(follower);
    connect(zeus.torque.output, leader.filteredHumanTorqueIn);
    connect(slax.torque.output, follower.filteredEnvironmentTorqueIn);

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
