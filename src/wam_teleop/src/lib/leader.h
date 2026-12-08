#pragma once

#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/single_io.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include "gripper_joystick.h"
#include "arm_state.h"
#include "teleop_config_loader.h"

template <size_t DOF>
class Leader : public barrett::systems::System {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

public:
    Input<jp_type> wamJPIn;
    Input<jv_type> wamJVIn;
    Input<boost::tuple<cp_type, Eigen::Quaterniond>> wamTPIn;
    Input<jt_type> dyngravcompTorqueIn;
    Input<jt_type> wamGravIn;
    Input<jt_type> wamDynIn;
    Input<jt_type> filteredHumanTorqueIn;

    Output<jt_type> wamJTOutput;
    Output<jp_type> theirJPOutput;

    Leader(barrett::systems::ExecutionManager* em, const TeleopConfig& config,
           const std::string& sysName = "Leader")
        : System(sysName),
          wamJPIn(this), wamJVIn(this), wamTPIn(this), dyngravcompTorqueIn(this),
          wamGravIn(this), wamDynIn(this), filteredHumanTorqueIn(this),
          wamJTOutput(this, &jtOutputValue), theirJPOutput(this, &theirJPOutputValue),
          mapping(config.sync_mapping), joystick(config.gripper.joystick),
          teleop(RosTeleopLink::Role::leader) {
        if (em != nullptr) {
            em->startManaging(*this);
        }
        if (config.gripper.usable) {
            io_running.store(true);
            io_thread = std::thread(&Leader::pollJoystick, this);
        }
    }

    ~Leader() override {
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
                    theirJp[joint] = (peer->state.joint_position[joint] - mapping.offsets[joint]) / mapping.scales[joint];
                }
                theirJPOutputValue->setData(&theirJp);
            }
        }

        jt_type torque(0.0);
        jt_type filtered(0.0);
        if (dyngravcompTorqueIn.valueDefined()) {
            torque = dyngravcompTorqueIn.getValue();
        }
        if (filteredHumanTorqueIn.valueDefined()) {
            filtered = filteredHumanTorqueIn.getValue();
        }

        // Position tracking supplies joint feedback. Add dynamics beyond built-in gravity compensation.
        if (engaged.load()) {
            control = dynamics - gravity;
            control.template tail<3>().setZero();
        } else {
            control.setZero();
        }
        jtOutputValue->setData(&control);

        auto state = packArmState<DOF>(jp.data(), jv.data(), torque.data(), torque.data(), filtered.data(),
                                        boost::get<0>(pose).data(), boost::get<1>(pose), isLinked(), started);
        state.gripper_command = engaged.load() ? static_cast<int8_t>(gripper_target.load()) : 0;
        teleop.send(state, peer);
    }

private:
    DISALLOW_COPY_AND_ASSIGN(Leader);

    void stopFollowing() {
        if (linked.exchange(false) && wamJPIn.valueDefined()) {
            theirJp = wamJPIn.getValue();
        }
        engaged.store(false);
        gripper_target.store(0.0);
    }

    void pollJoystick() {
        bool released = false;
        while (io_running.load()) {
            GripperJoystick::Buttons buttons{};
            const bool available = joystick.poll(buttons);
            if (!available || !engaged.load()) {
                released = false;
                gripper_target.store(0.0);
            } else if (!buttons.l1 && !buttons.l2) {
                released = true;
            } else if (released) {
                released = false;
                if (buttons.l1 != buttons.l2) {
                    gripper_target.store(buttons.l1 ? -1.0 : 1.0);
                    std::cout << (buttons.l1 ? "Gripper: L1 open" : "Gripper: L2 close") << '\n';
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    typename Output<jt_type>::Value* jtOutputValue;
    typename Output<jp_type>::Value* theirJPOutputValue;
    jp_type theirJp{0.0};
    jt_type control{0.0};
    SyncMapping mapping;
    GripperJoystick joystick;
    RosTeleopLink teleop;
    std::atomic<bool> linked{false};
    std::atomic<bool> engaged{false};
    std::atomic<bool> io_running{false};
    std::atomic<double> gripper_target{0.0};
    std::thread io_thread;
};
