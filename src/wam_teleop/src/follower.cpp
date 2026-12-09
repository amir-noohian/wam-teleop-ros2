/*
 * ex11_master_master.cpp
 *
 *  Created on: Feb 22, 2010
 *      Author: Christopher Dellin
 *      Author: Dan Cody
 *      Author: Brian Zenowich
 */

// A version of 7-DOF follower.

#include <barrett/systems/pid_controller.h>
#include <barrett/systems/tool_torque_to_joint_torques.h>
#include <iostream>
#include <libconfig.h++>
#include <string>

#include <boost/thread.hpp>

#include <barrett/detail/stl_utils.h>
#include <barrett/os.h>
#include <barrett/products/product_manager.h>
#include <barrett/systems.h>
#include <barrett/units.h>

#define BARRETT_SMF_VALIDATE_ARGS
#include <barrett/standard_main_function.h>

#include "lib/follower.h"
#include "lib/utils.h"
#include "lib/follower_dynamics_4dof.h"
#include "lib/dynamic_external_torque.h"
#include "lib/follower_vertical_dynamics.h"
// #include "lib/trajectory_smoother.h"

using namespace barrett;
using detail::waitForEnter;

bool validate_args(int argc, char** argv) {
    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    try {
        TeleopConfig config = load_teleop_config(config_dir);
        print_follower_banner(config);
    } catch (...) {
        printf("ERROR: could not print follower config... exiting\n.");
        return false;
    }
    return true;
}

static int runTeleop(int argc, char** argv, ProductManager& pm, systems::Wam<7>& wam) {
    constexpr size_t DOF = 7;
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    const TeleopConfig config = load_teleop_config(config_dir);

    jp_type SYNC_POS;
    std::copy_n(config.follower.sync_pos.begin(), DOF, SYNC_POS.data());

    std::unique_ptr<FollowerGripper> gripper;
    try {
        gripper = FollowerGripper::open(config.gripper);
        if (gripper) {
            std::cout << "Robotiq serial port open: " << config.gripper.device << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << "Follower gripper unavailable: " << error.what() << '\n';
    }

    RosRuntime ros(argc, argv);
    barrett::systems::Summer<jt_type, 3> customjtSum;
    pm.getExecutionManager()->startManaging(customjtSum);

    FollowerDynamics<DOF> followerDynamics(pm.getExecutionManager());
    DynamicExternalTorque<DOF> dynamicExternalTorque(pm.getExecutionManager());

    FollowerDynamics<DOF>* horizontalGravity = nullptr;
    FollowerVerticalDynamics<DOF>* followerVerticalDynamics = nullptr;
    if (config.follower.vertical) {
        horizontalGravity = new FollowerDynamics<DOF>(pm.getExecutionManager());
        followerVerticalDynamics = new FollowerVerticalDynamics<DOF>(pm.getExecutionManager());
    }
    
    barrett::systems::FirstOrderFilter<jt_type> extFilter;
    jt_type omega_p(80.0);
    extFilter.setLowPass(omega_p);
    pm.getExecutionManager()->startManaging(extFilter);

    jv_type jv;
    jv.setConstant(0.0);
    systems::Constant<jv_type> zeroVelocity(jv);
    pm.getExecutionManager()->startManaging(zeroVelocity);

    ja_type ja;
    ja.setConstant(0.0);
    systems::Constant<ja_type> zeroAcceleration(ja);
    pm.getExecutionManager()->startManaging(zeroAcceleration);

    Follower<DOF> follower(pm.getExecutionManager(), gripper.get(), config);

    // values needed for dynamics. zero vel and acc is just grav comp.
    systems::connect(wam.jpOutput, followerDynamics.jpInputDynamics);
    systems::connect(wam.jvOutput, followerDynamics.jvInputDynamics);
    systems::connect(zeroAcceleration.output, followerDynamics.jaInputDynamics);

    if (config.follower.vertical) {
        systems::connect(wam.jpOutput, horizontalGravity->jpInputDynamics);
        systems::connect(zeroVelocity.output, horizontalGravity->jvInputDynamics);
        systems::connect(zeroAcceleration.output, horizontalGravity->jaInputDynamics);

        systems::connect(followerDynamics.dynamicsFeedFWD, followerVerticalDynamics->followerDynamicsIn);
        systems::connect(horizontalGravity->dynamicsFeedFWD, followerVerticalDynamics->horizontalGravityIn);
        systems::connect(wam.gravity.output, followerVerticalDynamics->gravityIn);
    }

    // follower info
    systems::connect(wam.jpOutput, follower.wamJPIn);
    systems::connect(wam.jvOutput, follower.wamJVIn);
    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, follower.dyngravcompTorqueIn);
    systems::connect(wam.gravity.output, follower.wamGravIn);
    systems::connect(wam.toolPose.output, follower.wamTPIn);
    systems::connect(extFilter.output, follower.filteredEnvironmentTorqueIn);
    if (config.follower.vertical) {
        systems::connect(followerVerticalDynamics->followerVerticalDynamicsOut, follower.wamDynIn);
    } else {
        systems::connect(followerDynamics.dynamicsFeedFWD, follower.wamDynIn);
    }

    // if using dyn_comp-grav_comp as feedforward then customjtSum will find the the non dynamically compensated ext torque
    systems::connect(follower.wamJTOutput, customjtSum.getInput(0));
    systems::connect(wam.gravity.output, customjtSum.getInput(1));
    systems::connect(wam.supervisoryController.output, customjtSum.getInput(2));
    systems::connect(customjtSum.output, dynamicExternalTorque.wamTorqueSumIn);

    // pass dynamics for other systems
    if (config.follower.vertical) {
        systems::connect(followerVerticalDynamics->followerVerticalDynamicsOut, dynamicExternalTorque.wamDynamicsIn);
    } else {
        systems::connect(followerDynamics.dynamicsFeedFWD, dynamicExternalTorque.wamDynamicsIn);
    }

    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, extFilter.input);

    wam.gravityCompensate();

    std::string line;
    v_type gainTmp;

    bool going = true;

    while (going) {
        printf(">>> ");
        if (!std::getline(std::cin, line)) break;

        switch (line.empty() ? '\0' : line.front()) {
        case 'l':
            if (follower.policyEnabled()) {
                printf("Restart without policy_mode to link the arms.\n");
            } else if (follower.isLinked()) {
                follower.unlink();
                printf("unlinked");
            } else {
                wam.moveTo(SYNC_POS, true);

                printf("Press [Enter] to link with the other WAM.");
                waitForEnter();
                if (!follower.tryLink()) {
                    printf("No recent peer state. Check the other ROS 2 arm node.\n");
                    break;
                }
                wam.trackReferenceSignal(follower.theirJPOutput);
                systems::connect(follower.wamJTOutput, wam.input);

                printf("Link requested. Both arms must confirm before position following starts.\n");
            }

            break;

        case 'g': {
            if (pm.getSafetyModule()->getMode() != SafetyModule::ACTIVE) {
                printf("Set the pendant to Active before moving to the policy start.\n");
                break;
            }
            const auto start = follower.policyStartPosition();
            if (!start) {
                printf("Start pose unavailable. Check policy mode, the runner, and joint limits.\n");
                break;
            }
            const jp_type current = wam.getJointPositions();
            if (!current.allFinite()) {
                printf("Current joint position unavailable.\n");
                break;
            }
            wam.moveTo(*start, true);
            printf("At the policy start pose. Press 'p' to run the policy.\n");
            break;
        }

        case 'p':
            if (pm.getSafetyModule()->getMode() != SafetyModule::ACTIVE) {
                printf("Set the pendant to Active before arming the policy.\n");
                break;
            }
            switch (follower.armPolicy()) {
            case PolicyArmResult::armed:
                wam.trackReferenceSignal(follower.theirJPOutput);
                printf("Policy armed. Press 's' to disarm and hold.\n");
                break;
            case PolicyArmResult::disabled:
                printf("Start the follower with policy_mode:=true to run the policy.\n");
                break;
            case PolicyArmResult::already_armed:
                printf("Policy already armed. Press 's' to disarm.\n");
                break;
            case PolicyArmResult::start_unavailable:
                printf("No recent valid start pose. Check that the Python runner is still publishing.\n");
                break;
            case PolicyArmResult::invalid_feedback:
                printf("Follower joint position or velocity feedback is unavailable.\n");
                break;
            case PolicyArmResult::outside_limits:
                printf("Measured follower position is outside the configured policy joint limits.\n");
                break;
            case PolicyArmResult::away_from_start:
                printf("Follower is more than %g rad from the start on at least one joint. Press 'g'.\n",
                       config.policy.start_position_tolerance_rad);
                break;
            case PolicyArmResult::moving:
                printf("A joint is moving faster than %g rad/s. Let the arm settle and press 'p' again.\n",
                       config.policy.start_velocity_tolerance_rad_s);
                break;
            }
            break;

        case 's':
            if (follower.disarmPolicy()) {
                printf("Policy disarmed. Holding the current joint position.\n");
            }
            break;

        case 'h':
            if (!follower.policyEnabled()) {
                printf("The home command is available in follower policy mode.\n");
                break;
            }
            if (pm.getSafetyModule()->getMode() != SafetyModule::ACTIVE) {
                printf("Set the pendant to Active before moving home.\n");
                break;
            }
            follower.disarmPolicy();
            if (!wam.getJointPositions().allFinite()) {
                printf("Current joint position unavailable.\n");
                break;
            }
            wam.moveHome();
            printf("Home move complete.\n");
            break;

        case 't':
            size_t jointIndex;
            {
                size_t jointNumber;
                std::cout << "\tJoint: ";
                std::cin >> jointNumber;
                jointIndex = jointNumber - 1;

                if (jointIndex >= DOF) {
                    std::cout << "\tBad joint number: " << jointNumber;
                    break;
                }
            }

            char gainId;
            std::cout << "\tGain identifier (p, i, or d): ";
            std::cin >> line;
            gainId = line[0];

            std::cout << "\tCurrent value: ";
            switch (gainId) {
            case 'p':
                gainTmp = wam.jpController.getKp();
                break;
            case 'i':
                gainTmp = wam.jpController.getKi();
                break;
            case 'd':
                gainTmp = wam.jpController.getKd();
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }
            std::cout << gainTmp[jointIndex] << std::endl;

            std::cout << "\tNew value: ";
            std::cin >> gainTmp[jointIndex];
            switch (gainId) {
            case 'p':
                wam.jpController.setKp(gainTmp);
                break;
            case 'i':
                wam.jpController.setKi(gainTmp);
                break;
            case 'd':
                wam.jpController.setKd(gainTmp);
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }

            break;
        case 'x':
            going = false;
            break;

        default:
            printf("\n");
            if (follower.policyEnabled()) {
                printf("    'g' move to the policy start pose\n");
                printf("    'p' arm and run the policy\n");
                printf("    's' disarm and hold position\n");
                printf("    'h' disarm and move to the Barrett home pose\n");
            } else {
                printf("    'l'  start/stop teleop linking. press enter for both robots after they are in linking position\n");
            }
            printf("    't'  tune control gains\n");
            printf("    'x'  exit\n");
            printf("\n");

            break;
        }
    }

    follower.disarmPolicy();
    follower.unlink();

    pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);

    return 0;
}

template <size_t DOF>
int wam_main(int argc, char** argv, ProductManager& pm, systems::Wam<DOF>& wam) {
    if constexpr (DOF == 7) {
        return runTeleop(argc, argv, pm, wam);
    }
    std::cerr << "Teleop requires a seven-joint WAM.\n";
    return 1;
}
