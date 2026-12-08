#pragma once

#include <algorithm>
#include <chrono>

#include <Eigen/Geometry>

#include "ros_teleop_link.h"

template <size_t DOF>
ArmState packArmState(const double* jp, const double* jv, const double* torque,
                      const double* external, const double* filtered,
                      const double* position, const Eigen::Quaterniond& orientation, bool linked,
                      std::chrono::steady_clock::time_point sampled_at) {
    static_assert(DOF <= 7, "ArmState supports up to seven joints");
    ArmState state;
    state.sample_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        sampled_at.time_since_epoch()).count();
    state.linked = linked;
    std::copy_n(jp, DOF, state.joint_position.begin());
    std::copy_n(jv, DOF, state.joint_velocity.begin());
    std::copy_n(torque, DOF, state.dynamics_torque.begin());
    std::copy_n(external, DOF, state.external_torque.begin());
    std::copy_n(filtered, DOF, state.filtered_external_torque.begin());
    std::copy_n(position, 3, state.tool_position.begin());
    state.tool_orientation_wxyz = {orientation.w(), orientation.x(), orientation.y(), orientation.z()};
    return state;
}
