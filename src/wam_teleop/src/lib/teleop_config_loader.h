#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <string>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <boost/filesystem.hpp>

struct SyncMapping {
    std::vector<double> scales, offsets;
};

struct RobotTeleopConfig {
    std::vector<double> sync_pos;
    bool vertical;
};

struct GripperConfig {
    bool usable;
    std::string driver;
    std::string joystick;
    std::string device;
    int baud;
    int slave_id;
    int open_position;
    int close_position;
    int speed;
    int force;
};

struct PolicyConfig {
    int timeout_ms = 100;
    double max_speed_rad_s = 0.5;
    double max_error_rad = 0.15;
    double start_position_tolerance_rad = 0.03;
    double start_velocity_tolerance_rad_s = 0.05;
    std::array<double, 7> min_joint_rad{{-2.6, -2.0, -2.8, -0.9, -4.76, -1.6, -3.0}};
    std::array<double, 7> max_joint_rad{{ 2.6,  2.0,  2.8,  3.1,  1.24,  1.6,  3.0}};
};

struct TeleopConfig {
    SyncMapping sync_mapping;
    RobotTeleopConfig leader, follower;
    GripperConfig gripper;
    PolicyConfig policy;
};

namespace YAML {

template<> struct convert<GripperConfig> {
    static bool decode(const Node& node, GripperConfig& c) {
        c.usable = node["usable"].as<bool>();
        c.driver = node["driver"].as<std::string>("robotiq");
        c.joystick = node["joystick"].as<std::string>("/dev/input/js0");
        c.device = node["device"].as<std::string>("");
        c.baud = node["baud"].as<int>(115200);
        c.slave_id = node["slave_id"].as<int>(9);
        c.open_position = node["open_position"].as<int>(0);
        c.close_position = node["close_position"].as<int>(255);
        c.speed = node["speed"].as<int>(64);
        c.force = node["force"].as<int>(32);
        if (c.usable) {
            if (c.driver != "robotiq") {
                std::cerr << "The installed gripper driver is Robotiq. Configure gripper.driver as robotiq." << std::endl;
                return false;
            }
            const auto is_byte = [](int value) { return value >= 0 && value <= 255; };
            return !c.device.empty() && c.baud > 0 && c.slave_id >= 1 && c.slave_id <= 247 &&
                is_byte(c.open_position) && is_byte(c.close_position) && c.open_position < c.close_position &&
                is_byte(c.speed) && is_byte(c.force);
        }
        return true;
    }
};

template<> struct convert<SyncMapping> {
    static bool decode(const Node& node, SyncMapping& c) {
        c.scales = node["scales"].as<std::vector<double>>();
        c.offsets = node["offsets"].as<std::vector<double>>();
        const auto scale = [](double x) { return std::isfinite(x) && x != 0; };
        const auto offset = [](double x) { return std::isfinite(x); };
        return c.scales.size() == 7 && c.offsets.size() == 7 &&
            std::all_of(c.scales.begin(), c.scales.end(), scale) &&
            std::all_of(c.offsets.begin(), c.offsets.end(), offset);
    }
};

template<> struct convert<RobotTeleopConfig> {
    static bool decode(const Node& node, RobotTeleopConfig& c) {
        c.sync_pos = node["sync_pos"].as<std::vector<double>>();
        c.vertical = node["vertical"].as<bool>();
        return c.sync_pos.size() == 7 && std::all_of(c.sync_pos.begin(), c.sync_pos.end(),
            [](double x) { return std::isfinite(x); });
    }
};

template<> struct convert<TeleopConfig> {
    static bool decode(const Node& node, TeleopConfig& c) {
        c.sync_mapping = node["sync_mapping"].as<SyncMapping>();
        c.leader = node["leader"].as<RobotTeleopConfig>();
        c.follower = node["follower"].as<RobotTeleopConfig>();
        c.gripper = node["gripper"].as<GripperConfig>();
        if (const auto policy = node["policy"]) {
            auto& p = c.policy;
            p.timeout_ms = policy["timeout_ms"].as<int>(p.timeout_ms);
            p.max_speed_rad_s = policy["max_speed_rad_s"].as<double>(p.max_speed_rad_s);
            p.max_error_rad = policy["max_error_rad"].as<double>(p.max_error_rad);
            p.start_position_tolerance_rad = policy["start_position_tolerance_rad"].as<double>(
                p.start_position_tolerance_rad);
            p.start_velocity_tolerance_rad_s = policy["start_velocity_tolerance_rad_s"].as<double>(
                p.start_velocity_tolerance_rad_s);
            p.min_joint_rad = policy["min_joint_rad"].as<std::array<double, 7>>(p.min_joint_rad);
            p.max_joint_rad = policy["max_joint_rad"].as<std::array<double, 7>>(p.max_joint_rad);
            const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
            if (p.timeout_ms <= 0 || !positive(p.max_speed_rad_s) || !positive(p.max_error_rad) ||
                !positive(p.start_position_tolerance_rad) || !positive(p.start_velocity_tolerance_rad_s)) {
                return false;
            }
            for (size_t joint = 0; joint < p.min_joint_rad.size(); ++joint) {
                if (!std::isfinite(p.min_joint_rad[joint]) || !std::isfinite(p.max_joint_rad[joint]) ||
                    p.min_joint_rad[joint] >= p.max_joint_rad[joint]) {
                    return false;
                }
            }
        }
        return true;
    }
};

} // namespace YAML

inline TeleopConfig load_teleop_config(const std::string& config_dir) {
    try {
        boost::filesystem::path main_config_path = boost::filesystem::path(config_dir) / "teleop_config.yaml";
        YAML::Node main_yaml = YAML::LoadFile(main_config_path.string());

        return main_yaml.as<TeleopConfig>();
    } catch (const YAML::Exception& e) {
        std::cerr << "Error loading from config dir (" << config_dir << "): " << e.what() << std::endl;
        throw;
    }
}
