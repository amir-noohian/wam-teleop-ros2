#pragma once

#include <chrono>
#include <string>

class GripperJoystick {
public:
    struct Buttons {
        bool l1 = false;
        bool l2 = false;
    };

    explicit GripperJoystick(const std::string& path);
    ~GripperJoystick();
    GripperJoystick(const GripperJoystick&) = delete;
    GripperJoystick& operator=(const GripperJoystick&) = delete;

    bool poll(Buttons& buttons);

private:
    bool connect();

    std::string path;
    std::chrono::steady_clock::time_point next_retry{};
    int fd = -1;
    int l1_index = -1;
    int l2_index = -1;
    Buttons state{};
    bool l1_seen = false;
    bool l2_seen = false;
    bool waiting_reported = false;
};
