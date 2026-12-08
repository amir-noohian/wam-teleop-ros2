#include "gripper_joystick.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <unistd.h>

GripperJoystick::GripperJoystick(const std::string& path) : path(path) {}

GripperJoystick::~GripperJoystick() {
    if (fd >= 0) {
        close(fd);
    }
}

bool GripperJoystick::connect() {
    const auto now = std::chrono::steady_clock::now();
    if (now < next_retry) {
        return false;
    }
    next_retry = now + std::chrono::milliseconds(250);

    fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        if (!waiting_reported) {
            std::cerr << "Waiting for gripper joystick " << path << ": "
                      << std::strerror(errno) << '\n';
            waiting_reported = true;
        }
        return false;
    }

    std::array<__u16, KEY_MAX - BTN_MISC + 1> button_map{};
    __u8 button_count = 0;
    // JSIOCGBTNMAP can return the number of bytes copied on success.
    if (ioctl(fd, JSIOCGBUTTONS, &button_count) >= 0 &&
        ioctl(fd, JSIOCGBTNMAP, button_map.data()) >= 0) {
        const auto end = button_map.begin() + button_count;
        const auto l1 = std::find(button_map.begin(), end, BTN_TL);
        const auto l2 = std::find(button_map.begin(), end, BTN_TL2);
        if (l1 != end && l2 != end) {
            l1_index = l1 - button_map.begin();
            l2_index = l2 - button_map.begin();
            l1_seen = l2_seen = false;
            state = {};
            waiting_reported = false;
            std::cout << "Gripper joystick connected: " << path << " (L1 open, L2 close)\n";
            return true;
        }
    }

    if (!waiting_reported) {
        std::cerr << "Waiting for a joystick with L1 and L2 at " << path << '\n';
        waiting_reported = true;
    }
    close(fd);
    fd = -1;
    return false;
}

bool GripperJoystick::poll(Buttons& buttons) {
    if (fd < 0 && !connect()) {
        return false;
    }

    js_event event{};
    while (true) {
        const auto count = read(fd, &event, sizeof(event));
        if (count == sizeof(event)) {
            if ((event.type & ~JS_EVENT_INIT) == JS_EVENT_BUTTON) {
                if (event.number == l1_index) {
                    state.l1 = event.value != 0;
                    l1_seen = true;
                } else if (event.number == l2_index) {
                    state.l2 = event.value != 0;
                    l2_seen = true;
                }
            }
        } else if (count < 0 && errno == EAGAIN) {
            buttons = state;
            return l1_seen && l2_seen;
        } else if (count >= 0 || errno != EINTR) {
            close(fd);
            fd = -1;
            next_retry = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
            std::cerr << "Gripper joystick disconnected: " << path << '\n';
            return false;
        }
    }
}
