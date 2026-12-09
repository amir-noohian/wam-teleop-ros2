"""Read the recorder button from a Linux joydev device."""

from array import array
import fcntl
import os
import struct
import sys
import time


JS_EVENT = struct.Struct("=IhBB")
JS_EVENT_BUTTON = 0x01
JS_EVENT_INIT = 0x80

# linux/joystick.h and linux/input-event-codes.h
JSIOCGBUTTONS = 0x80016A12
JSIOCGBTNMAP = 0x84006A34
BTN_TL = 0x136
BTN_TL2 = 0x138


class RecordJoystick:
    def __init__(self, path, button):
        self.path = path
        self.button = button
        self.fd = None
        self.next_retry = 0.0
        self.last_error = None
        self.gripper_buttons = set()
        self.held = set()

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def connect(self):
        if self.fd is not None or time.monotonic() < self.next_retry:
            return self.fd
        self.next_retry = time.monotonic() + 0.5
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
            count = bytearray(1)
            mapping = array("H", [0]) * 512
            fcntl.ioctl(self.fd, JSIOCGBUTTONS, count)
            fcntl.ioctl(self.fd, JSIOCGBTNMAP, mapping)
            self.gripper_buttons = {
                number for number, code in enumerate(mapping[:count[0]]) if code in (BTN_TL, BTN_TL2)
            }
            if self.button is not None:
                if self.button >= count[0]:
                    raise ValueError(f"button {self.button} is outside this device's button map")
                if self.button in self.gripper_buttons:
                    raise ValueError(f"button {self.button} is L1 or L2. Choose another button")
        except (OSError, ValueError) as exc:
            self.close()
            if str(exc) != self.last_error:
                print(f"Waiting for recording joystick {self.path}: {exc}", file=sys.stderr, flush=True)
                self.last_error = str(exc)
            return None

        self.last_error = None
        self.held.clear()
        if self.button is None:
            print("Press the button you want to use for recording once to assign it.", flush=True)
        else:
            print(f"Joystick button {self.button} starts or saves a recording.", flush=True)
        return self.fd

    def read_presses(self):
        """Return the number of new presses of the selected button."""
        try:
            events = os.read(self.fd, JS_EVENT.size * 32)
        except (BlockingIOError, InterruptedError):
            return 0
        except OSError:
            events = b""
        if not events:
            self.close()
            self.next_retry = time.monotonic() + 0.5
            print(f"Recording joystick disconnected: {self.path}", file=sys.stderr, flush=True)
            return 0

        presses = 0
        for _, value, kind, number in JS_EVENT.iter_unpack(events):
            if (kind & ~JS_EVENT_INIT) != JS_EVENT_BUTTON or number in self.gripper_buttons:
                continue
            if value == 0:
                self.held.discard(number)
                continue
            was_held = number in self.held
            self.held.add(number)
            if was_held or kind & JS_EVENT_INIT:
                continue
            if self.button is None:
                self.button = number
                print(f"Assigned joystick button {number}. Press it again to start or save a recording.", flush=True)
            elif number == self.button:
                presses += 1
        return presses
