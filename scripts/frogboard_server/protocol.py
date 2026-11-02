"""Pure (I/O free) helpers for the FrogBoard <-> STM32 serial protocol.

Kept separate from server.py so the logic can be unit tested without
websockets / pyserial / a robot attached.

Downlink frame (one per UART idle gap, newline terminated):

    vcx=<m/s>,wc=<rad/s>,en=<code>\\n

``en`` codes understood by the firmware (see drive_control.h):

    0  EN_DISABLE  falling edge -> active-brake and disarm (serial source only)
    1  EN_NORMAL   no arming action (what ROS sends; it can never arm the robot)
    2  EN_ARM      arm request; only honoured when the commanded speed is ~0,
                   the robot is disarmed, the serial source is selected and no
                   e-stop is latched. Repeated by the server for a short window
                   so one dropped UART frame cannot lose the request.
"""

import json
import os

try:
    import yaml
except ImportError:
    yaml = None

def _load_config():
    config_path = os.environ.get(
        "FROGBOARD_CONFIG",
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.yaml"),
    )
    if os.path.exists(config_path):
        try:
            with open(config_path, "r", encoding="utf-8") as f:
                if yaml is not None:
                    data = yaml.safe_load(f)
                else:
                    data = json.load(f)
                if isinstance(data, dict):
                    return data
        except Exception:
            pass
    return {}

_CONFIG = _load_config()
_PROTO_CONFIG = _CONFIG.get("protocol", {}) if isinstance(_CONFIG.get("protocol"), dict) else {}

def _get_config_value(key, default):
    val = None
    if key in _PROTO_CONFIG:
        val = _PROTO_CONFIG[key]
    elif key in _CONFIG:
        val = _CONFIG[key]

    if val is None:
        return default
    if isinstance(default, (int, float, str, bool)) and not isinstance(default, bool):
        try:
            return type(default)(val)
        except (ValueError, TypeError):
            return default
    if isinstance(default, bool):
        return bool(val)
    return val

EN_DISABLE = int(_get_config_value("EN_DISABLE", 0))
EN_NORMAL = int(_get_config_value("EN_NORMAL", 1))
EN_ARM = int(_get_config_value("EN_ARM", 2))

# How long an Enable / Disable press keeps being re-sent at the phone rate.
ARM_WINDOW_S = float(_get_config_value("ARM_WINDOW_S", 0.5))
DISABLE_WINDOW_S = float(_get_config_value("DISABLE_WINDOW_S", 0.5))
# Grace after the arm window before telemetry saying "disabled" is believed.
CHASSIS_SYNC_GRACE_S = float(_get_config_value("CHASSIS_SYNC_GRACE_S", 0.5))

CTRL_MODE_SERIAL = int(_get_config_value("CTRL_MODE_SERIAL", 0))
CTRL_MODE_JOYSTICK = int(_get_config_value("CTRL_MODE_JOYSTICK", 1))
CTRL_MODE_DISABLED = int(_get_config_value("CTRL_MODE_DISABLED", 2))


def format_command(vcx, wc, en):
    """Return the exact bytes to write to the STM32 (real newline, not '\\\\n')."""
    return f"vcx={vcx:.3f},wc={wc:.3f},en={int(en)}\n".encode("ascii")


class PhoneControlState:
    """Tracks the phone's motor-enable button and derives the ``en`` code."""

    def __init__(self):
        self.enabled = False
        self.arm_until = 0.0
        self.disable_until = 0.0

    def set_enabled(self, enabled, now):
        enabled = bool(enabled)
        if enabled:
            self.arm_until = now + ARM_WINDOW_S
            self.disable_until = 0.0
        else:
            self.disable_until = now + DISABLE_WINDOW_S
            self.arm_until = 0.0
        self.enabled = enabled

    def reset(self, now):
        """Safety reset (last client left): behave as an explicit Disable only if previously enabled."""
        if self.enabled:
            self.set_enabled(False, now)
        else:
            self.arm_until = 0.0
            self.disable_until = 0.0

    def in_arm_window(self, now):
        return self.enabled and now < self.arm_until

    def override_active(self, now):
        """True while an Enable/Disable press is still being (re)sent."""
        return now < self.arm_until or now < self.disable_until

    def en_code(self, now):
        if not self.enabled:
            return EN_DISABLE
        if self.in_arm_window(now):
            return EN_ARM
        return EN_NORMAL

    def velocities(self, vcx, wc, now):
        """Speed to send: zero until the robot is armed (arming needs ~0)."""
        if not self.enabled or self.in_arm_window(now):
            return 0.0, 0.0
        return vcx, wc

    def build_command(self, vcx, wc, now):
        vcx, wc = self.velocities(vcx, wc, now)
        return format_command(vcx, wc, self.en_code(now))

    def sync_from_chassis(self, ctrl_mode, now):
        """Drop the enabled flag if the STM32 reports it is disabled.

        Happens when a PS2 brake / e-stop / R2 takeover overrides the phone, or
        an arm request was refused. Returns True if the flag changed.
        """
        if (
            self.enabled
            and ctrl_mode == CTRL_MODE_DISABLED
            and now >= self.arm_until + CHASSIS_SYNC_GRACE_S
        ):
            self.enabled = False
            return True
        return False
