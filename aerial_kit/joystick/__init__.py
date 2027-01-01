"""USB joystick input for flying the simulator with an RC transmitter.

The layer has no viewer and no simulator in it:

* :mod:`~aerial_kit.joystick.device` - what a joystick is to the rest of the code;
* :mod:`~aerial_kit.joystick.evdev` - the Linux reader (standard library only);
* :mod:`~aerial_kit.joystick.simulated` - a joystick made of Python, for tests;
* :mod:`~aerial_kit.joystick.profile` - which control is which, saved per device;
* :mod:`~aerial_kit.joystick.calibration` - the guided procedure that fills it in;
* :mod:`~aerial_kit.joystick.link` - device + profile -> pilot input, with the
  rules for a lost radio link;
* :mod:`~aerial_kit.joystick.arming` - when an arm switch may arm.

Nothing here writes to a device.
"""

from .arming import ArmGate
from .device import DeviceInfo, Joystick, LinkState
from .link import PilotInput, RadioLink
from .profile import Profile, default_profile, load_profile, save_profile

__all__ = [
    "ArmGate",
    "DeviceInfo",
    "Joystick",
    "LinkState",
    "PilotInput",
    "Profile",
    "RadioLink",
    "default_profile",
    "load_profile",
    "save_profile",
]
