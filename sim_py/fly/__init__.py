"""Live MuJoCo flying without ROS: ``ak fly``.

* :mod:`~sim_py.fly.inputs` - joystick or keyboard, as the same pilot input;
* :mod:`~sim_py.fly.vehicles` - the aircraft: firmware-flown quads and wings,
  the simulator's own multirotor modes, direct wing surfaces;
* :mod:`~sim_py.fly.session` - real-time stepping, pause, reset, delay figures;
* :mod:`~sim_py.fly.viewer` - the MuJoCo window, cameras and on-screen data.

Only the viewer needs a display.
"""
