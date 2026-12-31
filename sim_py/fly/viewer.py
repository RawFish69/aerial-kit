"""The MuJoCo window: chase and onboard views with flight data.

A GLFW window of its own rather than MuJoCo's passive viewer, which reports key
presses but not releases (the keyboard needs both). :class:`SceneView` draws
into whatever GL context is current, so :func:`render_rgb` produces the same
picture off screen.
"""

from __future__ import annotations

import math
import time
from collections import deque

import numpy as np

from aerial_kit.dynamics.rotations import quat_to_rotmat

from .hud import Hud, build_hud
from .session import FlySession

#: Metres between the posts that give a sense of speed and height.
MARKER_SPACING_M = {False: 10.0, True: 40.0}
#: Frames are drawn at up to this rate, and slower when drawing is slow, so that
#: it takes at most a third of the time and the simulation gets the rest.
FRAME_RATE = 60.0
MIN_FRAME_RATE = 20.0
DRAW_SHARE = 1.0 / 3.0


class SceneView:
    """Scene, cameras and drawing for one aircraft. Needs a current GL context."""

    def __init__(self, vehicle, *, shadows: bool = True) -> None:
        import mujoco

        self._mj = mujoco
        self.vehicle = vehicle
        model = vehicle.model
        self.shadows = shadows
        model.vis.quality.shadowsize = min(2048, int(model.vis.quality.shadowsize))
        self.scene = mujoco.MjvScene(model, maxgeom=4000)
        self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.option = mujoco.MjvOption()
        self.chase = mujoco.MjvCamera()
        self.chase.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.chase.elevation = -14.0
        self.chase.distance = vehicle.chase_distance_m
        self.onboard = mujoco.MjvCamera()
        camera = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, vehicle.onboard_camera)
        if camera < 0:
            raise ValueError(f"{vehicle.airframe} has no camera {vehicle.onboard_camera!r}")
        self.onboard.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self.onboard.fixedcamid = camera
        self._heading: float | None = None

    def close(self) -> None:
        self.context.free()

    def _aim_chase(self, dt: float) -> None:
        state = self.vehicle.state()
        nose = quat_to_rotmat(state.attitude_quat)[:2, 0]
        # Inverted or pointing straight up or down keeps the old view, so a flip
        # does not swing the camera round.
        if np.linalg.norm(nose) > 0.3 and self.vehicle._up_z(state) > 0.0:
            heading = math.atan2(nose[1], nose[0])
            if self._heading is None:
                self._heading = heading
            error = math.atan2(math.sin(heading - self._heading), math.cos(heading - self._heading))
            self._heading += error * (1.0 - math.exp(-dt / 0.25))
        self.chase.lookat[:] = state.position
        self.chase.azimuth = math.degrees(self._heading or 0.0)

    def _add_markers(self) -> None:
        """Posts on two grids around the aircraft: near ones for speed, tall ones
        further apart for height and distance. Scenery only, nothing collides."""
        mujoco, scene = self._mj, self.scene
        x, y = self.vehicle.state().position[:2]
        identity = np.eye(3).reshape(9)
        near = MARKER_SPACING_M[self.vehicle.is_wing]
        for spacing, reach, height, offset in ((near, 3, 0.3 * near, 0.5),
                                               (6.0 * near, 3, 1.5 * near, 0.25)):
            for i in range(-reach, reach + 1):
                for j in range(-reach, reach + 1):
                    gx, gy = round(x / spacing) + i, round(y / spacing) + j
                    if (gx == 0 and gy == 0) or scene.ngeom >= scene.maxgeom:
                        continue                     # the launch point stays clear
                    colour = (0.85, 0.35, 0.12, 1.0) if (gx + gy) % 2 else (0.20, 0.35, 0.75, 1.0)
                    mujoco.mjv_initGeom(           # boxes: cylinders cost ten times as much
                        scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_BOX,
                        np.array([0.04 * height, 0.04 * height, height / 2.0]),
                        np.array([gx * spacing, (gy + offset) * spacing, height / 2.0]),
                        identity, np.array(colour, dtype=np.float32))
                    scene.ngeom += 1

    def _render(self, camera, viewport, *, shadows: bool) -> None:
        mujoco = self._mj
        self.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = int(shadows)
        mujoco.mjv_updateScene(self.vehicle.model, self.vehicle.data, self.option, None, camera,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        self._add_markers()
        mujoco.mjr_render(viewport, self.scene, self.context)

    def _rect(self, left: float, bottom: float, width: float, height: float, colour) -> None:
        mujoco = self._mj
        mujoco.mjr_rectangle(mujoco.MjrRect(int(left), int(bottom), max(1, int(width)),
                                            max(1, int(height))), *colour)

    def _text(self, position, viewport, left: str, right: str = "") -> None:
        mujoco = self._mj
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, position, viewport, left, right, self.context)

    def _line_height(self) -> int:
        return int(self.context.charHeight * 1.35)

    def _sticks(self, viewport, sticks, help_lines: int) -> None:
        """Two boxes, mode 2 layout: left throttle/yaw, right pitch/roll."""
        roll, pitch, throttle, yaw = sticks
        size = max(60, viewport.height // 8)
        bottom = viewport.bottom + 14 + self._line_height() * help_lines
        for k, (x, y) in enumerate(((yaw, 2.0 * throttle - 1.0), (roll, pitch))):
            left = viewport.left + 14 + k * (size + 14)
            self._rect(left, bottom, size, size, (0.08, 0.08, 0.09, 0.75))
            self._rect(left + size / 2, bottom, 1, size, (0.5, 0.5, 0.5, 1.0))
            self._rect(left, bottom + size / 2, size, 1, (0.5, 0.5, 0.5, 1.0))
            self._rect(left + (x + 1.0) / 2.0 * (size - 9), bottom + (y + 1.0) / 2.0 * (size - 9),
                       9, 9, (1.0, 0.75, 0.1, 1.0))

    def draw(self, viewport, hud: Hud, *, main: str = "chase", dt: float = 1.0 / FRAME_RATE) -> None:
        mujoco = self._mj
        self._aim_chase(dt)
        first, second = (self.chase, self.onboard) if main == "chase" else (self.onboard, self.chase)
        self._render(first, viewport, shadows=self.shadows)

        width, height = int(viewport.width * 0.30), int(viewport.height * 0.30)
        inset = mujoco.MjrRect(viewport.left + viewport.width - width - 10,
                               viewport.bottom + 10, width, height)
        self._rect(inset.left - 2, inset.bottom - 2, width + 4, height + 4, (0.05, 0.05, 0.05, 1.0))
        self._render(second, inset, shadows=False)
        self._text(mujoco.mjtGridPos.mjGRID_TOPLEFT, inset, "onboard" if main == "chase" else "chase")

        self._text(mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
                   "\n".join(r[0] for r in hud.rows), "\n".join(r[1] for r in hud.rows))
        help_lines = 0
        if hud.help:
            help_lines = hud.help.count("\n") + 1
            box = mujoco.MjrRect(viewport.left, viewport.bottom,
                                 viewport.width - width - 24, self._line_height() * help_lines + 10)
            self._text(mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, box, hud.help)
        if hud.sticks is not None:
            self._sticks(viewport, hud.sticks, help_lines)
        if hud.banner is not None:
            text, colour = hud.banner
            # Top right: the data rows have the top left.
            text_width = sum(self.context.charWidth[ord(c)] for c in text if ord(c) < 127)
            box_width = min(viewport.width, text_width + 24)
            box = mujoco.MjrRect(viewport.left + viewport.width - box_width,
                                 viewport.bottom + viewport.height - self._line_height() - 12,
                                 box_width, self._line_height() + 12)
            mujoco.mjr_rectangle(box, *colour, 1.0)
            self._text(mujoco.mjtGridPos.mjGRID_TOPLEFT, box, text)


def render_rgb(view_vehicle, hud: Hud, width: int = 1280, height: int = 720, *,
               main: str = "chase", shadows: bool = True) -> np.ndarray:
    """One frame off screen, as an (height, width, 3) array. Honours ``MUJOCO_GL``."""
    import mujoco

    gl = mujoco.GLContext(width, height)
    gl.make_current()
    try:
        view = SceneView(view_vehicle, shadows=shadows)
        try:
            mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, view.context)
            viewport = mujoco.MjrRect(0, 0, width, height)
            view.draw(viewport, hud, main=main)
            image = np.zeros((height, width, 3), dtype=np.uint8)
            mujoco.mjr_readPixels(image, None, viewport, view.context)
            return np.flipud(image).copy()
        finally:
            view.close()
    finally:
        gl.free()


def _key_token(glfw, key: int) -> str | None:
    """GLFW key -> the names teleop's KeyboardState uses."""
    special = {
        glfw.KEY_SPACE: "space", glfw.KEY_LEFT_SHIFT: "shift", glfw.KEY_RIGHT_SHIFT: "shift",
        glfw.KEY_UP: "up", glfw.KEY_DOWN: "down", glfw.KEY_LEFT: "left", glfw.KEY_RIGHT: "right",
        glfw.KEY_ESCAPE: "escape", glfw.KEY_MINUS: "-", glfw.KEY_EQUAL: "=",
        glfw.KEY_ENTER: "enter", glfw.KEY_KP_ENTER: "enter",
    }
    if key in special:
        return special[key]
    if glfw.KEY_A <= key <= glfw.KEY_Z:
        return chr(ord("a") + key - glfw.KEY_A)
    return None


class FlyWindow:
    """The interactive loop: events, simulation, drawing."""

    def __init__(self, session: FlySession, keyboard, *, width: int = 1280, height: int = 720,
                 shadows: bool = True) -> None:
        import glfw

        self._glfw = glfw
        self.session = session
        #: KeyboardState for camera, pause, help and quit (and flying, with no joystick).
        self.keyboard = keyboard
        self.shadows = shadows
        if not glfw.init():
            raise RuntimeError("cannot open a window (no display?); use --headless")
        glfw.window_hint(glfw.SAMPLES, 4)
        self.window = glfw.create_window(width, height, "Aerial Kit: fly", None, None)
        if not self.window:
            glfw.terminate()
            raise RuntimeError("cannot create an OpenGL window; use --headless")
        glfw.make_context_current(self.window)
        glfw.swap_interval(0)          # frames are paced here; vsync would stall the simulation
        glfw.set_key_callback(self.window, self._on_key)
        glfw.set_window_focus_callback(self.window, self._on_focus)
        self.view: SceneView | None = None
        self.main_camera = "chase"
        #: Input event -> the first frame showing it on screen, seconds.
        self.frame_delays: deque[float] = deque(maxlen=4000)
        self.frames = 0

    def _on_focus(self, _window, focused) -> None:
        self.keyboard.set_focused(bool(focused))

    def _on_key(self, _window, key, _scancode, action, _mods) -> None:
        glfw = self._glfw
        token = _key_token(glfw, key)
        if token is None:
            return
        if action == glfw.RELEASE:
            self.keyboard.release(token)
        elif action == glfw.PRESS:
            keys = self.session.source if self.session.source.name == "keyboard" else None
            if token == "r":
                self.session.reset_requested = True
            elif token == "enter":
                if keys is not None:
                    keys.toggle_arm()
            elif token == "m":
                if keys is not None:
                    keys.next_mode()
            else:
                self.keyboard.press(token)

    def run(self, seconds: float | None = None) -> None:
        import mujoco

        glfw, session = self._glfw, self.session
        clock = session.clock
        start = next_frame = last_frame = clock()
        last_event: float | None = None
        camera_toggles, help_on = self.keyboard.camera_toggle_requests, True
        draw_s = 0.0
        try:
            while not glfw.window_should_close(self.window) and self.keyboard.running:
                glfw.poll_events()
                session.paused = self.keyboard.paused
                session.advance()
                now = clock()
                if seconds is not None and now - start >= seconds:
                    break
                if now < next_frame:
                    time.sleep(0.001)
                    continue
                if self.view is None or self.view.vehicle is not session.vehicle:
                    if self.view is not None:
                        self.view.close()
                    self.view = SceneView(session.vehicle, shadows=self.shadows)
                if self.keyboard.camera_toggle_requests != camera_toggles:
                    camera_toggles = self.keyboard.camera_toggle_requests
                    self.main_camera = "onboard" if self.main_camera == "chase" else "chase"
                help_on = self.keyboard.help_toggle_requests % 2 == 0
                width, height = glfw.get_framebuffer_size(self.window)
                before = clock()
                if width > 0 and height > 0:
                    event = session.vehicle.pilot.event_time
                    self.view.draw(mujoco.MjrRect(0, 0, width, height),
                                   build_hud(session, show_help=help_on),
                                   main=self.main_camera, dt=now - last_frame)
                    glfw.swap_buffers(self.window)
                    self.frames += 1
                    if event is not None and event != last_event:
                        last_event = event
                        self.frame_delays.append(clock() - event)
                last_frame = now
                draw_s += 0.1 * (clock() - before - draw_s)
                period = min(1.0 / MIN_FRAME_RATE, max(1.0 / FRAME_RATE, draw_s / DRAW_SHARE))
                next_frame = max(next_frame + period, now)
        finally:
            self.close()

    def close(self) -> None:
        if self.window:
            if self.view is not None:
                self.view.close()
                self.view = None
            self._glfw.destroy_window(self.window)
            self.window = None
            self._glfw.terminate()
