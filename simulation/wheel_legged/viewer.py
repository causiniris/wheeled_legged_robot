"""Frame-paced MuJoCo OpenGL viewer for the articulated robot."""

from collections import deque
from time import perf_counter, sleep

import glfw
import mujoco
from OpenGL.GL import GL_RENDERER, glGetString

from simulation.wheel_legged.run import CASES, PHYSICS_DT, Robot, clamp, target

STEPS_PER_SECOND = round(1 / PHYSICS_DT)
MOUSE = mujoco.mjtMouse
TITLE = "Wheel-legged robot"


def steps_for_frame(frame, fps):
    return (frame + 1) * STEPS_PER_SECOND // fps - frame * STEPS_PER_SECOND // fps


def show(case, friction, pitch_deg, seconds, fps=30):
    robot = Robot(friction, pitch_deg)
    if not glfw.init():
        raise RuntimeError("GLFW could not initialize the graphics driver.")
    context = None
    try:
        window = glfw.create_window(1040, 650, TITLE, None, None)
        if not window:
            raise RuntimeError("GLFW could not create an OpenGL window.")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        device = glGetString(GL_RENDERER)
        renderer = device.decode(errors="replace") if device else "unknown OpenGL adapter"
        glfw.set_window_title(window, f"{TITLE} | {renderer}")
        print(f"OpenGL renderer: {renderer}; viewer cap: {fps} FPS", flush=True)
        context = mujoco.MjrContext(robot.model, mujoco.mjtFontScale.mjFONTSCALE_150)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_WINDOW, context)
        interact(window, context, robot, case, friction, pitch_deg, seconds, fps)
    finally:
        if context is not None:
            context.free()
        glfw.terminate()


def interact(window, context, robot, case, friction, pitch_deg, seconds, fps):
    keys = deque()
    manual = paused = False
    height, speed = target(case, 0)
    robot.reset(pitch_deg, height)
    height_goal, speed_goal = height, speed
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    camera.trackbodyid = robot.model.body("base").id
    camera.distance, camera.azimuth, camera.elevation = 0.88, 134, -19
    options = mujoco.MjvOption()
    scene = mujoco.MjvScene(robot.model, maxgeom=256)
    scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
    dirty = True
    last_cursor = glfw.get_cursor_pos(window)

    def redraw(*_):
        nonlocal dirty
        dirty = True

    def keypress(_, key, _scancode, action, _mods):
        if action == glfw.PRESS:
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            else:
                keys.append(key)
                redraw()

    def cursor_moved(_, x, y):
        nonlocal last_cursor
        dx, dy = x - last_cursor[0], y - last_cursor[1]
        last_cursor = x, y
        scale = max(1, glfw.get_window_size(window)[1])
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            action = MOUSE.mjMOUSE_ROTATE_V
        elif glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS:
            camera.type = mujoco.mjtCamera.mjCAMERA_FREE
            action = MOUSE.mjMOUSE_MOVE_V
        else:
            return
        mujoco.mjv_moveCamera(robot.model, action, dx / scale, dy / scale, scene, camera)
        redraw()

    def scroll(_, _dx, dy):
        mujoco.mjv_moveCamera(robot.model, MOUSE.mjMOUSE_ZOOM, 0, -0.05 * dy, scene, camera)
        redraw()

    glfw.set_key_callback(window, keypress)
    glfw.set_cursor_pos_callback(window, cursor_moved)
    glfw.set_scroll_callback(window, scroll)
    glfw.set_framebuffer_size_callback(window, redraw)
    glfw.set_window_refresh_callback(window, redraw)
    glfw.set_window_iconify_callback(window, redraw)

    frame_number = 0

    def running():
        return not (robot.fallen or paused or (not manual and robot.steps * PHYSICS_DT >= seconds))

    while not glfw.window_should_close(window):
        frame_start = perf_counter()
        glfw.poll_events()
        if glfw.window_should_close(window):
            break
        while keys:
            key = keys.popleft()
            if ord("1") <= key <= ord("4"):
                case = CASES[key - ord("1")]
                height, speed = target(case, 0)
                robot.reset(pitch_deg, height)
                manual = paused = False
            elif key == ord("P"):
                paused = not paused
            elif key == ord("M"):
                manual = True
                height_goal = height
                speed_goal = speed
            elif key in (ord("W"), ord("S"), ord("R"), ord("F"), ord("X")):
                if not manual:
                    height_goal = height
                    speed_goal = speed
                manual = True
                if key == ord("X"):
                    speed_goal = 0.0
                elif key in (ord("W"), ord("S")):
                    speed_goal = clamp(speed_goal + (0.04 if key == ord("W") else -0.04), 0.16)
                else:
                    height_goal = clamp(height_goal + (0.010 if key == ord("R") else -0.010), 0.035)

        width, height_px = glfw.get_framebuffer_size(window)
        if glfw.get_window_attrib(window, glfw.ICONIFIED) or not (width and height_px):
            glfw.wait_events()
            continue
        active = running()
        if active:
            for _ in range(steps_for_frame(frame_number, fps)):
                if not running():
                    break
                if manual:
                    height += clamp(height_goal - height, 0.020 * PHYSICS_DT)
                    speed += clamp(speed_goal - speed, 0.14 * PHYSICS_DT)
                else:
                    height, speed = target(case, robot.steps * PHYSICS_DT)
                robot.step(height, speed)
            frame_number += 1
            dirty = True
        if dirty:
            if robot.fallen:
                status = "FALLEN (press 1-4 to restart)"
            elif paused:
                status = "PAUSED"
            elif not running():
                status = "COMPLETE (press 1-4 to restart)"
            else:
                status = "RUNNING"
            draw(robot, window, camera, options, scene, context, width, height_px,
                 status, "manual" if manual else case, friction)
            dirty = False
        if running():
            sleep(max(0, 1 / fps - (perf_counter() - frame_start)))
        else:
            glfw.wait_events()


def draw(robot, window, camera, options, scene, context, width, height, status, mode, friction):
    viewport = mujoco.MjrRect(0, 0, width, height)
    mujoco.mjv_updateScene(robot.model, robot.data, options, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
    mujoco.mjr_render(viewport, scene, context)
    frame = robot.observe()
    ground = f"L {frame['left_contact']}    R {frame['right_contact']}"
    font = mujoco.mjtFont.mjFONT_NORMAL
    mujoco.mjr_overlay(
        font, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
        "Wheel-legged robot\nMode\nTime\nDeck height\nPitch\nSpeed (actual / target)\n"
        "Tire contact\nUq (left / right)\nPeak servo torque now\nContact friction (mu)",
        f"{status}\n{mode}\n{frame['t_s']:.2f} s\n"
        f"{frame['height_m'] * 1000:.0f} mm\n{frame['pitch_deg']:+.1f} deg\n"
        f"{frame['vx_m_s']:+.2f} / {frame['vx_target_m_s']:+.2f} m/s\n{ground}\n"
        f"{frame['uq_l_v']:+.2f} / {frame['uq_r_v']:+.2f} V\n{frame['max_servo_nm']:.2f} Nm\n{friction:.2f}",
        context,
    )
    mujoco.mjr_overlay(
        font, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
        "1 Stand   2 Lift   3 Drive   4 Combined\nP Pause   M Manual   W/S Speed   R/F Height   X Stop",
        "", context,
    )
    glfw.swap_buffers(window)
