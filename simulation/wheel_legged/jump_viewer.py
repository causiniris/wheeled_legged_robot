"""Live MuJoCo window for jump candidates and best-policy replay."""

from time import perf_counter, sleep

import glfw
import mujoco

from simulation.wheel_legged.jump import Episode, Motion, TAKEOFF
from simulation.wheel_legged.viewer import steps_for_frame

FPS = 30


def show(robot, episodes, generations, population, replay_only=False):
    if not glfw.init():
        raise RuntimeError("GLFW could not initialize the graphics driver.")
    context = None
    try:
        window = glfw.create_window(1100, 700, "Wheel-legged robot | Jump training", None, None)
        if not window:
            raise RuntimeError("GLFW could not create the jump training window.")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        context = mujoco.MjrContext(robot.model, mujoco.mjtFontScale.mjFONTSCALE_150)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_WINDOW, context)
        run_window(window, context, robot, episodes, generations, population, replay_only)
    finally:
        if context is not None:
            context.free()
        glfw.terminate()


def run_window(window, context, robot, episodes, generations, population, replay_only):
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    camera.trackbodyid = robot.base.id
    camera.distance, camera.azimuth, camera.elevation = 0.85, 158, -12
    options = mujoco.MjvOption()
    scene = mujoco.MjvScene(robot.model, maxgeom=256)
    scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
    paused = False
    playing_replay = replay_only
    finished = replay_only
    speed = 1
    frames = 0
    hold_until = None
    generation, slot, episode, best = next(episodes)
    redraw = True

    def request_redraw(*_):
        nonlocal redraw
        redraw = True

    def scroll(_, _dx, dy):
        mujoco.mjv_moveCamera(robot.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * dy, scene, camera)
        request_redraw()

    def keypress(_, key, _scan, action, _mods):
        nonlocal paused, speed, episode, playing_replay, hold_until
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key in (glfw.KEY_SPACE, glfw.KEY_P):
            paused = not paused
        elif key == glfw.KEY_F:
            speed = 3 if speed == 1 else 1
        elif key == glfw.KEY_R and finished and best is not None:
            motion = Motion(**{name: best[name] for name in Motion.__dataclass_fields__})
            episode = Episode(robot, motion)
            playing_replay = True
            paused = False
            hold_until = None
        request_redraw()

    glfw.set_key_callback(window, keypress)
    glfw.set_scroll_callback(window, scroll)
    glfw.set_framebuffer_size_callback(window, request_redraw)
    glfw.set_window_refresh_callback(window, request_redraw)
    glfw.set_window_iconify_callback(window, request_redraw)
    while not glfw.window_should_close(window):
        frame_start = perf_counter()
        glfw.poll_events()
        if glfw.window_should_close(window):
            break
        width, height = glfw.get_framebuffer_size(window)
        if glfw.get_window_attrib(window, glfw.ICONIFIED) or not (width and height):
            glfw.wait_events()
            continue
        active = not paused and not episode.done
        if active:
            episode.advance(speed * steps_for_frame(frames, FPS))
            frames += 1
            redraw = True
        if episode.done and not finished and not paused:
            if hold_until is None:
                hold_until = frame_start + 0.5
            if frame_start >= hold_until:
                try:
                    generation, slot, episode, best = next(episodes)
                except StopIteration as completed:
                    best = completed.value
                    finished = True
                hold_until = None
                redraw = True
        if redraw:
            mode = ("BEST REPLAY" if playing_replay else "TRAINING COMPLETE" if finished
                    else f"Generation {generation}/{generations} | Candidate {slot}/{population}")
            draw(window, context, camera, options, scene, robot, episode, best,
                 width, height, mode, speed, paused)
            redraw = False
        if paused or (finished and episode.done):
            glfw.wait_events()
        else:
            sleep(max(0, 1 / FPS - (perf_counter() - frame_start)))


def draw(window, context, camera, options, scene, robot, episode, best, width, height, mode, speed, paused):
    viewport = mujoco.MjrRect(0, 0, width, height)
    mujoco.mjv_updateScene(robot.model, robot.data, options, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
    mujoco.mjr_render(viewport, scene, context)
    trial = episode.result()
    state = robot.observe()
    if paused:
        status = "Paused"
    elif episode.done:
        status = ("Stable landing" if trial["stable_landing"] else
                  "Fell" if trial["fallen"] else "Landing criteria unmet")
    elif state["t_s"] < TAKEOFF:
        status = "Crouch and settle"
    elif episode.air_steps:
        status = "Airborne"
    elif episode.landed:
        status = "Touchdown and settle"
    else:
        status = "Extend and tuck"
    best_text = "Awaiting a stable landing"
    if best is not None:
        best_text = f"#{best['trial']}: {best['clearance_mm']:.1f} mm / {best['flight_ms']} ms"
    mujoco.mjr_overlay(
        mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
        "Jump training\nStatus\nSim time\nTire clearance\nAirtime\n"
        "Body COM rise\nTire contact L / R\nStable on ground\nBest landed trial",
        f"{mode}\n{status}\n{state['t_s']:.2f} s ({speed}x)\n{trial['clearance_mm']:.1f} mm\n"
        f"{trial['flight_ms']} ms\n{trial['com_rise_mm']:.1f} mm\n"
        f"{state['left_contact']} / {state['right_contact']}\n{trial['settled_ms']} ms\n{best_text}",
        context,
    )
    mujoco.mjr_overlay(
        mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
        "Space Pause   F Speed   Scroll Zoom   R Replay best after training   Esc Exit", "", context,
    )
    glfw.swap_buffers(window)
