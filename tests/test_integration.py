"""End-to-end scenarios on the scenes in ``tests/scenes``, against real physics and rendering."""

import shutil
import socket
import subprocess
import sys
import time
import urllib.request
from contextlib import suppress
from itertools import count
from pathlib import Path

import imageio.v3 as iio
import mujoco
import numpy as np
import pytest
from helpers import DROPPED_BOX, MODELS, SCENES, fake_rendering

import mujoco_toolbox as mjtb

PENDULUM, SLIDER, ARM, TOWER = (SCENES / f"{name}.xml" for name in ("pendulum", "slider", "arm", "tower"))
FALLING = '<mujoco><worldbody><body name="ball" pos="0 0 100"><freejoint/><geom size=".1"/></body></worldbody></mujoco>'
UNSTABLE = """
<mujoco><worldbody><body><joint type="slide" stiffness="-1e7"/><geom size=".1"/></body></worldbody></mujoco>
"""
INTEGRATORS = [
    mujoco.mjtIntegrator.mjINT_EULER,
    mujoco.mjtIntegrator.mjINT_RK4,
    mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
]


def continuation(sim: mjtb.Simulation, steps: int) -> np.ndarray:
    """``qpos`` before each of the next ``steps`` steps of a copy of the live state."""
    m, d = sim.model, mujoco.MjData(sim.model)
    for field in ("qpos", "qvel", "act", "ctrl"):
        setattr(d, field, getattr(sim.data, field))
    out = []
    for _ in range(steps):
        out.append(d.qpos.copy())
        mujoco.mj_step(m, d)
    return np.array(out)


def test_free_fall_matches_analytic_solution_on_every_planet() -> None:
    gravity = np.array([-9.81, -3.71, -1.62])
    sweep = mjtb.Simulation(FALLING, timestep=1e-3).sweep({"opt.gravity": [[0, 0, g] for g in gravity]}, 2)
    for rec, g in zip(sweep, gravity, strict=True):
        np.testing.assert_allclose(rec.body("ball", "xpos")[:, 2], 100 + g * rec.time**2 / 2, atol=0.02)
        np.testing.assert_allclose(rec.data["qvel"][:, 2], g * rec.time, atol=1e-6)


@pytest.mark.parametrize("integrator", INTEGRATORS, ids=lambda i: i.name)
@pytest.mark.parametrize("scene", [PENDULUM, SLIDER, ARM, TOWER], ids=lambda p: p.stem)
def test_run_sweep_and_mj_step_agree(scene: Path, integrator: mujoco.mjtIntegrator) -> None:
    sim = mjtb.Simulation(scene)
    sim.model.opt.integrator = integrator
    sim.initial_conditions["ctrl"] = np.full(sim.model.nu, 0.3)
    run = sim.run(1, capture_rate=1 / sim.timestep)
    (copy,) = sim.sweep({"qvel": np.zeros((1, sim.model.nv))}, 1, capture_rate=1 / sim.timestep)
    for field in mjtb.DEFAULT_CAPTURE:
        np.testing.assert_allclose(run.data[field], copy.data[field], atol=1e-9, err_msg=field)
    sim._reset()
    np.testing.assert_allclose(run.data["qpos"], continuation(sim, len(run.time)), atol=1e-9)


def test_pendulum_conserves_energy_under_rk4() -> None:
    sim = mjtb.Simulation(PENDULUM)
    sim.model.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    energy = sim.run(10, capture={"energy"}).data["energy"].sum(axis=1)
    np.testing.assert_allclose(energy, energy[0], atol=1e-3)


@pytest.mark.parametrize(
    "start",
    [
        {"initial_conditions": {"qvel": [1.0]}},
        {"initial_conditions": {"act": [1.0]}},
        {"initial_conditions": {"ctrl": [1.0]}},
        {"keyframe": "moving"},
    ],
    ids=["qvel", "act", "ctrl", "keyframe"],
)
def test_settled_model_stays_at_rest(start: dict) -> None:
    sim = mjtb.Simulation(SLIDER, **start).settle()
    rec = sim.run(1)
    assert np.abs(rec.data["qvel"]).max() < 1e-2
    (copy,) = sim.sweep({"opt.gravity": [[0, 0, -9.81]]}, 1)
    np.testing.assert_allclose(copy.data["qpos"], rec.data["qpos"], atol=1e-9)


def test_run_after_settle_continues_the_settled_state() -> None:
    sim = mjtb.Simulation(TOWER).settle()
    expected = continuation(sim, 250)
    rec = sim.run(0.5, capture_rate=500)
    np.testing.assert_allclose(rec.data["qpos"], expected, atol=1e-6)
    heights = [rec.body(name, "xpos")[-1, 2] for name in ("bottom", "middle", "top")]
    np.testing.assert_allclose(heights, [0.1, 0.3, 0.5], atol=5e-3)


def test_unstable_simulation_raises_and_keeps_earlier_data() -> None:
    sim = mjtb.Simulation(UNSTABLE, initial_conditions={"qpos": [0.01]})
    with pytest.raises(mjtb.SimulationError, match=r"after 0\.\d+s: .*unstable.*timestep") as error:
        sim.run(1, capture_rate=500)
    rec = error.value.recording
    assert rec is not None
    assert len(rec.time) > 1
    assert (np.diff(rec.time) > 0).all()
    with pytest.raises(mjtb.SimulationError, match="unstable"):
        sim.settle()


def test_unstable_first_step_raises() -> None:
    with pytest.raises(mjtb.SimulationError, match="unstable"):
        mjtb.Simulation(UNSTABLE, initial_conditions={"qpos": [1e9]}).run(0.002)


def test_corrupted_state_adds_no_sample_from_the_reset() -> None:
    def corrupt(_model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if data.time > 0.05:
            data.qpos[0] = np.nan

    with pytest.raises(mjtb.SimulationError, match="unstable") as error:
        mjtb.Simulation(ARM, controller=corrupt).run(1, capture_rate=500)
    assert error.value.recording is not None
    assert (np.diff(error.value.recording.time) > 0).all()


def test_interrupted_run_returns_what_it_captured() -> None:
    def interrupt(_model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if data.time > 0.095:
            raise KeyboardInterrupt

    with pytest.warns(mjtb.SimulationWarning, match=r"interrupted after 0\.096s"):
        rec = mjtb.Simulation(ARM, controller=interrupt).run(1)
    np.testing.assert_allclose(rec.time, np.arange(10) / 100, atol=1e-9)
    assert len(rec.data["qpos"]) == 10


def test_renderer_failure_raises_simulation_error(monkeypatch: pytest.MonkeyPatch) -> None:
    def no_display(*_args: object, **_kwargs: object) -> None:
        msg = "no display"
        raise RuntimeError(msg)

    monkeypatch.setattr("mujoco_toolbox._rendering.gl_context_type", lambda: no_display)
    with pytest.raises(mjtb.SimulationError, match="no display"):
        mjtb.Simulation(ARM).run(0.1, render=True)


def test_rendering_error_keeps_the_frames_before_it(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_rendering(monkeypatch)
    frames = count()

    def lose_context(*_: object) -> None:
        if next(frames) == 5:
            msg = "context lost"
            raise RuntimeError(msg)

    monkeypatch.setattr(mujoco, "mjr_render", lose_context)
    with pytest.raises(mjtb.SimulationError, match="context lost") as error:
        mjtb.Simulation(FALLING).run(1, render=True, fps=50, resolution=(8, 6))
    rec = error.value.recording
    assert rec is not None
    np.testing.assert_allclose(rec.frame_times[:5], np.arange(5) / 50, atol=1e-9)
    assert len(rec.frames) == len(rec.frame_times)


def test_interrupted_run_keeps_every_submitted_frame(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_rendering(monkeypatch)

    def interrupt(_model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if data.time > 0.095:
            raise KeyboardInterrupt

    with pytest.warns(mjtb.SimulationWarning, match="interrupted"):
        rec = mjtb.Simulation(ARM, controller=interrupt).run(1, render=True, fps=100, resolution=(8, 6))
    np.testing.assert_allclose(rec.frame_times, np.arange(10) / 100, atol=1e-9)
    np.testing.assert_array_equal(rec.frames[:, 0, 0, 0], np.arange(10))


@pytest.mark.parametrize("integrator", INTEGRATORS, ids=lambda i: i.name)
@pytest.mark.parametrize("rate", [3, 100])
def test_unobserved_steps_do_not_change_the_run(integrator: mujoco.mjtIntegrator, rate: float) -> None:
    sim = mjtb.Simulation(TOWER)
    sim.model.opt.integrator = integrator
    batched = sim.run(1, capture_rate=rate)
    stepwise = sim.run(1, capture_rate=rate, record_when=lambda _d: True)
    np.testing.assert_array_equal(batched.time, stepwise.time)
    for field in mjtb.DEFAULT_CAPTURE:
        np.testing.assert_array_equal(batched.data[field], stepwise.data[field], err_msg=field)


def test_recordings_keep_the_model_they_ran() -> None:
    sim = mjtb.Simulation(FALLING)
    run = sim.run(0.1)
    copies = sim.sweep({"opt.gravity": [[0, 0, -5], [0, 0, -1.62]]}, 0.1)
    sim.gravity = [0, 0, 0]
    assert [rec.model.opt.gravity[2] for rec in (run, *copies)] == [-9.81, -5, -1.62]


def test_sweep_names_unstable_copies() -> None:
    with pytest.raises(mjtb.SimulationError, match=r"\[0, 2\].*unstable"):
        mjtb.Simulation(UNSTABLE, gravity=[0, 0, 0]).sweep({"qpos": [0.01, 0, 1e9]}, 0.1)


def test_arm_servos_from_keyframe_to_target() -> None:
    def reach(_model: mujoco.MjModel, data: mujoco.MjData) -> None:
        data.ctrl[:] = [0.2, 0.4]

    sim = mjtb.Simulation(ARM, keyframe="home", gravity=[0, 0, 0], controller=reach)
    rec = sim.run(5)
    np.testing.assert_allclose(rec.data["qpos"][0], [0.5, -1])
    np.testing.assert_allclose(rec.data["qpos"][-1], [0.2, 0.4], atol=1e-2)
    np.testing.assert_array_equal(rec.data["sensordata"][:, 0], rec.data["qpos"][:, 0])


def test_signal_controllers_drive_only_their_actuators() -> None:
    sim = mjtb.Simulation(ARM, controller=mjtb.sin(amplitude=0.5, frequency=2, actuators=[1], delay=0.25))
    rec = sim.run(1)
    expected = np.where(rec.time < 0.25, 0, 0.5 * np.sin(4 * np.pi * rec.time))
    np.testing.assert_allclose(rec.data["ctrl"], np.column_stack([np.zeros_like(expected), expected]), atol=1e-9)


def test_signal_controller_needs_actuators() -> None:
    with pytest.raises(mjtb.SimulationError, match="no actuators"):
        mjtb.Simulation(PENDULUM, controller=mjtb.sin(delay=1)).run(0.1)
    rec = mjtb.Simulation(PENDULUM, controller=mjtb.step(amplitude=0.3, axis=0)).run(0.1)
    assert rec.data["qpos"][-1, 0] == pytest.approx(0.3)


def test_controller_failure_reports_time_and_leaves_simulation_usable() -> None:
    def fail_late(_model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if data.time > 0.05:
            msg = "servo offline"
            raise OSError(msg)

    sim = mjtb.Simulation(ARM, controller=fail_late)
    with pytest.raises(mjtb.SimulationError, match=r"after 0\.05s: servo offline") as error:
        sim.run(1)
    assert isinstance(error.value.__cause__, OSError)
    assert error.value.recording is not None
    np.testing.assert_allclose(error.value.recording.time, np.arange(5) / 100, atol=1e-9)
    sim.controller = None
    assert len(sim.run(0.1).time) == 10


@pytest.mark.parametrize(
    ("timestep", "duration", "rate", "captures"),
    [(0.002, 1, 100, 100), (0.002, 1, 300, 250), (0.01, 0.29, 100, 29), (0.1, 0.7, 10, 7), (0.002, 1, 1000, 500)],
)
def test_captures_are_evenly_spaced_near_the_rate(timestep: float, duration: float, rate: float, captures: int) -> None:
    sim = mjtb.Simulation(FALLING, timestep=timestep)
    rec = sim.run(duration, capture_rate=rate)
    np.testing.assert_allclose(rec.time, np.arange(captures) * duration / captures, atol=1e-9)
    (copy,) = sim.sweep({"opt.gravity": [sim.gravity]}, duration, capture_rate=rate)
    np.testing.assert_allclose(copy.time, rec.time, atol=1e-9)


def test_coarse_timestep_runs_with_defaults() -> None:
    sim = mjtb.Simulation(FALLING, timestep=0.02)
    assert len(sim.run(1).time) == 50
    assert len(sim.sweep({"opt.gravity": [[0, 0, -1]]}, 1)[0].time) == 50


@pytest.mark.parametrize(("timestep", "fps"), [(0.002, 30), (0.01, 60), (0.05, 30)])
def test_playback_lasts_as_long_as_the_run(monkeypatch: pytest.MonkeyPatch, timestep: float, fps: float) -> None:
    fake_rendering(monkeypatch)
    rec = mjtb.Simulation(FALLING, timestep=timestep).run(2, render=True, fps=fps, resolution=(8, 6))
    assert rec.frames is not None
    assert len(rec.frames) / rec.fps == pytest.approx(2, abs=1 / rec.fps)


def test_sweep_accepts_one_value_per_copy() -> None:
    copies = mjtb.Simulation(SLIDER).sweep({"ctrl": [0, 0.5, 1]}, 5)
    np.testing.assert_allclose([c.data["qpos"][-1, 0] for c in copies], [0, 0.25, 0.5], atol=1e-3)


def test_sweep_rejects_rows_that_would_broadcast() -> None:
    sim = mjtb.Simulation(FALLING)
    with pytest.raises(ValueError, match=r"\(6,6\)"):
        sim.sweep({"qvel": np.arange(6)})


def test_sweep_rejects_timestep() -> None:
    with pytest.raises(ValueError, match="timestep"):
        mjtb.Simulation(FALLING).sweep({"opt.timestep": [0.001, 0.002]})


def test_sweep_mass_changes_response() -> None:
    sim = mjtb.Simulation(SLIDER, initial_conditions={"qvel": [1.0]})
    light, heavy = sim.sweep({"body_mass": [[0, 1], [0, 10]]}, 1)
    assert heavy.data["qpos"].max() > 2 * light.data["qpos"].max()


@pytest.mark.parametrize("name", ["run.npz", "run", "run.v1"])
def test_every_field_round_trips_through_npz(name: str, tmp_path: Path) -> None:
    rec = mjtb.Simulation(PENDULUM).run(0.5, capture="all")
    fixed = {k for k, v in rec.data.items() if isinstance(v, np.ndarray)}
    with np.load(rec.save_data(tmp_path / name)) as loaded:
        assert set(loaded.files) == fixed | {"time"}
        np.testing.assert_array_equal(loaded["time"], rec.time)
        np.testing.assert_array_equal(loaded["qpos"], rec.data["qpos"])


def test_time_can_be_captured_by_run_and_sweep() -> None:
    sim = mjtb.Simulation(PENDULUM)
    for rec in (sim.run(0.1, capture="time"), *sim.sweep({"qvel": [[0.0]]}, 0.1, capture="time")):
        np.testing.assert_array_equal(rec.data["time"], rec.time)


@pytest.mark.parametrize("kwargs", [{"duration": 0}, {"duration": 0.1, "record_when": lambda _d: False}])
def test_empty_recording_keeps_field_shapes(kwargs: dict) -> None:
    rec = mjtb.Simulation(ARM).run(**kwargs)
    assert rec.data["qpos"].shape == (0, 2)
    assert rec.body("fore", "xpos").shape == (0, 3)


def test_recordings_can_be_compared() -> None:
    sim = mjtb.Simulation(PENDULUM)
    assert sim.run(0.1) != sim.run(0.1)


def test_fragments_may_refer_to_earlier_sources() -> None:
    sim = mjtb.Simulation(
        PENDULUM,
        '<actuator><motor name="motor" joint="hinge"/></actuator>',
        '<sensor><jointpos joint="hinge"/></sensor>',
        '<worldbody><geom name="ground" type="plane" size="1 1 .1" material="grid"/></worldbody>',
        mjtb.WORLD_ASSETS,
        controller=mjtb.step(amplitude=5),
    )
    rec = sim.run(0.5)
    assert rec.data["ctrl"].shape[1] == rec.data["sensordata"].shape[1] == 1
    assert not np.allclose(rec.data["qpos"], mjtb.Simulation(PENDULUM).run(0.5).data["qpos"])


def test_merge_conflict_warns_once() -> None:
    with pytest.warns(UserWarning, match="keeping parent value") as caught:
        mjtb.Simulation(PENDULUM, '<option timestep="0.5"/>')
    assert len({str(w.message) for w in caught}) == len(caught) == 1


def test_robot_keeps_its_dynamics_inside_a_scene() -> None:
    alone = mjtb.Simulation(ARM, controller=mjtb.step(amplitude=0.5)).run(1)
    scene = mjtb.Simulation(ARM, TOWER, mjtb.glovebox(), controller=mjtb.step(amplitude=0.5)).run(1)
    np.testing.assert_allclose(scene.data["qpos"][:, :2], alone.data["qpos"], atol=1e-6)


def test_meshes_resolve_next_to_their_own_model(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    robot = tmp_path / "robot"
    (robot / "assets").mkdir(parents=True)
    shutil.copy(MODELS / "ur5" / "meshes" / "collision" / "base.stl", robot / "assets")
    (robot / "robot.xml").write_text(
        '<mujoco><compiler meshdir="assets"/><asset><mesh name="base" file="base.stl"/></asset>'
        '<worldbody><body name="robot"><geom type="mesh" mesh="base"/></body></worldbody></mujoco>'
    )
    monkeypatch.chdir(tmp_path)
    assert mjtb.Simulation(TOWER, "robot/robot.xml").model.nmesh == 1


def test_urdf_is_recognized_by_content_not_suffix(tmp_path: Path) -> None:
    path = shutil.copy(MODELS / "ur5" / "ur5.urdf", tmp_path / "ur5.xml")
    assert mjtb.Simulation(path, meshdir=str(MODELS / "ur5" / "meshes" / "collision")).model.nmesh > 0


@pytest.mark.parametrize(
    "prefix", ["<!DOCTYPE mujoco>", "\ufeff", '<?xml version="1.0"?><!-- <robot> --><!DOCTYPE mujoco>']
)
def test_xml_strings_may_have_a_prolog(prefix: str) -> None:
    assert mjtb.Simulation(prefix + FALLING).model.nbody == 2


def test_malformed_xml_string_is_not_taken_for_a_path() -> None:
    with pytest.raises(ValueError, match="XML"):
        mjtb.Simulation("<!-- unclosed" + "x" * 300)


def test_spec_and_xml_keep_setting_overrides() -> None:
    sim = mjtb.Simulation(FALLING, timestep=5e-4, gravity=[0, 0, -1.62])
    for copy in (mjtb.Simulation(sim.spec), mjtb.Simulation(sim.xml)):
        assert copy.timestep == sim.timestep
        np.testing.assert_array_equal(copy.gravity, sim.gravity)


def test_saved_xml_reproduces_the_run(tmp_path: Path) -> None:
    sim = mjtb.Simulation(ARM, TOWER)
    path = tmp_path / "merged.xml"
    path.write_text(sim.xml)
    np.testing.assert_allclose(mjtb.Simulation(path).run(1).data["qpos"], sim.run(1).data["qpos"], atol=1e-6)


def redness(frame: np.ndarray) -> int:
    pixels = frame.astype(int)
    return int((pixels[..., 0] > pixels[..., 1:].sum(axis=-1)).sum())


@pytest.mark.render
def test_settle_render_clip_save_pipeline(tmp_path: Path) -> None:
    rec = mjtb.Simulation(TOWER).settle().run(2, render=True, fps=10, camera="front")
    assert rec.frames is not None
    assert rec.frames.shape == (20, 64, 96, 3)
    assert redness(rec.frame_at(1)) > 50
    clip = rec.clip(0.5, 1.45)
    video = iio.imread(clip.save(tmp_path / "clip.mp4"))
    assert len(video) == len(clip.frames) == 10


@pytest.mark.render
def test_frames_match_the_mujoco_renderer(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("mujoco_toolbox._rendering.gl_context_type", lambda: mujoco.GLContext)
    sim = mjtb.Simulation(TOWER)
    rec = sim.run(0.5, render=True, fps=50, camera="front")
    sim._reset()
    m, d = sim.model, sim.data
    steps_per_frame = round(1 / (rec.fps * sim.timestep))
    with mujoco.Renderer(m, *rec.frames.shape[1:3]) as renderer:
        for frame in rec.frames:
            mujoco.mj_step1(m, d)
            renderer.update_scene(d, "front")
            np.testing.assert_allclose(frame.astype(int), renderer.render(), atol=1)
            mujoco.mj_step2(m, d)
            mujoco.mj_step(m, d, nstep=steps_per_frame - 1)


@pytest.mark.render
def test_unknown_camera_raises() -> None:
    with pytest.raises(mjtb.SimulationError, match="nope"):
        mjtb.Simulation(TOWER).run(0.1, render=True, camera="nope")


@pytest.mark.render
def test_camera_selects_the_view() -> None:
    sim = mjtb.Simulation(TOWER)
    front, away = (sim.run(0.1, render=True, camera=name).frame_at(0) for name in ("front", "away"))
    assert redness(front) > 50
    assert redness(away) == 0


@pytest.mark.render
def test_resolution_applies_to_one_run_only() -> None:
    sim = mjtb.Simulation(TOWER)
    large = sim.run(0.1, render=True, resolution=(320, 240))
    default = sim.run(0.1, render=True)
    assert large.frames is not None
    assert default.frames is not None
    assert large.frames.shape[1:3] == (240, 320)
    assert default.frames.shape[1:3] == (64, 96)


@pytest.mark.render
def test_record_when_keeps_only_the_impact() -> None:
    rec = mjtb.Simulation(DROPPED_BOX).run(1, render=True, resolution=(32, 24), record_when=lambda d: d.ncon > 0)
    assert rec.frame_times is not None
    assert rec.time[0] == pytest.approx(np.sqrt(2 * 0.4 / 9.81), abs=0.02)
    assert rec.frame_times[0] >= rec.time[0] - 0.01


@pytest.mark.window
def test_digital_twin_in_a_real_window() -> None:
    sim = mjtb.Simulation(ARM, gravity=[0, 0, 0], initial_conditions={"ctrl": [0.4, -0.6]})
    with sim.launch(show_menu=False) as viewer:
        deadline = time.perf_counter() + 20
        while sim.data.time < 0.1:
            assert viewer.running
            assert time.perf_counter() < deadline
            time.sleep(0.01)
        viewer.set(qpos=[0.4, -0.6], qvel=[0, 0])
        with viewer.lock:
            np.testing.assert_allclose(sim.data.qpos, [0.4, -0.6], atol=1e-3)
        viewer.close()
    assert len(sim.run(0.1).time) == 10


def test_studio_serves_the_browser_viewer() -> None:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    code = f"import mujoco_toolbox as mjtb; mjtb.Simulation({str(TOWER)!r}).studio(web=True, port={port})"
    server = subprocess.Popen(  # noqa: S603
        [sys.executable, "-c", code], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    try:
        for _ in range(60):
            assert server.poll() is None
            with suppress(OSError), urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=5) as page:
                assert page.status == 200
                break
            time.sleep(0.5)
        else:
            pytest.fail("Studio never answered.")
    finally:
        server.kill()
        server.wait()
