"""Load a MuJoCo model and run, sweep, or view it.

Example:
    >>> import mujoco_toolbox as mjtb
    >>> rec = mjtb.Simulation("robot.xml").run(duration=5, render=True)
    >>> rec.data["qpos"].shape  # (captures, nq)
    >>> rec.save("robot.mp4")
"""

from __future__ import annotations

import os
import re
import warnings
from contextlib import contextmanager, nullcontext
from copy import copy
from pathlib import Path
from typing import TYPE_CHECKING, Any, Self, TypeAlias

import mujoco
import numpy as np
from mujoco.batch import DATA_FIELDS
from tqdm.auto import tqdm

from ._rendering import frame_renderer
from .errors import SimulationError, SimulationWarning
from .recording import Recording
from .viewer import Viewer, step_finisher

if TYPE_CHECKING:
    from collections.abc import Callable, Generator, Iterable, Mapping

    from numpy.typing import ArrayLike

    from .controllers import Controller

CaptureSpec: TypeAlias = "Iterable[str] | str"
"""``MjData`` field names to capture, or ``"all"`` for every numeric field."""

DEFAULT_CAPTURE: frozenset[str] = frozenset(
    {"qpos", "qvel", "act", "qacc", "xpos", "xquat", "xmat", "ctrl", "sensordata"}
)
"""``MjData`` fields :meth:`Simulation.run` captures unless told otherwise."""

Source: TypeAlias = "str | os.PathLike[str] | mujoco.MjSpec"
"""A model file path, an MJCF/URDF string (a document or bare elements such as ``<asset>``), or an ``MjSpec``."""

_MAX_UNOBSERVED_STEPS = 100

# MuJoCo resets the data when it counts any of these: BADQPOS, BADQVEL, BADQACC.
_INVALID_STATES = slice(mujoco.mjtWarning.mjWARN_BADQPOS.value, mujoco.mjtWarning.mjWARN_BADQACC.value + 1)
_UNSTABLE = "The simulation became unstable; try a smaller timestep."

_COMMENT = re.compile(r"<!--.*?(?:-->|\Z)", re.DOTALL)


def _root_tag(xml: str) -> str | None:
    match = re.search(r"<(\w+)", _COMMENT.sub("", xml))
    return match and match[1]


def _require_stable(invalid_states: memoryview) -> None:
    if any(invalid_states):
        raise SimulationError(_UNSTABLE)


@contextmanager
def _shared_namespace() -> Generator[None, None, None]:
    """Silence MuJoCo's empty-prefix warning, and its console copy of the Python warnings it raises."""
    previous = mujoco.get_mju_user_warning()
    mujoco.set_mju_user_warning(lambda _message: None)
    try:
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", "Attaching a spec with an empty prefix", UserWarning)
            yield
    finally:
        mujoco.set_mju_user_warning(previous)


def _load(source: Source, meshdir: str) -> tuple[mujoco.MjSpec, str | None]:
    """One source as an ``MjSpec``, plus its file path if it came from a file."""
    if isinstance(source, mujoco.MjSpec):
        return source.copy(), None
    path = None
    text = os.fspath(source).removeprefix("\ufeff")
    if text.lstrip().startswith("<"):
        root = _root_tag(text)
        spec = mujoco.MjSpec.from_string(text if root in ("mujoco", "robot") else f"<mujoco>{text}</mujoco>")
    elif Path(text).is_file():
        root, path = _root_tag(Path(text).read_text("utf-8", errors="replace")), str(Path(text).resolve())
        spec = mujoco.MjSpec.from_file(text)
    else:
        msg = f"Model file not found: {text}"
        raise FileNotFoundError(msg)
    if root == "robot":
        spec.meshdir = spec.meshdir or str(Path(meshdir).resolve())
        spec.compiler.balanceinertia = True
    return spec, path


class _Captures:
    """``MjData`` fields copied at chosen moments, at most ``rows`` times."""

    def __init__(self, data: mujoco.MjData, keys: list[str], rows: int) -> None:
        self._data = data
        self._live = {k: v for k in keys if k in DATA_FIELDS and isinstance(v := getattr(data, k), np.ndarray)}
        self._fixed = {k: np.empty((rows, *v.shape), v.dtype) for k, v in self._live.items()}
        self._varying: dict[str, list[np.ndarray]] = {k: [] for k in keys if k not in self._live}
        self.times: list[float] = []

    def add(self) -> None:
        for key, value in self._live.items():
            self._fixed[key][len(self.times)] = value
        for key, values in self._varying.items():
            values.append(np.array(getattr(self._data, key)))
        self.times.append(self._data.time)

    def arrays(self) -> dict[str, np.ndarray | list[np.ndarray]]:
        """Each field stacked along time, or a list if its size changed."""
        n = len(self.times)
        out: dict[str, np.ndarray | list[np.ndarray]] = {k: v[:n] for k, v in self._fixed.items()}
        for key, values in self._varying.items():
            try:
                out[key] = np.stack(values[:n]) if n else np.array([getattr(self._data, key)])[:0]
            except ValueError:
                out[key] = values[:n]
        return out


class Simulation:
    """A MuJoCo model with its physics settings, ready to run, sweep, or view.

    Sources are merged in order into one model with a shared namespace, so a
    robot, a scene, and shared ``<asset>`` snippets can be given separately.
    Names must be unique across sources.

    Example:
        >>> sim = Simulation("robot.urdf", "scene.xml", meshdir="meshes/", controller=mjtb.sin(amplitude=0.5))
        >>> sim.run(duration=5, render=True).save("robot.mp4")

    Args:
        *sources: Model files, XML strings, or ``MjSpec`` objects (copied) to merge.
        meshdir: Mesh directory for URDF sources that set none.
        timestep: Physics timestep in seconds. Defaults to the model's.
        gravity: Gravity vector. Defaults to the model's.
        controller: Callback ``f(model, data)`` called every step, such as
            ``mjtb.sin(amplitude=0.5)``.
        initial_conditions: ``MjData`` values applied after every reset,
            e.g. ``{"qpos": [...]}``.
        keyframe: Keyframe name or index to reset to.

    Raises:
        ValueError: If no source is given, a source is invalid, or an initial condition is not an ``MjData`` field.
        FileNotFoundError: If a model file does not exist.
        TypeError: If ``controller`` is not callable.
        KeyError: If ``keyframe`` names no keyframe.
        IndexError: If ``keyframe`` is an index out of range.

    """

    def __init__(
        self,
        *sources: Source,
        meshdir: str = "meshes/",
        timestep: float | None = None,
        gravity: Iterable[float] | None = None,
        controller: Controller | None = None,
        initial_conditions: Mapping[str, Any] | None = None,
        keyframe: int | str | None = None,
    ) -> None:
        if not sources:
            msg = "At least one model file, XML string, or MjSpec is required."
            raise ValueError(msg)
        if controller is not None and not callable(controller):
            msg = "controller must be a callable f(model, data)."
            raise TypeError(msg)

        loaded = [_load(source, meshdir) for source in sources]
        merged = loaded[0][0]
        with _shared_namespace():
            for spec, _ in loaded[1:]:
                merged.attach(spec, frame=merged.worldbody.add_frame(), prefix="")
            self._model = merged.compile()
        self._path = loaded[0][1] if len(loaded) == 1 else None
        #: The merged model, for editing: ``Simulation(sim.spec)`` compiles a fresh copy.
        self.spec: mujoco.MjSpec = merged
        self._data = mujoco.MjData(self._model)
        self._viewer: Viewer | None = None
        self._resolution = self._model.vis.global_.offwidth, self._model.vis.global_.offheight

        if timestep is not None:
            self.timestep = timestep
        if gravity is not None:
            self.gravity = gravity
        #: Callback ``f(model, data)`` called every step, or ``None``.
        self.controller = controller
        if keyframe is not None:
            self._model.key(keyframe)
        #: Keyframe name or index to reset to, or ``None``.
        self.keyframe = keyframe
        #: ``MjData`` values applied after every reset.
        self.initial_conditions = dict(initial_conditions or {})
        if invalid := sorted(k for k in self.initial_conditions if not hasattr(self._data, k)):
            msg = f"Initial conditions name unknown MjData fields: {', '.join(invalid)}."
            raise ValueError(msg)

    def __repr__(self) -> str:
        m = self._model
        controller = getattr(self.controller, "__name__", self.controller)
        return (
            f"Simulation(bodies={m.nbody}, joints={m.njnt}, actuators={m.nu}, "
            f"timestep={self.timestep:g}, controller={controller})"
        )

    @property
    def xml(self) -> str:
        """The merged model as MJCF."""
        with _shared_namespace():
            return self.spec.to_xml()

    @property
    def model(self) -> mujoco.MjModel:
        """The compiled ``MjModel``."""
        return self._model

    @property
    def data(self) -> mujoco.MjData:
        """The live ``MjData`` stepped by :meth:`run`, :meth:`settle`, and the viewer."""
        return self._data

    @property
    def timestep(self) -> float:
        """Physics timestep in seconds."""
        return self._model.opt.timestep

    @timestep.setter
    def timestep(self, value: float) -> None:
        if value <= 0:
            msg = "timestep must be positive."
            raise ValueError(msg)
        self._model.opt.timestep = self.spec.option.timestep = value

    @property
    def gravity(self) -> np.ndarray:
        """Gravity vector ``(x, y, z)``."""
        return self._model.opt.gravity

    @gravity.setter
    def gravity(self, values: Iterable[float]) -> None:
        vector = np.asarray(values, dtype=float)
        if vector.shape != (3,):
            msg = "gravity must be a 3D vector."
            raise ValueError(msg)
        self._model.opt.gravity = self.spec.option.gravity = vector

    def _reset(self) -> None:
        if self._viewer is not None and self._viewer.running:
            msg = "Close the viewer first; both step the same data."
            raise SimulationError(msg)
        m, d = self._model, self._data
        if self.keyframe is None:
            mujoco.mj_resetData(m, d)
        else:
            mujoco.mj_resetDataKeyframe(m, d, m.key(self.keyframe).id)
        for key, value in self.initial_conditions.items():
            setattr(d, key, value)

    def _schedule(self, duration: float, capture_rate: float, capture: CaptureSpec) -> tuple[int, int, list[str]]:
        """Steps to simulate, steps between captures, and the fields to capture."""
        if duration < 0:
            msg = "duration must be non-negative."
            raise ValueError(msg)
        if capture_rate <= 0:
            msg = "capture_rate must be positive."
            raise ValueError(msg)
        d = self._data
        if capture == "all":
            keys = [k for k in dir(d) if not k.startswith("_") and isinstance(getattr(d, k), np.ndarray | int | float)]
        else:
            keys = [capture] if isinstance(capture, str) else sorted(capture)
            if invalid := [k for k in keys if not isinstance(getattr(d, k, None), np.ndarray | int | float)]:
                msg = f"Cannot capture {', '.join(invalid)}: not numeric MjData fields."
                raise ValueError(msg)
        return round(duration / self.timestep), max(1, round(1 / (capture_rate * self.timestep))), keys

    def run(  # noqa: C901
        self,
        duration: float = 10,
        *,
        capture: CaptureSpec = DEFAULT_CAPTURE,
        capture_rate: float = 100,
        render: bool = False,
        fps: float = 30,
        resolution: tuple[int, int] | None = None,
        camera: str | int = -1,
        record_when: Callable[[mujoco.MjData], bool] | None = None,
    ) -> Recording:
        """Simulate ``duration`` seconds from a reset and record what happened.

        Ctrl-C stops the run early and returns what it captured, with a warning.

        Example:
            >>> rec = sim.run(5, render=True, record_when=lambda d: d.time > 1)

        Args:
            duration: Simulated seconds.
            capture: ``MjData`` fields to record, or ``"all"``.
            capture_rate: Captures per simulated second, rounded to a whole
                number of timesteps apart.
            render: Render frames offscreen, on background threads.
            fps: Frames per simulated second, rounded like ``capture_rate``.
            resolution: Frame size ``(width, height)``. Defaults to the
                model's ``<visual><global offwidth offheight>``.
            camera: Camera name or id. Defaults to the free camera.
            record_when: Predicate on ``MjData``; only steps where it returns
                ``True`` are captured and rendered.

        Returns:
            The :class:`~mujoco_toolbox.recording.Recording` of this run.

        Raises:
            ValueError: If a setting is out of range.
            SimulationError: If the run fails or becomes unstable, with what it
                captured so far as ``recording``, or if the viewer is open.

        """
        steps, capture_every, keys = self._schedule(duration, capture_rate, capture)
        if fps <= 0:
            msg = "fps must be positive."
            raise ValueError(msg)
        self._reset()
        m, d, control = self._model, self._data, self.controller
        invalid_states = d.warning.number[_INVALID_STATES].data  # live view
        render_every = max(1, round(1 / (fps * self.timestep)))
        w, h = resolution or self._resolution
        captures = _Captures(d, keys, steps // capture_every + 1)
        frames = np.empty((steps // render_every + 1 if render else 0, h, w, 3), dtype=np.uint8)
        frame_times: list[float] = []

        def recording() -> Recording:
            return Recording(
                model=copy(m),
                time=np.array(captures.times),
                data=captures.arrays(),
                frames=frames[: len(frame_times)] if render else None,
                frame_times=np.array(frame_times) if render else None,
                fps=1 / (render_every * self.timestep),
            )

        vis = m.vis.global_
        vis.offwidth, vis.offheight = max(w, vis.offwidth), max(h, vis.offheight)
        finish_step = step_finisher(m)
        if control is not None or record_when is not None:
            observed_every = [1]
        else:
            observed_every = [capture_every, render_every] if render else [capture_every]
        step = 0
        try:
            with (
                frame_renderer(m, camera, frames, frame_times) if render else nullcontext() as render_frame,
                tqdm(total=steps, desc="Simulation", unit=" steps", leave=False, disable=None) as progress,
            ):
                while step < steps:
                    mujoco.mj_step1(m, d)
                    _require_stable(invalid_states)
                    if control is not None:
                        control(m, d)
                    if record_when is None or record_when(d):
                        if step % capture_every == 0:
                            captures.add()
                        if render_frame is not None and step % render_every == 0:
                            render_frame(d)
                    finish_step(m, d)
                    step += 1
                    unobserved = min(steps - step, _MAX_UNOBSERVED_STEPS, *(-step % every for every in observed_every))
                    if unobserved:
                        mujoco.mj_step(m, d, nstep=unobserved)
                        step += unobserved
                    progress.update(1 + unobserved)
                _require_stable(invalid_states)
        except KeyboardInterrupt:
            msg = f"Simulation interrupted after {step * self.timestep:g}s; returning what it captured."
            warnings.warn(msg, SimulationWarning, stacklevel=2)
        except Exception as e:
            msg = f"Simulation failed after {step * self.timestep:g}s: {e}"
            raise SimulationError(msg, recording()) from e
        return recording()

    def settle(self, *, tol: float = 1e-3, window: float = 0.1, max_time: float = 10) -> Self:
        """Let the model come to rest, and start every later run from there.

        Simulates from a reset without the controller until every ``|qvel|``
        stays below ``tol`` for ``window`` seconds, then stores the resulting
        ``qpos``, ``qvel`` and ``act`` in :attr:`initial_conditions`.

        Example:
            >>> sim.settle().run(render=True)

        Returns:
            The simulation, for chaining.

        Raises:
            SimulationError: If the simulation becomes unstable, or the viewer is open.

        """
        self._reset()
        m, d = self._model, self._data
        invalid_states = d.warning.number[_INVALID_STATES].data  # live view
        needed, still = max(1, round(window / self.timestep)), 0
        for _ in range(round(max_time / self.timestep)):
            mujoco.mj_step(m, d)
            _require_stable(invalid_states)
            still = still + 1 if np.abs(d.qvel).max(initial=0) < tol else 0
            if still >= needed:
                break
        else:
            warnings.warn(
                f"Model did not settle within {max_time}s; using its last state.", SimulationWarning, stacklevel=2
            )
        self.initial_conditions |= {"qpos": d.qpos.copy(), "qvel": d.qvel.copy(), "act": d.act.copy()}
        return self

    def sweep(  # noqa: C901
        self,
        values: Mapping[str, ArrayLike],
        duration: float = 10,
        *,
        capture: CaptureSpec = DEFAULT_CAPTURE,
        capture_rate: float = 100,
        nthread: int = 0,
    ) -> list[Recording]:
        """Run one copy of the simulation per row of ``values``, in parallel.

        Copies run on MuJoCo's batch thread pool. Python controllers cannot
        run there; give a constant ``ctrl`` in ``values`` instead.

        Example:
            >>> earth, moon = sim.sweep({"opt.gravity": [[0, 0, -9.81], [0, 0, -1.62]]}, duration=2)
            >>> moon.data["qpos"]

        Args:
            values: Per-copy values, each with the number of copies as its first
                axis. Keys are ``MjData`` state fields (``qpos``, ``qvel``,
                ``ctrl``, ...) or ``MjModel`` fields (``body_mass``,
                ``opt.gravity``, ...) other than ``opt.timestep``.
            duration: Simulated seconds.
            capture: ``MjData`` fields to record, or ``"all"``. Fields that
                vary in size are skipped.
            capture_rate: Captures per simulated second, rounded to a whole
                number of timesteps apart.
            nthread: Worker threads. ``0`` uses one per CPU.

        Returns:
            One :class:`~mujoco_toolbox.recording.Recording` per copy, in order.

        Raises:
            ValueError: If ``values`` is empty, sets ``opt.timestep``, or has
                mismatched shapes.
            SimulationError: If a controller is set, or a copy fails or becomes unstable.

        """
        import mujoco.batch  # noqa: PLC0415

        if self.controller is not None:
            msg = "sweep() cannot call Python controllers; give a constant 'ctrl' in values instead."
            raise SimulationError(msg)
        if "opt.timestep" in values:
            msg = "sweep() cannot vary opt.timestep; run one Simulation per timestep instead."
            raise ValueError(msg)
        arrays = {k: np.asarray(v) for k, v in values.items()}
        if len(sizes := {len(a) for a in arrays.values()}) != 1:
            msg = "sweep() needs values that all share the same number of copies."
            raise ValueError(msg)
        (copies,) = sizes
        steps, capture_every, keys = self._schedule(duration, capture_rate, capture)

        try:
            b = mujoco.batch.Batch(self._model, copies, nthread, persistent=True)
            model_keys = arrays.keys() & mujoco.batch.MODEL_FIELDS
            for k in model_keys:
                field = b.expand(k)
                field[...] = arrays[k].reshape(field.shape)
            if model_keys:
                b.set_const()
            keyframe = -1 if self.keyframe is None else self._model.key(self.keyframe).id
            b.reset(keyframe=keyframe, stage=mujoco.mjtStage.mjSTAGE_NONE.value)
            for k, value in self.initial_conditions.items():
                b.bind(k)[...] = value
            for k in arrays.keys() - model_keys:
                field = b.bind(k)
                field[...] = arrays[k].reshape(field.shape)
            b.forward(stage=mujoco.mjtStage.mjSTAGE_VEL.value)

            bound = {k: b.bind(k) for k in ["time", *keys] if k in mujoco.batch.DATA_FIELDS}
            captures = len(range(0, steps, capture_every))
            out = {k: np.empty((copies, captures, *v.shape[1:]), v.dtype) for k, v in bound.items()}
            for i in range(captures):
                if i:
                    b.step(nstep=capture_every, stage=mujoco.mjtStage.mjSTAGE_VEL.value)
                for k, v in bound.items():
                    out[k][:, i] = v
        except mujoco.batch.SimulationError as e:
            msg = f"Sweep copies {list(e.ids)} failed."
            raise SimulationError(msg) from e

        data = mujoco.MjData(self._model)
        if unstable := [i for i in range(copies) if b.get_data(i, data).warning.number[_INVALID_STATES].any()]:
            msg = f"Sweep copies {unstable} failed: {_UNSTABLE}"
            raise SimulationError(msg)

        times = out["time"]
        models = [b.get_model(i) for i in range(copies)] if model_keys else [copy(self._model)] * copies
        return [
            Recording(model=models[i], time=times[i], data={k: v[i] for k, v in out.items() if k in keys})
            for i in range(copies)
        ]

    def launch(self, *, show_menu: bool = True) -> Viewer:
        """Reset, then open an interactive viewer that runs in real time.

        Close the window, press ESC or Q, or call :meth:`Viewer.close
        <mujoco_toolbox.viewer.Viewer.close>` to stop.

        Example:
            >>> with mjtb.Simulation("arm.xml").launch(show_menu=False) as viewer:
            ...     for q in trajectory:
            ...         viewer.set(qpos=q)

        Args:
            show_menu: Show the viewer's side panels.

        Returns:
            A :class:`~mujoco_toolbox.viewer.Viewer` for the window.

        Raises:
            SimulationError: If a viewer is already open.

        """
        self._reset()
        self._viewer = Viewer(self, show_menu=show_menu)
        return self._viewer

    def studio(self, *, hot_reload: bool = False, web: bool = False, port: int = 0) -> None:
        """Reset, then open the model in MuJoCo Studio until it closes.

        Studio runs its own physics; :attr:`controller` is not called. The
        browser viewer listens on every network interface without
        authentication, so anyone who can reach ``port`` can connect.

        Args:
            hot_reload: Reload the model when its file changes. Needs a
                simulation loaded from one model file, which Studio then loads
                as written, without this simulation's settings.
            web: Serve the browser viewer instead of opening a native window.
            port: Browser viewer port. ``0`` picks the first free port from 8080.

        Raises:
            ValueError: If ``hot_reload`` is set without a single model file.
            SimulationError: If the viewer is open.

        """
        if hot_reload and self._path is None:
            msg = "hot_reload needs a Simulation loaded from a single model file."
            raise ValueError(msg)
        from mujoco.studio import app, launch_passive, viewer_protocol  # noqa: PLC0415

        self._reset()
        config = viewer_protocol.ViewerConfig(
            gfx="web" if web else "", http_port=port, hot_reload="model" if hot_reload else ""
        )
        plugins = [app.App(), *app.SIM_PLUGINS]
        if hot_reload:
            launch_passive.run(config, model_path=self._path, plugins=plugins)
        else:
            launch_passive.run(config, model=self._model, data=self._data, plugins=plugins)
