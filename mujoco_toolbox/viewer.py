"""Interactive viewer window that steps a simulation in real time."""

from __future__ import annotations

import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor, wait
from typing import TYPE_CHECKING, Self

import mujoco

from .errors import SimulationError

if TYPE_CHECKING:
    from collections.abc import Callable

    from numpy.typing import ArrayLike

    from .sim import Simulation

_FRAME_SECONDS = 1 / 60


def step_finisher(model: mujoco.MjModel) -> Callable[[mujoco.MjModel, mujoco.MjData], None]:
    """The function that completes a step begun by ``mj_step1``."""
    # mj_step2 does not support RK4.
    return mujoco.mj_step if model.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4 else mujoco.mj_step2


class Viewer:
    """A window opened by :meth:`Simulation.launch <mujoco_toolbox.sim.Simulation.launch>`.

    Physics runs in real time in a background thread, calling the simulation's
    controller every step. Leaving a ``with`` block waits for the window to
    close; an exception in the block closes it.

    Example:
        >>> with sim.launch() as viewer:
        ...     while viewer.running:
        ...         viewer.set(qpos=read_robot_joints())

    """

    def __init__(self, sim: Simulation, *, show_menu: bool) -> None:
        self.sim = sim
        #: Held while the viewer steps :attr:`sim.data <mujoco_toolbox.sim.Simulation.data>`;
        #: hold it to read a consistent snapshot.
        self.lock = threading.Lock()
        self._closing = threading.Event()
        executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mujoco-toolbox-viewer")
        self._future: Future[None] = executor.submit(self._run, show_menu=show_menu)
        executor.shutdown(wait=False)

    def _advance(self, steps: int) -> None:
        m, d, control = self.sim.model, self.sim.data, self.sim.controller
        if control is None:
            if steps:
                mujoco.mj_step(m, d, nstep=steps)
            return
        finish_step = step_finisher(m)
        for _ in range(steps):
            mujoco.mj_step1(m, d)
            control(m, d)
            finish_step(m, d)

    def _run(self, *, show_menu: bool) -> None:
        import glfw  # noqa: PLC0415
        import mujoco.viewer  # noqa: PLC0415

        m, d = self.sim.model, self.sim.data

        def key_callback(key: int) -> None:
            if key in (glfw.KEY_ESCAPE, glfw.KEY_Q):
                self._closing.set()

        try:
            with mujoco.viewer.launch_passive(
                m, d, show_left_ui=show_menu, show_right_ui=show_menu, key_callback=key_callback
            ) as window:
                owed_steps = 0.0
                deadline = time.perf_counter()
                while window.is_running() and not self._closing.is_set():
                    owed_steps += _FRAME_SECONDS / m.opt.timestep
                    whole_steps = int(owed_steps)
                    owed_steps -= whole_steps
                    with self.lock, window.lock():
                        self._advance(whole_steps)
                    window.sync()
                    now = time.perf_counter()
                    deadline = max(deadline + _FRAME_SECONDS, now)
                    time.sleep(deadline - now)
        except Exception as e:
            msg = "The viewer failed."
            raise SimulationError(msg) from e

    @property
    def running(self) -> bool:
        """Whether the window is still open."""
        return not self._future.done()

    def set(self, **fields: ArrayLike) -> None:
        """Write ``MjData`` fields of the live simulation, e.g. ``set(qpos=q)``.

        Raises:
            ValueError: If a name is not an ``MjData`` field.

        """
        d = self.sim.data
        if invalid := sorted(k for k in fields if not hasattr(d, k)):
            msg = f"Not MjData fields: {', '.join(invalid)}."
            raise ValueError(msg)
        with self.lock:
            for key, value in fields.items():
                setattr(d, key, value)

    def close(self) -> None:
        """Ask the window to close; :meth:`wait` blocks until it has."""
        self._closing.set()

    def wait(self, timeout: float | None = None) -> None:
        """Block until the window closes, re-raising viewer errors.

        Raises:
            SimulationError: If the viewer failed.
            TimeoutError: If ``timeout`` seconds pass first.

        """
        self._future.result(timeout)

    def __enter__(self) -> Self:
        return self

    def __exit__(self, exc_type: type[BaseException] | None, *args: object) -> None:
        if exc_type is None:
            self.wait()
        else:
            self.close()
            wait([self._future])
