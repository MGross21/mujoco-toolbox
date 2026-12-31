"""Offscreen rendering on background threads."""

from __future__ import annotations

import inspect
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
from itertools import cycle
from typing import TYPE_CHECKING

import mujoco
import numpy as np

if TYPE_CHECKING:
    from collections.abc import Callable, Generator

MUJOCO_DEFAULT_MAX_GEOM: int = inspect.signature(mujoco.Renderer).parameters["max_geom"].default

_FRAMES_IN_FLIGHT = 3


@dataclass(slots=True)
class _Slot:
    scene: mujoco.MjvScene
    pixels: np.ndarray
    stored: Future[None] | None = None

    def wait(self) -> None:
        if self.stored is not None:
            self.stored.result()


def _camera(model: mujoco.MjModel, camera: str | int) -> mujoco.MjvCamera:
    view = mujoco.MjvCamera()
    if camera == -1:
        mujoco.mjv_defaultFreeCamera(model, view)
    else:
        view.type = mujoco.mjtCamera.mjCAMERA_FIXED
        view.fixedcamid = model.camera(camera).id
    return view


@contextmanager
def frame_renderer(
    model: mujoco.MjModel, camera: str | int, frames: np.ndarray, times: list[float]
) -> Generator[Callable[[mujoco.MjData], None]]:
    """Yield ``render(data)``, which snapshots ``data`` and renders it in the background.

    Each finished frame goes into ``frames``, in order, and its time onto
    ``times``. Leaving the block waits for every frame. A rendering error is
    raised by a later ``render`` or on leaving the block.
    """
    height, width = frames.shape[1:3]
    rect = mujoco.MjrRect(0, 0, width, height)
    view, option = _camera(model, camera), mujoco.MjvOption()
    ring = [
        _Slot(
            mujoco.MjvScene(model, maxgeom=model.ngeom + MUJOCO_DEFAULT_MAX_GEOM),
            np.empty((height, width, 3), np.uint8),
        )
        for _ in range(_FRAMES_IN_FLIGHT)
    ]
    slots = cycle(ring)
    gl = mujoco.GLContext(width, height)

    def create_context() -> mujoco.MjrContext:
        with gl.as_current():
            context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150.value)
            mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN.value, context)
            return context

    def free_context() -> None:
        with gl.as_current():
            context.free()

    def draw(slot: _Slot) -> None:
        with gl.as_current():
            mujoco.mjr_render(rect, slot.scene, context)
            mujoco.mjr_readPixels(slot.pixels, None, rect, context)

    def store(drawn: Future[None], slot: _Slot, time: float) -> None:
        drawn.result()
        frames[len(times)] = slot.pixels[::-1]  # OpenGL rows run bottom to top
        times.append(time)

    def render(data: mujoco.MjData) -> None:
        slot = next(slots)
        slot.wait()
        mujoco.mjv_updateScene(model, data, option, None, view, mujoco.mjtCatBit.mjCAT_ALL.value, slot.scene)
        slot.stored = storer.submit(store, drawer.submit(draw, slot), slot, data.time)

    try:
        with (
            ThreadPoolExecutor(1, "mujoco-toolbox-store") as storer,
            ThreadPoolExecutor(1, "mujoco-toolbox-draw") as drawer,
        ):
            context = drawer.submit(create_context).result()
            try:
                yield render
                for slot in ring:
                    slot.wait()
            finally:
                drawer.submit(free_context).result()
    finally:
        gl.free()
