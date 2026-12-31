"""Offscreen rendering on background threads."""

from __future__ import annotations

import inspect
import os
import sys
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager, suppress
from functools import cache
from itertools import cycle
from typing import TYPE_CHECKING

import mujoco
import numpy as np

if TYPE_CHECKING:
    from collections.abc import Callable, Generator

MUJOCO_DEFAULT_MAX_GEOM: int = inspect.signature(mujoco.Renderer).parameters["max_geom"].default

_FRAMES_IN_FLIGHT = 2


@cache
def gl_context_type() -> type[mujoco.GLContext]:
    """EGL on Linux if it has a GPU or there is no display, otherwise MuJoCo's default; ``MUJOCO_GL`` overrides it."""
    if sys.platform == "linux" and not os.environ.get("MUJOCO_GL"):
        with suppress(Exception):
            from mujoco.egl import GLContext  # noqa: PLC0415
            from OpenGL.GL import GL_RENDERER, glGetString  # noqa: PLC0415

            probe = GLContext(1, 1)
            with probe.as_current():
                on_gpu = b"llvmpipe" not in glGetString(GL_RENDERER)
            probe.free()
            if on_gpu or not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
                return GLContext
    return mujoco.GLContext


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
    max_geom = model.ngeom + MUJOCO_DEFAULT_MAX_GEOM
    option, view = mujoco.MjvOption(), mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, view)
    if camera != -1:
        view.type, view.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, model.camera(camera).id
    in_flight: deque[Future[None]] = deque(maxlen=_FRAMES_IN_FLIGHT)

    def create_context() -> mujoco.MjrContext:
        with gl.as_current():
            context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150.value)
            mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN.value, context)
            return context

    def free_context() -> None:
        with gl.as_current():
            context.free()

    def draw(scene: mujoco.MjvScene, pixels: np.ndarray) -> None:
        with gl.as_current():
            mujoco.mjr_render(rect, scene, context)
            mujoco.mjr_readPixels(pixels, None, rect, context)

    def store(drawn: Future[None], pixels: np.ndarray, time: float) -> None:
        drawn.result()
        frames[len(times)] = pixels[::-1]  # OpenGL rows run bottom to top
        times.append(time)

    def render(data: mujoco.MjData) -> None:
        if len(in_flight) == _FRAMES_IN_FLIGHT:
            in_flight[0].result()
        scene, pixels = next(buffers)
        mujoco.mjv_updateScene(model, data, option, None, view, mujoco.mjtCatBit.mjCAT_ALL.value, scene)
        in_flight.append(storer.submit(store, drawer.submit(draw, scene, pixels), pixels, data.time))

    gl = gl_context_type()(width, height)
    try:
        with ThreadPoolExecutor(1) as storer, ThreadPoolExecutor(1) as drawer:
            created = drawer.submit(create_context)
            buffers = cycle(
                [
                    (mujoco.MjvScene(model, max_geom), np.empty((height, width, 3), np.uint8))
                    for _ in range(_FRAMES_IN_FLIGHT)
                ]
            )
            context = created.result()
            try:
                yield render
                for frame in in_flight:
                    frame.result()
            finally:
                drawer.submit(free_context).result()
    finally:
        gl.free()
