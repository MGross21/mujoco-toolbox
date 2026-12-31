from contextlib import nullcontext
from itertools import count
from pathlib import Path

import mujoco
import numpy as np
import pytest

MODELS = Path(__file__).parent / "models"
SCENES = Path(__file__).parent / "scenes"
BOX_AND_LEG = MODELS / "box_and_leg.xml"
DROPPED_BOX = """
<mujoco>
    <worldbody>
        <geom type="plane" size="1 1 .1"/>
        <body pos="0 0 .5"><freejoint/><geom type="box" size=".1 .1 .1"/></body>
    </worldbody>
</mujoco>
"""


class FakeGL:
    """Stands in for ``mujoco.GLContext`` and ``mujoco.MjrContext``."""

    def __init__(self, *_: object) -> None:
        pass

    def as_current(self) -> nullcontext[None]:
        return nullcontext()

    def free(self) -> None:
        pass


def fake_rendering(monkeypatch: pytest.MonkeyPatch) -> None:
    """Fill each rendered frame with its index instead of using OpenGL."""
    indices = count()

    def read_pixels(rgb: np.ndarray, *_: object) -> None:
        rgb[...] = next(indices) % 256

    monkeypatch.setattr("mujoco_toolbox._rendering.gl_context_type", lambda: FakeGL)
    monkeypatch.setattr(mujoco, "MjrContext", FakeGL)
    monkeypatch.setattr(mujoco, "mjr_setBuffer", lambda *_: None)
    monkeypatch.setattr(mujoco, "mjr_render", lambda *_: None)
    monkeypatch.setattr(mujoco, "mjr_readPixels", read_pixels)
