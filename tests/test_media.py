from pathlib import Path

import imageio.v3 as iio
import pytest
from helpers import MODELS

import mujoco_toolbox as mjtb

pytestmark = pytest.mark.render


@pytest.fixture(scope="module")
def humanoid() -> mjtb.Recording:
    return mjtb.Simulation(MODELS / "humanoid.xml").run(1, render=True, fps=5, resolution=(320, 250))


# https://github.com/MGross21/mujoco-toolbox/issues/60
@pytest.mark.parametrize("suffix", ["mp4", "gif", "avi", "webm", "mov"])
def test_save_every_format(humanoid: mjtb.Recording, suffix: str, tmp_path: Path) -> None:
    assert iio.imread(humanoid.save(tmp_path / f"render.{suffix}")).shape[:3] == humanoid.frames.shape[:3]


def test_resolution_defaults_to_model() -> None:
    xml = """
    <mujoco>
        <visual><global offwidth="80" offheight="60"/></visual>
        <worldbody><geom type="plane" size="1 1 .1"/></worldbody>
    </mujoco>
    """
    rec = mjtb.Simulation(xml).run(0.1, render=True)
    assert rec.frames is not None
    assert rec.frames.shape[1:] == (60, 80, 3)
