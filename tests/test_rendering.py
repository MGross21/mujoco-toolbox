import sys
from collections.abc import Iterator
from types import SimpleNamespace

import mujoco
import pytest
from helpers import FakeGL

from mujoco_toolbox._rendering import gl_context_type


@pytest.fixture(autouse=True)
def linux_desktop(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.delenv("MUJOCO_GL", raising=False)
    monkeypatch.setenv("DISPLAY", ":0")
    gl_context_type.cache_clear()
    yield
    gl_context_type.cache_clear()


def fake_egl(monkeypatch: pytest.MonkeyPatch, renderer: bytes) -> None:
    monkeypatch.setitem(sys.modules, "mujoco.egl", SimpleNamespace(GLContext=FakeGL))
    gl = SimpleNamespace(GL_RENDERER=0, glGetString=lambda _: renderer)
    monkeypatch.setitem(sys.modules, "OpenGL.GL", gl)


def test_egl_is_used_when_it_has_a_gpu(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_egl(monkeypatch, b"NVIDIA GeForce")
    assert gl_context_type() is FakeGL


def test_software_egl_is_used_only_without_a_display(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_egl(monkeypatch, b"llvmpipe (LLVM 23, 256 bits)")
    assert gl_context_type() is mujoco.GLContext
    gl_context_type.cache_clear()
    monkeypatch.delenv("DISPLAY")
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    assert gl_context_type() is FakeGL


def test_mujoco_gl_overrides_egl(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_egl(monkeypatch, b"NVIDIA GeForce")
    monkeypatch.setenv("MUJOCO_GL", "glfw")
    assert gl_context_type() is mujoco.GLContext


def test_without_egl_mujoco_picks_the_backend(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "mujoco.egl", None)
    assert gl_context_type() is mujoco.GLContext


@pytest.mark.parametrize("platform", ["darwin", "win32"])
def test_other_platforms_keep_the_mujoco_backend(monkeypatch: pytest.MonkeyPatch, platform: str) -> None:
    fake_egl(monkeypatch, b"NVIDIA GeForce")
    monkeypatch.setattr(sys, "platform", platform)
    assert gl_context_type() is mujoco.GLContext
