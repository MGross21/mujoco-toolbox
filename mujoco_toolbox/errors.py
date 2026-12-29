"""Exceptions and warnings raised by mujoco_toolbox."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .recording import Recording


class SimulationError(RuntimeError):
    """A simulation failed to run, render, or save."""

    def __init__(self, message: str, recording: Recording | None = None) -> None:
        super().__init__(message)
        #: What a failed run captured before the error, or ``None``.
        self.recording = recording


class SimulationWarning(UserWarning):
    """A recoverable problem during a simulation, such as an ignored input."""
