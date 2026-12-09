# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Headless MuJoCo execution without a display.

Used for model validation, contact experiments and offscreen rendering. The
ROS 2 simulation itself runs inside mujoco_ros2_control (C++); this module
loads the same MJCF files with the matching MuJoCo Python bindings.

Offscreen rendering needs an OpenGL backend. Without a display, set
MUJOCO_GL=egl in the environment before Python starts (mujoco reads it at
import time).
"""

from __future__ import annotations

import os
from pathlib import Path
from types import TracebackType
from typing import Self

import mujoco
import numpy as np
from numpy.typing import NDArray

__all__ = [
    'HeadlessSimulation',
    'SimulationClosedError',
    'SimulationDivergedError',
    'SimulationError',
    'SimulationInitError',
]

# MuJoCo resets mjData silently when the state becomes invalid and records the
# event in data.warning. These warnings indicate numerical divergence.
_DIVERGENCE_WARNINGS = (
    mujoco.mjtWarning.mjWARN_BADQPOS,
    mujoco.mjtWarning.mjWARN_BADQVEL,
    mujoco.mjtWarning.mjWARN_BADQACC,
)


class SimulationError(RuntimeError):
    """Base class for simulation errors."""


class SimulationInitError(SimulationError):
    """The model could not be loaded or initialised."""


class SimulationDivergedError(SimulationError):
    """The simulation state became invalid and MuJoCo reset it."""


class SimulationClosedError(SimulationError):
    """The simulation was used after close()."""


class HeadlessSimulation:
    """
    A MuJoCo model and its state, stepped without a viewer.

    Use as a context manager so that renderers are released::

        with HeadlessSimulation(path) as sim:
            sim.step(500)
    """

    def __init__(self, model_path: str | Path, keyframe: str | None = None) -> None:
        """
        Load and initialise the model at ``model_path``.

        Raises SimulationInitError if the file is missing, the model does not
        compile, or the requested keyframe does not exist.
        """
        path = Path(model_path)
        if not path.is_file():
            raise SimulationInitError(f'model file not found: {path}')
        try:
            self._model: mujoco.MjModel = mujoco.MjModel.from_xml_path(str(path))
        except ValueError as error:
            raise SimulationInitError(f'failed to compile {path}: {error}') from error
        self._data: mujoco.MjData = mujoco.MjData(self._model)
        self._path = path
        self._keyframe = keyframe
        self._renderers: dict[tuple[int, int], mujoco.Renderer] = {}
        self._closed = False
        self.reset()

    @classmethod
    def from_model(cls, model: mujoco.MjModel, name: str) -> HeadlessSimulation:
        """Wrap an already compiled model (``name`` labels it in errors)."""
        sim = cls.__new__(cls)
        sim._model = model
        sim._data = mujoco.MjData(model)
        sim._path = Path(name)
        sim._keyframe = None
        sim._renderers = {}
        sim._closed = False
        sim.reset()
        return sim

    @property
    def model(self) -> mujoco.MjModel:
        """Return the compiled mujoco.MjModel."""
        self._ensure_open()
        return self._model

    @property
    def data(self) -> mujoco.MjData:
        """Return the mujoco.MjData holding the current state."""
        self._ensure_open()
        return self._data

    @property
    def time(self) -> float:
        """Return the simulation time in seconds."""
        return float(self.data.time)

    def reset(self) -> None:
        """Return to the initial state (the keyframe, if one was given)."""
        self._ensure_open()
        if self._keyframe is None:
            mujoco.mj_resetData(self._model, self._data)
        else:
            key_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_KEY, self._keyframe)
            if key_id < 0:
                raise SimulationInitError(f'keyframe {self._keyframe!r} not found in {self._path}')
            mujoco.mj_resetDataKeyframe(self._model, self._data, key_id)
        mujoco.mj_forward(self._model, self._data)

    def step(self, steps: int = 1) -> None:
        """
        Advance the simulation by ``steps`` physics steps.

        Raises SimulationDivergedError if MuJoCo reports an invalid state.
        """
        self._ensure_open()
        if steps < 0:
            raise ValueError(f'steps must be non-negative, got {steps}')
        warnings_before = self._divergence_count()
        for _ in range(steps):
            mujoco.mj_step(self._model, self._data)
            if self._divergence_count() != warnings_before:
                raise SimulationDivergedError(
                    f'simulation diverged at t={self._data.time:.4f} s ({self._path.name})'
                )

    def step_for(self, duration: float) -> None:
        """Advance by ``duration`` seconds of simulation time (whole steps)."""
        self.step(round(duration / float(self.model.opt.timestep)))

    def render(self, camera: str, width: int = 640, height: int = 480) -> NDArray[np.uint8]:
        """Render an RGB image from a named camera offscreen."""
        self._ensure_open()
        if mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_CAMERA, camera) < 0:
            raise ValueError(f'camera {camera!r} not found')
        renderer = self._renderers.get((width, height))
        if renderer is None:
            if not os.environ.get('DISPLAY') and not os.environ.get('MUJOCO_GL'):
                raise SimulationError(
                    'no display available: set MUJOCO_GL=egl before starting Python'
                )
            renderer = mujoco.Renderer(self._model, height=height, width=width)
            self._renderers[(width, height)] = renderer
        renderer.update_scene(self._data, camera=camera)
        image: NDArray[np.uint8] = np.asarray(renderer.render(), dtype=np.uint8)
        return image

    def close(self) -> None:
        """Release rendering resources. Safe to call more than once."""
        for renderer in self._renderers.values():
            renderer.close()
        self._renderers.clear()
        self._closed = True

    def __enter__(self) -> Self:
        """Return the open simulation."""
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        """Close the simulation."""
        self.close()

    def _divergence_count(self) -> int:
        return int(sum(self._data.warning[warning].number for warning in _DIVERGENCE_WARNINGS))

    def _ensure_open(self) -> None:
        if self._closed:
            raise SimulationClosedError('simulation has been closed')
