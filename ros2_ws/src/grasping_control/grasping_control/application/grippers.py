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
Create gripper adapters and sessions by gripper identifier.

Policies name a gripper and backend; this module picks the adapter, so no
policy imports a gripper-specific class.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

from grasping_control.adapters.common import GripperAdapter
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import CALIBRATION_FILE, RobotiqAdapter
from grasping_control.application.deadlines import CommandBudget
from grasping_control.application.resolution import CapabilityResolver, ResolutionPolicy
from grasping_control.application.session import (
    CommandTransport,
    GripperSession,
    ObservationSource,
)
from grasping_control.capabilities import CapabilityCatalog, GripperCapabilities

AdapterFactory = Callable[[GripperCapabilities, Path | None], GripperAdapter]


def _franka(capabilities: GripperCapabilities, _: Path | None) -> GripperAdapter:
    return FrankaHandAdapter(capabilities)


def _robotiq(capabilities: GripperCapabilities, config_dir: Path | None) -> GripperAdapter:
    # The offline aperture calibration (default: the installed one).
    path = None if config_dir is None else config_dir / CALIBRATION_FILE
    return RobotiqAdapter.with_calibration(capabilities, path)


ADAPTERS: dict[str, AdapterFactory] = {
    FrankaHandAdapter.GRIPPER_ID: _franka,
    RobotiqAdapter.GRIPPER_ID: _robotiq,
}


def create_adapter(
    catalog: CapabilityCatalog, gripper: str, backend: str, config_dir: Path | None = None
) -> GripperAdapter:
    """Return the adapter for ``gripper`` with ``backend`` (KeyError if unknown)."""
    if gripper not in ADAPTERS:
        raise KeyError(f'no adapter for {gripper!r}; known: {sorted(ADAPTERS)}')
    return ADAPTERS[gripper](catalog.get(gripper, backend), config_dir)


def create_session(
    catalog: CapabilityCatalog,
    gripper: str,
    backend: str,
    transport: CommandTransport,
    observations: ObservationSource,
    policy: ResolutionPolicy | None = None,
    config_dir: Path | None = None,
    session_id: str | None = None,
    budget: CommandBudget | None = None,
) -> GripperSession:
    """Return a session for ``gripper`` with ``backend``."""
    adapter = create_adapter(catalog, gripper, backend, config_dir)
    resolver = CapabilityResolver(adapter, policy)
    return GripperSession(adapter, transport, observations, resolver, session_id, budget)
