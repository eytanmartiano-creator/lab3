"""
Minimal Basilisk plugin used to demonstrate Python-based registration.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from Basilisk.architecture import sysModel

if TYPE_CHECKING:  # pragma: no cover - import guard for typing tools
    from bsk_core.plugins import PluginRegistry


class ExamplePluginModule(sysModel.SysModel):
    """Small SysModel derivative that toggles flags when executed."""

    def __init__(self):
        super().__init__()
        self.reset_called = False
        self.update_called = False

    def Reset(self, current_sim_nanos):
        self.reset_called = True

    def UpdateState(self, current_sim_nanos, call_time):
        self.update_called = True


def register(registry: "PluginRegistry") -> None:
    """Entry point invoked by Basilisk to register this module."""

    registry.register_python_module("ExamplePluginModule", ExamplePluginModule)


__all__ = ["ExamplePluginModule", "register"]
