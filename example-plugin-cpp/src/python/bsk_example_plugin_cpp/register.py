"""
Registration helpers for the example C++ Basilisk plugin.
"""

from __future__ import annotations

from importlib import import_module
from typing import Callable, Optional

ExampleCppFactory: Optional[Callable[[], object]] = None


def _load_extension():
    module = import_module("bsk_example_plugin_cpp._example_cpp")
    return module


def register(registry):
    """
    Entry point invoked by Basilisk during plugin discovery.
    """

    extension = _load_extension()
    factory = extension.create_factory()
    registry.register_factory("ExampleCppFactory", factory)

    global ExampleCppFactory
    ExampleCppFactory = factory
