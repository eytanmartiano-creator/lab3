"""
Example C++-backed plugin package for Basilisk.
"""

from .register import ExampleCppFactory, register

__all__ = ["ExampleCppFactory", "register"]
