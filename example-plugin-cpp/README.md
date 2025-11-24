# Basilisk C++ Example Plugin

This standalone project illustrates how a C++-backed module can integrate with
the Basilisk plugin system. The package is intentionally small and uses
`pybind11` to expose a factory that constructs a simple C++ `ExampleCppModule`
object.

## Building

```bash
pip install -e ./example-plugin-cpp
```

Requirements:

- A Basilisk installation (for runtime only)
- A C++17 compiler
- `pybind11` (installed automatically via `pyproject.toml`)
- CMake ≥ 3.18 (provided by `scikit-build-core`)

## Plugin Contract

The package exposes a `register(registry)` function through the
`basilisk.plugins` entry-point group. When Basilisk calls this function at
runtime, the plugin registers a factory named `ExampleCppFactory`. The factory
returns instances of the C++ `ExampleCppModule` type, which mimics the shape of
future Basilisk C++ modules.

After installation you can access the factory dynamically:

```python
from basilisk import modules

factory = modules.ExampleCppFactory
instance = factory()
instance.Reset(0)
instance.UpdateState(0, 0)
```

This project is meant for experimentation only; it does not ship with the core
Basilisk distribution.
