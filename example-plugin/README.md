# Basilisk Example Plugin

This standalone package demonstrates how third-party projects can integrate with
the Basilisk plugin system using Python entry points.

## Installation

```bash
pip install -e ./example-plugin
```

The package advertises the `basilisk.plugins` entry point group so it is
automatically discovered when Basilisk loads plugins at runtime.

## Provided Module

The `ExamplePluginModule` class is a minimal `SysModel` implementation. The
`register(registry)` function publishes this class to Basilisk, allowing it to
be accessed from `Basilisk.modules`.

This project is intended purely for testing and documentation purposes.
