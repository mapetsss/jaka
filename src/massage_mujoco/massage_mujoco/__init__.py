"""MuJoCo simulation support, with optional runtime loaded on first use."""

from importlib import import_module

__all__ = [
    "JOINT_NAMES",
    "ControlMode",
    "MujocoRuntime",
    "SimulationState",
    "TrajectoryPoint",
    "build_model",
]

_EXPORT_MODULES = {
    "JOINT_NAMES": "model",
    "build_model": "model",
    "ControlMode": "runtime",
    "MujocoRuntime": "runtime",
    "SimulationState": "runtime",
    "TrajectoryPoint": "runtime",
}


def __getattr__(name):
    """Preserve package exports without loading physics for independent helpers."""
    module_name = _EXPORT_MODULES.get(name)
    if module_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    value = getattr(import_module(f"{__name__}.{module_name}"), name)
    globals()[name] = value
    return value


def __dir__():
    return sorted(set(globals()) | set(__all__))
