"""
The rig: the PandA wiring, the stage on it, and (as they arrive) the board's
fields, the plant model and the controllers.

Everything that used to live in janus_motus.rig is re-exported here, so
existing imports keep working.
"""

from janus_motus.rig.core import (
    DERIVED_PID_GAINS,
    PANDA_CLOCK_HZ,
    PID_FIELD_FORMATS,
    PM_PER_COUNT,
    SETPOINT_PM,
    AxisWiring,
    LqrSpec,
    PidSpec,
    RigSpec,
    field_range,
    field_resolution,
)

__all__ = [
    "DERIVED_PID_GAINS",
    "PANDA_CLOCK_HZ",
    "PID_FIELD_FORMATS",
    "PM_PER_COUNT",
    "SETPOINT_PM",
    "AxisWiring",
    "LqrSpec",
    "PidSpec",
    "RigSpec",
    "field_range",
    "field_resolution",
]
