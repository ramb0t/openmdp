# SPDX-License-Identifier: MIT
"""OpenMDP host Python client, CLI, and MCP stdio server."""

from openmdp_host.sequence import (
    MAX_SEQUENCE_STEPS,
    MIN_DWELL_MS,
    SequenceController,
    SequenceStep,
    SequenceTable,
    linear_ramp,
    parse_steps_spec,
    pulse_train,
)
from openmdp_host.sweep import (
    ChannelReading,
    SweepConfig,
    SweepPoint,
    SweepResult,
    SweepValidationError,
    export_sweep_csv,
    export_sweep_json,
    format_sweep_csv,
    format_sweep_table,
    run_sweep,
    validate_sweep_config,
)
from openmdp_host.transport import (
    OPENMDP_USB_PID,
    OPENMDP_USB_PRODUCT,
    OPENMDP_USB_VID,
    OpenMdpClient,
    OpenMdpCommandError,
    OpenMdpError,
    OpenMdpTimeoutError,
    OpenMdpTransport,
    OpenMdpTransportError,
    discover_port,
)

__version__ = "0.3.0"

__all__ = [
    "MAX_SEQUENCE_STEPS",
    "MIN_DWELL_MS",
    "OPENMDP_USB_PID",
    "OPENMDP_USB_PRODUCT",
    "OPENMDP_USB_VID",
    "ChannelReading",
    "OpenMdpClient",
    "OpenMdpCommandError",
    "OpenMdpError",
    "OpenMdpTimeoutError",
    "OpenMdpTransport",
    "OpenMdpTransportError",
    "SequenceController",
    "SequenceStep",
    "SequenceTable",
    "SweepConfig",
    "SweepPoint",
    "SweepResult",
    "SweepValidationError",
    "__version__",
    "discover_port",
    "export_sweep_csv",
    "export_sweep_json",
    "format_sweep_csv",
    "format_sweep_table",
    "linear_ramp",
    "parse_steps_spec",
    "pulse_train",
    "run_sweep",
    "validate_sweep_config",
]
