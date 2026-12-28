# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What several of the shipped devices share: the worker thread, and the config of a serial line."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

PERCENT = {"min": 0.0, "max": 100.0}
WORKER = Path(__file__).parent / "worker.hpp"


@dataclass(frozen=True)
class SerialConfig:
    """How a device on a serial line is reached, and how long the loop goes without it.

    A device that answers a request has `timeout_ms` for the answer, one that streams has it for
    the next frame. The run stops after `stale_after_ms` without a completed transaction.
    """

    port: str
    baudrate: int
    slave_address: int
    timeout_ms: float = 1000.0
    stale_after_ms: float = field(default=100.0, metadata={"above": 0.0})
