# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""QUDT-typed scalar and vector quantities, and the provenance every one of them carries."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class QuantityKind:
    """A QUDT quantity kind."""

    id: str
    iri: str | None = field(default=None)
    type: str = field(default="QuantityKind")


@dataclass
class Unit:
    """A QUDT unit."""

    id: str
    iri: str | None = field(default=None)
    type: str = field(default="Unit")


@dataclass
class Provenance:
    """Origin of a quantity's value, shared by all quantity-like entities: whether it was
    authored by the user rather than computed. Whether it is a runtime snapshot capture is
    SnapshotCapture's fact, not this one's.
    """

    authored: bool = False


@dataclass
class Quantity:
    """A scalar quantity with its kind, unit and optional value."""

    id: str
    quantity_kind: QuantityKind
    unit: Unit
    value: float | None
    provenance: Provenance = field(default_factory=Provenance)
    reference_value: str | None = None
    # drawn at startup: no value, no header constant
    sampled: bool = False
    type: str = field(default="Quantity")


@dataclass
class Vector:
    """A vector quantity: a direction and magnitude, anchored at no point."""

    id: str
    quantity_kind: QuantityKind
    unit: Unit
    vector: list[float] | None
    provenance: Provenance = field(default_factory=Provenance)
    type: str = field(default="Vector")


