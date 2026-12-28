# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""A constraint on a quantity, its four parameter shapes, and the guarded motion they compose
into a when/while/until schedule.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from motion_spec.classes.qudt import Quantity


class UnilateralConstraintType(str, Enum):
    """Greater-than vs less-than kind of a unilateral constraint."""

    GreaterThan = "GreaterThan"
    LessThan = "LessThan"


@dataclass
class EqualityConstraint:
    """Constraint parameter: equality to a reference value."""

    reference_value: Quantity
    type: str = field(default="EqualityConstraint")


@dataclass
class UnilateralConstraint:
    """Constraint parameter: a one-sided threshold."""

    type_: UnilateralConstraintType
    threshold: Quantity
    type: str = field(default="UnilateralConstraint")


@dataclass
class BandConstraint:
    """Constraint parameter: inside (`BilateralConstraint`) or outside (`OutsideConstraint`) a
    lower/upper band.
    """

    lower_threshold: Quantity
    upper_threshold: Quantity
    type: str


@dataclass
class GoalStatus:
    """An action goal's terminal status: a slot the client writes, carrying no unit or kind."""

    id: str
    type: str = field(default="GoalStatus")


@dataclass
class Constraint:
    """A constraint on a quantity together with its parameter."""

    id: str
    quantity: Quantity | GoalStatus
    parameter: EqualityConstraint | UnilateralConstraint | BandConstraint | None
    type: str = field(default="Constraint")


@dataclass
class GuardedMotion:
    """A guarded motion: the constraints it starts on, holds during and ends on."""

    id: str
    when: list[Constraint]
    while_: list[Constraint]
    until: list[Constraint]
    name: str = ""
    description: str | None = None
    type: str = field(default="GuardedMotion")
