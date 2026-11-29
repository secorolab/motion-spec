# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""Evaluators, controllers, monitors and the handler that binds them to one motion.

`StateField` lives here rather than in `rdf_parser/constraint_handler.py`: that module is the
only one that *derives* a controller, and a derivation exports tables that `communication.py`
renders. `StateField` is the row type of one such table (`CONTROLLER_STATE_FIELDS`, which stays
in `constraint_handler.py`), not the table itself and not a derivation -- a future controller DSL
replaces the table and the derivation, with no reason to redefine the row type.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from motion_spec.classes.constraints import Constraint, GuardedMotion
from motion_spec.classes.dynamics import Saturation
from motion_spec.classes.qudt import Quantity


class EvaluatorType(str, Enum):
    """The kind of a constraint evaluator: every evaluator computes its constraint's error."""

    ErrorEvaluator = "ErrorEvaluator"


@dataclass
class ConstraintEvaluator:
    """Evaluates a constraint into an error signal (or an elapsed-timing predicate)."""

    id: str
    type_: EvaluatorType
    constraint: Constraint
    error: Quantity | None
    # unset falls back to the global tolerance
    tolerance: Quantity | None = None
    is_elapsed: bool = False
    elapsed_op: str | None = None
    elapsed_threshold_s: float | None = None
    elapsed_tolerance_s: float | None = None
    # None counts from motion entry
    observed_at_id: str | None = None
    goal_status: str | None = None
    type: str = field(default="ConstraintEvaluator")


@dataclass(kw_only=True)
class Controller:
    """What every controller carries: its command, its signals, and the constraint it serves."""

    id: str
    control_signal: Quantity
    output_saturation: Saturation | None = None
    measured_signal: str | None = None
    setpoint_signal: str | None = None
    tolerance_id: str = ""
    gradient_norm: str | None = None
    constraint: str | None = None
    constraint_uri: str | None = None


@dataclass(kw_only=True)
class PIDController(Controller):
    """A proportional-integral-derivative controller."""

    error_signal: Quantity | None = None
    measured_derivative: Quantity | None = None
    proportional_gain: float | None = None
    integral_gain: float | None = None
    derivative_gain: float | None = None
    decay_rate: float | None = None
    integral_saturation: Saturation | None = None
    type: str = "ProportionalIntegralDerivative"


@dataclass(kw_only=True)
class ImpedanceController(Controller):
    """An impedance controller."""

    error_signal: Quantity | None = None
    integral_gain: float | None = None
    stiffness: float | None = None
    damping: float | None = None
    type: str = "ImpedanceController"


@dataclass(kw_only=True)
class FeedForwardController(Controller):
    """A feed-forward controller."""

    reference_signal: Quantity | None = None
    # logged only, not consumed by the controller
    error_signal: str | None = None
    type: str = "FeedForwardController"


@dataclass(kw_only=True)
class Monitor:
    """What every monitor carries: the constraints it watches, its band, and what it publishes."""

    id: str
    monitor_type: str
    error: Quantity | None
    tolerance: Quantity | None = None
    group_constraint_ids: list[str] = field(default_factory=list)
    group_constraint_uris: list[str] = field(default_factory=list)
    group_constraint_tolerances: list[str] = field(default_factory=list)
    constraint_ids: list[str] = field(default_factory=list)
    constraint_uris: list[str] = field(default_factory=list)
    group_any: bool = field(default=False)
    has_active: bool = False
    active_terms: list = field(default_factory=list)
    active_any: bool = False
    ros: RosPublication | None = None
    answer: RosGoalAnswer | None = None
    message: MessageCondition | None = None
    goal: dict | None = None


@dataclass(kw_only=True)
class LevelMonitor(Monitor):
    """A monitor that continuously sets a boolean flag from its constraint."""

    flag: str | None
    is_edge_triggered: bool = False
    is_until_aggregate: bool = False
    is_when_aggregate: bool = False
    type: str = field(default="LevelMonitor")


@dataclass(kw_only=True)
class EdgeMonitor(Monitor):
    """A monitor that fires an FSM event on a rising edge of its constraint."""

    event: str | None
    event_idx: int | None
    is_edge_triggered: bool = True
    is_until_aggregate: bool = field(default=False)
    is_when_aggregate: bool = field(default=False)
    event_uri: str | None = None
    event_name: str | None = None
    fallback_motion: str | None = None
    opens_gate: bool = False
    debounce_id: str | None = None
    fsm_namespace: str | None = None
    type: str = field(default="EdgeMonitor")


@dataclass
class RosPublication:
    """What a monitor publishes: the topic, and the fields each polarity writes.
    `include`/`cpp_type` come from the message class rosidl resolved, `pub_id` is the C++
    publisher member. `on_satisfied`/`on_violated` are the authored `{path, cpp_value}` rows
    live while the constraint holds and while it does not; either may be empty, so the
    presence flags say which branches exist. `auto_time`/`auto_context_id` are the fields
    nothing may author -- the node fills them from its clock and its scenario parameter.
    """

    channel: str | None = None
    type: str | None = field(default=None)
    pkg: str | None = field(default=None)
    include: str | None = field(default=None)
    cpp_type: str | None = None
    pub_id: str | None = None
    on_satisfied: list[dict] = field(default_factory=list)
    on_violated: list[dict] = field(default_factory=list)
    auto_time: list[str] = field(default_factory=list)
    auto_context_id: list[str] = field(default_factory=list)
    rate_hz: float | None = field(default=None)
    divider: int | None = None
    occurrence_path: str | None = None
    occurrence_events: list = field(default_factory=list)
    occurrence_namespace: str | None = None


@dataclass
class MessageCondition:
    """What a message monitor watches: a field of a topic's message, and the value it must equal.

    `slot_id` is the flag the subscription sets when a message matches. The flag stays set, and
    the monitor reads it every cycle.
    """

    slot_id: str
    topic_id: str
    path: str
    value: str


@dataclass
class RosGoalAnswer:
    """How a monitor answers the goal in flight: the status it reports, the C++ result type it
    fills, and the authored `{path, cpp_value}` rows it fills it with.

    `satisfied` says which polarity of the monitor answers -- the state block the model wrote it
    in -- so the loop answers on the same condition the monitor's other actions run under.
    `auto_time`/`auto_context_id` are the result fields nothing may author: the node fills them
    from its clock and its scenario parameter.
    """

    outcome: str
    method: str
    result_cpp_type: str
    fields: list[dict] = field(default_factory=list)
    satisfied: bool = True
    auto_time: list[str] = field(default_factory=list)
    auto_context_id: list[str] = field(default_factory=list)


@dataclass
class ConstraintHandler:
    """Binds a motion to its progress policy, evaluators, controllers and monitors."""

    id: str
    motion: GuardedMotion
    evaluators: list[ConstraintEvaluator]
    controllers: list[Controller]
    monitors: list[Monitor]
    order: int = field(default=0)
    type: str = field(default="ConstraintHandler")


@dataclass
class Perturbation:
    """A disturbance the simulator applies to one body while a state is active.

    `wrench_id` is what the authored magnitude and direction compose to, stated in the frame the
    direction is seen by; `applied_id` is that wrench rotated into the world frame the simulator's
    applied-force slots are read in, and is what the frame log records. `active_id` says whether
    the window was open on the cycle the log recorded.
    """

    id: str
    body: str
    robot_id: str
    wrench_id: str
    applied_id: str
    active_id: str
    duration_id: str | None = None
    target_pose_id: str | None = None
    has_gate: bool = False
    terms: list = field(default_factory=list)
    gate_any: bool = False
    body_uri: str = ""
    type: str = field(default="Perturbation")


@dataclass(frozen=True)
class StateField:
    """One value a stateful controller keeps between ticks, and how its step call reads it."""

    name: str
    type: str
    getter: str
