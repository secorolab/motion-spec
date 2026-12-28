# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The FSM, framed from its named graph and wired to the monitors that fire it: the state each
motion runs in, the events snapshots and re-tares wait on, and the holds a gated motion runs.
"""

from __future__ import annotations

from rdf_utils.constraints import ConstraintViolation

from motion_spec.classes.geometry import Wrench
from motion_spec.classes.solvers import SolverWithInputAndOutput


def apply_fsm_wiring(motions, fsm, solvers, tick) -> dict:
    """Tag the monitors that fire the FSM, and return the wiring codegen needs beside it.

    TICK is the event the execution context's control cycle produces every step, or None.

    Raises:
        ConstraintViolation: a snapshot or a monitor names an event the FSM does not declare; a
            WHEN-gated motion names no hold motion, or an unknown one; two motions run in one
            state; or an until monitor of the end-state motion fires no event.
    """
    namespace = fsm["name"].lower()
    event_by_uri = {uri: token for token, uri in fsm["event_uris"].items()}
    step_event = event_by_uri.get(str(tick)) if tick is not None else None
    states_by_event, outgoing, fired_by_state, step_transitions = fsm_edges(fsm, step_event)
    meta = {
        "cpp_namespace": namespace,
        "header": f"{fsm['name']}.hpp",
        "start_state": fsm["start_state"],
        "step_event": step_event,
        "step_transitions": step_transitions,
    }
    bind_run_states(motions, fsm, meta)
    wire_retare_events(solvers, event_by_uri, namespace)

    units_by_motion: dict[str, list] = {}
    for motion in motions:
        units_by_motion.setdefault(motion.motion_id, []).append(motion)
    for motion in motions:
        wire_motion_events(motion, event_by_uri, namespace, states_by_event, units_by_motion)

    motion_by_state: dict[str, str] = {}
    for motion in motions:
        if not motion.fsm_state:
            continue
        other = motion_by_state.setdefault(motion.fsm_state, motion.id)
        if other != motion.id:
            raise ConstraintViolation(
                "coordination",
                f"motions '{other}' and '{motion.id}' both run in the state "
                f"'{motion.fsm_state}' of the FSM '{namespace}' -- a state runs one motion",
            )
        if motion.runs_in_end_state:
            silent = [mon.id for mon in motion.until_monitors if not mon.is_edge_triggered]
            if silent:
                raise ConstraintViolation(
                    "coordination",
                    f"motion '{motion.id}' runs in the end state '{motion.fsm_state}', where every "
                    "until monitor must fire an event that ends the run; these fire none: "
                    f"{', '.join(silent)}",
                )
    meta["start_holds"] = (
        [] if fsm["start_state"] in motion_by_state else start_holds(motions, solvers)
    )

    for motion in motions:
        motion.reentry_events = list(fired_by_state.get(motion.fsm_state, ()))

    resolve_occurrence_events(motions, event_by_uri, namespace)

    # an unbound motion never steps: a torque-controlled arm at zero torque falls
    orphaned = [
        motion.id
        for motion in motions
        if motion.controllers and not motion.fsm_state and not motion.is_when_gate_hold
    ]
    if orphaned:
        raise ConstraintViolation(
            "coordination",
            f"{', '.join(orphaned)} command a robot but no state of the FSM '{namespace}' runs "
            "them. A motion is bound to the state its monitor's event leaves, so a motion that "
            "declares no monitor firing an FSM event is never stepped.",
        )

    passed_through = {transition["from"] for transition in step_transitions}
    bound = {motion.fsm_state for motion in motions} | passed_through | {fsm["end_state"]}
    reached = {fsm["start_state"]}
    pending = [fsm["start_state"]]
    while pending:
        for state in outgoing.get(pending.pop(), ()):
            if state not in reached:
                reached.add(state)
                pending.append(state)
    idle = [state for state in reached if state not in bound]
    if idle:
        raise ConstraintViolation(
            "coordination",
            f"the FSM '{namespace}' can be in {', '.join(idle)}, but no motion runs there. The "
            "dispatch gets no case for a state nothing is bound to, so the loop steps no motion "
            "while the FSM sits in it and the robot keeps whatever command was staged last -- "
            "zero torque, if nothing has run yet. Bind a motion to it with 'runs-in', or give "
            "the state a transition the heartbeat takes so the FSM passes straight through.",
        )

    return meta


def start_holds(motions, solvers) -> list:
    """What holds each serial chain before the first transition, when no motion has staged a
    command yet: the slice of the first motion driving that chain."""
    solver_by_id = {solver.id: solver for solver in solvers}
    held = set()
    holds = []
    for motion in motions:
        for chain_slice in motion.serial_chain_solvers:
            chain = solver_by_id[chain_slice.solver_id].chain
            if (chain.root, chain.tip) in held:
                continue
            held.add((chain.root, chain.tip))
            holds.append(chain_slice)
    return holds


def fsm_edges(fsm, step_event) -> tuple[dict, dict, dict, list]:
    """Read the FSM's reactions as edges: the state each event leaves, each state's successors,
    the events a self-transition fires per state, and the transitions the step event takes.
    """
    transitions = {row["id"]: row for row in fsm["transitions_table"]}
    # a transition no reaction names is not an edge
    states_by_event, outgoing, fired_by_state, step_transitions = {}, {}, {}, []
    for reaction in fsm["reactions_table"]:
        transition = transitions[reaction["do_transition"]]
        source, target = transition["from_state"], transition["to_state"]
        states_by_event.setdefault(reaction["when_event"], set()).add(source)
        outgoing.setdefault(source, set()).add(target)
        if source == target:
            fired_by_state.setdefault(source, set()).update(reaction["fires_events"])
        if reaction["when_event"] == step_event:
            step_transitions.append({"from": source, "to": target})
    return states_by_event, outgoing, fired_by_state, step_transitions


def event_source_state(states_by_event: dict, event_name: str, motion) -> str | None:
    """The one state EVENT_NAME leaves, or None when no reaction consumes it.

    Raises:
        ConstraintViolation: the event leaves several states, so the motion it ends or gates
            cannot tell which state it runs in.
    """
    states = states_by_event.get(event_name, set())
    if len(states) > 1:
        raise ConstraintViolation(
            "coordination",
            f"motion '{motion.id}' watches event '{event_name}', which leaves states "
            f"{', '.join(states)} -- its monitor's event names one state",
        )
    return next(iter(states), None)


def bind_run_states(motions, fsm, meta: dict) -> None:
    """Bind each motion that names a `runs-in` state to it, and record the end-state motion.

    Raises:
        ConstraintViolation: the state is not one the FSM declares, or a motion runs in the end
            state without a monitor on its until.
    """
    state_by_uri = {uri: name for name, uri in fsm["state_uris"].items()}
    for motion in motions:
        if not motion.runs_in_state:
            continue
        state = state_by_uri.get(motion.runs_in_state)
        if state is None:
            raise ConstraintViolation(
                "coordination",
                f"motion '{motion.id}' runs in '{motion.runs_in_state}', which the FSM "
                f"'{fsm['name']}' does not declare.",
            )
        motion.fsm_state = state
        if state != fsm["end_state"]:
            continue
        if not motion.until_monitors:
            raise ConstraintViolation(
                "coordination",
                f"motion '{motion.id}' runs in the end state '{state}', so its until is what "
                "ends the run; it needs a monitor on that until, or the loop never leaves.",
            )
        motion.runs_in_end_state = True
        meta["end_motion"] = motion.id


def wire_retare_events(solvers, event_by_uri: dict, namespace) -> None:
    """Name the FSM events each solver's output wrench re-tares on.

    Raises:
        ConstraintViolation: a wrench re-tares on an event the FSM does not declare.
    """
    wrenches = [
        out
        for solver in solvers
        if isinstance(solver, SolverWithInputAndOutput)
        for out in solver.output
        if isinstance(out, Wrench) and out.retare_event_uris
    ]
    for out in wrenches:
        names = []
        for uri in out.retare_event_uris:
            name = event_by_uri.get(uri)
            if name is None:
                raise ConstraintViolation(
                    "coordination",
                    f"Wrench '{out.id}' re-tares on '{uri}', which '{namespace}' does not declare.",
                )
            names.append(f"{namespace}::{name}")
        out.retare_events = tuple(names)


def wire_motion_events(
    motion, event_by_uri: dict, namespace, states_by_event: dict, units_by_motion: dict
) -> None:
    """Wire MOTION's snapshot triggers and monitors to the FSM's events, binding the motion to the
    state its until/while events leave and its WHEN monitors to their hold motions.

    Raises:
        ConstraintViolation: a snapshot or a monitor names an event the FSM does not declare, or a
            WHEN monitor's hold is missing or ambiguous (see `gate_when_monitor`).
    """
    for snapshot in motion.snapshots:
        trigger = event_by_uri.get(snapshot.trigger_event)
        if trigger is None:
            raise ConstraintViolation(
                "coordination",
                f"Snapshot '{snapshot.target_id}' in motion '{motion.id}' triggers on "
                f"'{snapshot.trigger_event}', which the FSM '{namespace}' does not declare.",
            )
        snapshot.trigger_event = trigger
        snapshot.fsm_namespace = namespace
    for monitor in motion.until_monitors + motion.while_monitors:
        event_name = wire_monitor_event(monitor, event_by_uri, namespace)
        if event_name is None:
            continue
        state = event_source_state(states_by_event, event_name, motion)
        if state and motion.fsm_state and state != motion.fsm_state:
            raise ConstraintViolation(
                "coordination",
                f"motion '{motion.id}' runs in '{motion.fsm_state}', but its monitor "
                f"'{monitor.id}' fires '{event_name}', which leaves '{state}' -- a motion's "
                "monitors end the one state it runs in",
            )
        if state and not motion.fsm_state:
            motion.fsm_state = state
    for monitor in motion.when_monitors:
        event_name = wire_monitor_event(monitor, event_by_uri, namespace)
        if event_name is not None:
            gate_when_monitor(
                motion, monitor, event_source_state(states_by_event, event_name, motion), units_by_motion
            )


def gate_when_monitor(motion, monitor, state, units_by_motion: dict) -> None:
    """Bind the hold motion MONITOR names to the state the gated MOTION waits in.

    STATE is the one MONITOR's event leaves; None when no reaction consumes the event, so MOTION
    is gated inside its own state and its hold runs there.

    Raises:
        ConstraintViolation: the monitor names no hold, an unknown one or one realized by several
            handlers; the hold already runs in another state; or an in-state gate has no `runs-in`
            state, or a second, different hold.
    """
    if not monitor.fallback_motion:
        raise ConstraintViolation(
            "coordination",
            f"WHEN monitor '{monitor.id}' on FSM-wired motion '{motion.id}' must declare a "
            "waiting hold motion (e.g. '... otherwise hold <hold-motion>'). A WHEN "
            "precondition without a fallback would leave the arm uncommanded while "
            "waiting.",
        )
    candidates = units_by_motion.get(monitor.fallback_motion, [])
    if not candidates:
        raise ConstraintViolation(
            "coordination",
            f"WHEN monitor '{monitor.id}' names unknown fallback motion "
            f"'{monitor.fallback_motion}'.",
        )
    if len(candidates) > 1:
        raise ConstraintViolation(
            "coordination",
            f"WHEN monitor '{monitor.id}' on motion '{motion.id}' falls back to "
            f"'{monitor.fallback_motion}', which is realized by more than one constraint "
            f"handler ({', '.join(unit.id for unit in candidates)}), so nothing says "
            "which of them holds while the gated motion waits. Name the handler's own "
            "motion.",
        )
    fallback = candidates[0]
    if state is not None:
        if fallback.fsm_state and fallback.fsm_state != state:
            raise ConstraintViolation(
                "coordination",
                f"WHEN monitor '{monitor.id}' on motion '{motion.id}' fires "
                f"'{monitor.event_name}', which leaves '{state}', but its hold '{fallback.id}' "
                f"runs in '{fallback.fsm_state}' -- a hold waits in the one state it runs in",
            )
        fallback.fsm_state = state
        if motion.id not in fallback.fsm_when_gate_motions:
            fallback.fsm_when_gate_motions.append(motion.id)
        return
    if not motion.fsm_state:
        raise ConstraintViolation(
            "coordination",
            f"WHEN monitor '{monitor.id}' fires '{monitor.event_name}', which no "
            f"reaction consumes, so '{motion.id}' is gated inside its own state -- but "
            "it names no 'runs-in' state to hold in.",
        )
    if motion.when_gate_hold and motion.when_gate_hold["id"] != fallback.id:
        raise ConstraintViolation(
            "coordination",
            f"'{motion.id}' is gated by two WHEN monitors naming different holds "
            f"('{motion.when_gate_hold['id']}', '{fallback.id}'); one motion holds "
            "while it waits.",
        )
    monitor.opens_gate = True
    motion.has_when_gate = True
    motion.when_gate_hold = {"id": fallback.id}
    fallback.is_when_gate_hold = True


def wire_monitor_event(monitor, event_by_uri: dict, namespace) -> str | None:
    """Name MONITOR's event as the FSM does; None when it raises none.

    Raises:
        ConstraintViolation: the event is not one the FSM declares.
    """
    if not monitor.is_edge_triggered:
        return None
    event_name = event_by_uri.get(monitor.event_uri)
    if event_name is None:
        raise ConstraintViolation(
            "coordination",
            f"monitor '{monitor.id}' triggers '{monitor.event_uri}', which the FSM "
            f"'{namespace}' does not declare.",
        )
    monitor.fsm_namespace = namespace
    monitor.event_name = event_name
    return event_name


def resolve_occurrence_events(motions, token_by_uri: dict, namespace) -> None:
    """Resolve each announced event to the enum token the generated FSM names it by.

    A monitor announces events it need not fire itself, so the tokens come from the FSM's own
    table rather than from the monitor's trigger.

    Raises:
        ConstraintViolation: a monitor announces an event no imported FSM declares, so there is
            no table to read the IRI from.
    """
    for motion in motions:
        for monitor in [*motion.when_monitors, *motion.while_monitors, *motion.until_monitors]:
            ros = monitor.ros
            if ros is None or ros.occurrence_path is None:
                continue
            tokens = []
            for uri in ros.occurrence_events:
                token = token_by_uri.get(uri)
                if token is None:
                    raise ConstraintViolation(
                        "coordination",
                        f"monitor '{monitor.id}' announces '{uri}', which no imported FSM "
                        "declares; an event with no IRI table has nothing to publish from",
                    )
                tokens.append(token)
            ros.occurrence_events = tokens
            ros.occurrence_namespace = namespace


def apply_fsm_gate_calls(motions) -> None:
    """Fold each hold motion's WHEN-evaluation gate calls.

    The gated motion's id plus its when-signature capability booleans, so the generated call is
    built from the same flags the function's own signature is.
    """
    by_id = {motion.id: motion for motion in motions}
    for motion in motions:
        if not motion.has_when_gate:
            continue
        hold = by_id[motion.when_gate_hold["id"]]
        motion.when_gate_hold = {"id": hold.id, "index": hold.index}
    for fallback in motions:
        fallback.fsm_when_gate_calls = [
            {
                "gid": gate.id,
                "needs_state": gate.when_needs_state,
                "needs_data": gate.when_needs_data,
                "needs_robot": gate.when_needs_robot,
            }
            for gate in map(by_id.__getitem__, fallback.fsm_when_gate_motions)
        ]
