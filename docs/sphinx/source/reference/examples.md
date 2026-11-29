# Examples

The models that ship with motion-spec-dsl. `motion-spec examples` copies them
into `src/ms-examples` of the workspace; each link below opens the source
directory.

Every simulated example has a motion model (`.robmot`), a state machine
(`.fsm`), a scene (`.scene`, `.scenex`), a robot configuration (`robot.toml`)
and an acceptance test (`.bdd`, `.bddx`). Shared scene files are in
[`common/`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/common).

## 01 Pick and place

[`01_pick_and_place`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/01_pick_and_place)

One arm picks a cube off a table and places it beside itself, started by a goal
on a ROS action. Losing the cube while carrying it leads to a recovery state.
The running example of these pages; start with
[tutorial 1](../tutorials/pick.md).

## 02 Dual-arm pick and place

[`02_dual_arm_pick_and_place`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/02_dual_arm_pick_and_place)

Two arms facing each other, each picking and placing its own cube in step.
[Tutorial 4](../tutorials/dual.md).

## 03 Base rotation

[`03_base_rotation`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/03_base_rotation)

Turns the arm 120 degrees about its base axis three ways: in joint space, back
along a Cartesian arc, and at a constant angular velocity.

## 04 Drawer opening

[`04_drawer_opening`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/04_drawer_opening)

Pulls a stiff drawer from a free cabinet, then from one the second arm holds
down.

## 05 Dual-arm handover

[`05_dual_arm_handover`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/05_dual_arm_handover)

One arm picks a cube and presents it in mid-air; the other takes it over.

## 06 Arc tracing with admittance

[`06_arc_tracing_with_admittance`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/06_arc_tracing_with_admittance)

Descends to contact, traces an arc, yields to an external force, and traces a
new arc from where the push left the arm.
[Tutorial 3](../tutorials/compliance.md).

## 07 Mobile base driving

[`07_mobile_base_driving`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/07_mobile_base_driving)

Holds a commanded platform velocity: forward, backward, clockwise,
counter-clockwise. [Tutorial 5](../tutorials/mobile.md).

## 08 Mobile base table alignment

[`08_mobile_base_table_alignment`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/08_mobile_base_table_alignment)

A mobile robot with two arms squares itself to the table it is holding, then
stops.

## 09 Pick and place, control modes

[`09_pick_and_place_control_modes`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/09_pick_and_place_control_modes)

The pick and place of [example 01](#01-pick-and-place) with other solvers: velocity inverse
kinematics, joint impedance and position inverse kinematics.

## 10 Real arm pose hold

[`10_real_arm_pose_hold`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/10_real_arm_pose_hold)

On hardware: the arm holds the pose it started in while the gripper cycles.

## 11 Real gripper cycle, FT monitoring

[`11_real_gripper_cycle_ft_monitoring`](https://github.com/secorolab/motion-spec-dsl/tree/main/src/motion_spec_dsl/models/11_real_gripper_cycle_ft_monitoring)

On hardware: the gripper closes and opens while the arm and the force-torque
sensor are only monitored. [Tutorial 6](../tutorials/real.md).
