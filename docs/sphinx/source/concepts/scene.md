# Scene

The scene says what exists: objects, agents, their bodies, frames and joints,
and the simulation model behind each. The motion model refers to these by name;
it never uses simulator names directly.

Scenes are written in [scene-dsl](https://github.com/secorolab/scene-dsl), in
two layers.

## What exists: `.scene`

```scene
obj set (ns=pps_env) objects {
    object cube
}
```

```scene
agn set (ns=pps_agn) agents {
    agent arm1,
    agent gripper1
}
```

```scene
scene (ns=pps_scene) pick_and_place_scene {
    obj set <objects>
    ws comp <comp_table>
    agn set <agents>
}
```

This layer has no geometry. It names the cube, the table, the workspaces on the
table, and two agents: the arm and the gripper.

## Where things are: `.scenex`

The second layer adds bodies with frames, joints between them, and one concrete
**scene instance**.

Robots come from kinematic trees. [Example 01](../reference/examples.md#01-pick-and-place) reuses a shared file that mounts a
force-torque sensor and a gripper on a Kinova Gen3:

```scenex
ktree inst (ns=kfg) kinova of <kinova_tree>
ktree inst (ns=kfg) gripper of <gripper_tree>
```

The names `kinova` and `gripper` are what the motion model uses:
`<kinova.joint_3>`, `<gripper.base.pinch>`.

The example's own tree adds the table, with a frame for each place the cube
rests:

```scenex
        frame pick_spot {
            pose pick_spot_in_table_top {
                wrt: <table.table_top>
                xyz: (0.50, 0.0, 0.04) m
                orientation: euler { axes: xyz extrinsic angles: (0, 0, 0) unit: deg }
            }
        }
```

Fixed joints attach the table to the world and the arm to the table:

```scenex
        fixed arm_on_table {
            parent: <table.table_top>
            child: <kinova.base_link.base_link_origin>
        }
```

## The scene instance

The scene instance binds every object and agent to a model file and maps scene
names to names in that file:

```scenex
    agn <agents.arm1> {
        model kinova-mjc as mjcf {
            sys path = '~/.cache/mj_kdl_wrapper/assets/kinova_gen3/gen3.xml'
            map tree <kinova> to "base_link"
        }
```

A free object gets a body in the instance's kinematic graph, placed against a
frame:

```scenex
        body cube {
            frame cube_origin {
                pose cube_in_world {
                    wrt: <world_tree.world_body.world>
                    xyz: (0.50, 0.0, 0.76) m
                    orientation: euler { axes: xyz extrinsic angles: (0, 0, 0) unit: deg }
                }
            }
        }
```

Sensors belong to the agent that carries them:

```scenex
        force-torque wrist_ft {
            frame: <ft_tree.wrist_ft_body.wrist_ft_site>
            observes: force torque
            update-rate: 1000.0 Hz
        }
```

The execution context selects the instance with
`runs-scene: <pick_and_place_scene_mjc>`.

## How the motion model uses the scene

Frames
: In every measured quantity: `of: <gripper.base.pinch>`,
  `wrt: <kinova.base_link.base_link_origin>`. See
  [Quantities](quantities.md).

Joints
: In joint quantities: `joint: <kinova.joint_3>`.

Sensors
: In a measured wrench: `ft-sensor: <wrist_ft>`.

Agents
: In every solver: `agent: <agents.arm1>`. See [Control](control.md).

Objects and workspaces
: As subjects of published poses: `<objects.cube>`. See
  [ROS](communication.md).

## Look at a scene

```bash
motion-spec view pick_and_place.robmot
```

This composes the model's scene in MuJoCo and opens the viewer, without
generating a controller. Each arm stands at the `home` of the robot
configuration the model declares. `--headless` prints the composition and opens
nothing.

## Sampled positions

A position may be drawn at program start instead of written as numbers. A
distribution is declared in the `.scenex` file and used in a pose with
`xyz: sample <distribution> m`. The draw is seeded by `[sampling] seed` in the
robot configuration, and the seed and every drawn value are recorded in the
frame log and in the run's provenance.

No shipped example samples a position; which poses may be drawn has not been
checked for this page.
