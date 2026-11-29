# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The MuJoCo backend: the common scene composed as mj_kdl_wrapper's model instances, the
element table its program resolves names through, its build checks and its Python scene spec.

Every asset missing on this machine is reported at once, before a build; what an asset holds
is mj_kdl_wrapper's to check as it composes the scene.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

from motion_spec_dsl.vocab import GEOM_ENT, SENSORS
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdflib import URIRef
from scene_dsl.rdf_parser.kinematics import body_of_frame, kinematic_graphs, root_frame_of
from scene_dsl.rdf_parser.mapped_inertia import model_path

from motion_spec.classes.bindings import CameraBinding
from motion_spec.classes.scene import MissingAssets


@dataclass
class MjcfInstance:
    """One mapped model composed into the scene as an mj_kdl_wrapper ModelInstance: its file,
    the element it mounts on (none: the world), its placement there, and whether it takes the
    torque mode a driven root needs."""

    id: str
    path: str
    parent_instance: str | None = None
    parent_name: str | None = None
    parent_kind: str | None = None
    torque: bool = False
    # a free body: a freejoint on a root with no joint of its own
    free: bool = False
    pos: list[float] | None = None
    quat: list[float] | None = None
    # drawn each run: the sampled position, rotated and placed on the frame it is stated against
    draw: str | None = None
    draw_rotation: list[float] | None = None
    draw_base_pos: list[float] | None = None
    draw_base_quat: list[float] | None = None
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    quat_w: float = 1.0
    type: str = field(default="MjcfInstance")


@dataclass
class MjcfSceneFrame:
    """A frame the scene declares, marked on the body that carries it.

    The runtime draws and addresses these as sites, so what the model states about where
    things are is visible in the scene rather than only inside the placement arithmetic.
    """

    instance: str
    body: str
    name: str
    uri: str = field(default="")
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    quat_w: float = 1.0
    segment: str | None = None
    body_segment: str | None = None
    tree: str | None = None
    type: str = field(default="MjcfSceneFrame")


@dataclass
class MjcfSceneCamera:
    """A camera on a static scene frame, built into the composed scene on that frame's body."""

    name: str
    instance: str
    body: str
    fovy_deg: float
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    quat_w: float = 1.0
    type: str = field(default="MjcfSceneCamera")


@dataclass
class MjcfSceneSpec:
    """The scene: robots, objects, cameras and the control timestep."""

    timestep_s: float
    # the model's field in the anchor's axes, which the simulator's world shares
    gravity: list[float]
    instances: list[MjcfInstance] = field(default_factory=list)
    # per element IRI the program looks up: the instance holding it and its name there
    elements: dict[str, dict] = field(default_factory=dict)
    cameras: list[CameraBinding] = field(default_factory=list)
    frames: list[MjcfSceneFrame] = field(default_factory=list)
    static_cameras: list[MjcfSceneCamera] = field(default_factory=list)
    type: str = field(default="MjcfSceneSpec")


def mjcf_scene(model, scene, trees=(), bodies=(), joints=()) -> MjcfSceneSpec:
    """SCENE composed as mj_kdl_wrapper builds it: every tree an agent's models map as one
    ModelInstance mounted where the scene bolts its root, every object with its MJCF asset, the
    marked frames as sites and the static cameras on them; and, for the BODIES, JOINTS, sensors
    and cameras the program looks up, the instance holding each and its name in that model.

    Raises:
        RuntimeError: an asset is in a ROS package and ROS is not on the path.
        MissingAssets: an asset's file is not on this machine.
    """
    # the readers' package imports the IR builder, which imports this module
    from motion_spec.rdf_parser import quantities
    from motion_spec.rdf_parser.agents import (
        agent_assemblies,
        agent_bindings,
        fixed_attachments,
        model_name,
        scene_graph,
        scene_kinematics,
    )
    from motion_spec.rdf_parser.model import local_name

    graph = model.graph
    scene_trees, holders = scene_kinematics(model)
    attach_by_body, _root = fixed_attachments(model)
    anchor = quantities.anchor_frame(model)
    rows = [row for rows in agent_bindings(model).values() for row in rows]
    instance_trees = {row["tree"] for row in rows}
    driven = {assembly.tree for assembly in agent_assemblies(model)}
    # an object's bodies are its instance's: the root it spawns and the others its model maps
    object_of_body = {obj.body_iri: obj.id for obj in scene.objects} | {
        secondary: obj.id for obj in scene.objects for secondary in obj.secondary_entities
    }

    def instance_of(body) -> str:
        """The instance composing BODY: an object's, or the innermost composed tree holding it;
        none for a body of the scene itself."""
        if str(body) in object_of_body:
            return object_of_body[str(body)]
        return next(
            (local_name(tree) for tree in holders.get(body, ()) if tree in instance_trees), ""
        )

    def mount(attachment) -> tuple:
        """The (instance, element, kind) ATTACHMENT mounts by; none when it stands in the world."""
        kind, name, _frame, parent_body, _host_frame = attachment
        if kind == "World":
            return None, None, None
        # an object's site stands at its root frame, a model's at the frame it hosts the mount by
        if str(parent_body) in object_of_body:
            name = local_name(quantities.placement_frame(model, parent_body))
        return instance_of(parent_body), name, kind

    mjcf = MjcfSceneSpec(timestep_s=scene.timestep_s, gravity=scene.gravity, cameras=scene.cameras)
    for obj in scene.objects:
        try:
            asset_path = model_path(URIRef(obj.asset_iri), graph)
        except ImportError as missing:
            raise RuntimeError(
                f"asset '{obj.asset_iri}' is in a ROS package, which cannot be located without ROS "
                f"on the path: source /opt/ros/$ROS_DISTRO/setup.bash (and the workspace's own "
                f"setup) in the shell this is running from, then try again"
            ) from missing
        body = URIRef(obj.body_iri)
        attachment = attach_by_body.get(body, ("World", "", body, None, None))
        parent_instance, parent_name, parent_kind = mount(attachment)
        mjcf.instances.append(
            MjcfInstance(
                id=obj.id,
                path=str(asset_path),
                parent_instance=parent_instance,
                parent_name=parent_name,
                parent_kind=parent_kind,
                free=not obj.fixed,
                pos=obj.pos,
                quat=obj.quat,
                draw=obj.draw,
                draw_rotation=obj.draw_rotation,
                draw_base_pos=obj.draw_base_pos,
                draw_base_quat=obj.draw_base_quat,
            )
        )
    # every tree an agent's models map is one instance, mounted where the scene bolts its root
    for row in rows:
        root_frame = root_frame_of(row["tree"], graph).id
        root_body = body_of_frame(root_frame, graph)
        attachment = attach_by_body.get(root_body, ("World", "", root_frame, None, None))
        position, orientation = quantities.placement_of(model, attachment, anchor)
        parent_instance, parent_name, parent_kind = mount(attachment)
        instance_id = local_name(row["tree"])
        mjcf.instances.append(
            MjcfInstance(
                id=instance_id,
                path=row["path"],
                parent_instance=parent_instance,
                parent_name=parent_name,
                parent_kind=parent_kind,
                torque=row["tree"] in driven,
                pos=position,
                quat=orientation,
            )
        )

    # hosts first: an instance mounts on an element of one already composed
    host_of = {instance.id: instance.parent_instance or "" for instance in mjcf.instances}

    def depth(instance_id) -> int:
        host = host_of.get(instance_id, "")
        return 1 + depth(host) if host else 0

    mjcf.instances.sort(key=lambda instance: depth(instance.id))

    missing = sorted(
        {instance.path for instance in mjcf.instances if not Path(instance.path).is_file()}
    )
    if missing:
        raise MissingAssets(missing)

    merged_scene, _documents = scene_graph(model)
    static_bodies = {
        body.id: body
        for kgraph in kinematic_graphs(merged_scene, scene_trees)
        for body in (
            *kgraph.free_bodies.values(),
            *(body for tree in kgraph.trees for body in tree.bodies.values()),
        )
    }
    mjcf.frames = scene_frames(model, static_bodies, trees, instance_of)
    mjcf.static_cameras = static_cameras(model, mjcf, static_bodies, anchor)
    for instance in mjcf.instances:
        for name, components, default in PLACEMENT_VECTORS:
            expand_vector(instance, name, components, default)

    # what the program looks up, by IRI: the instance holding it and its name in that model
    child_of_joint = {
        joint: body for tree in scene_trees for body, joint in tree.parent_joint.items()
    }
    for body in bodies:
        instance = instance_of(body)
        mjcf.elements[str(body)] = {
            "instance": instance,
            "name": (instance and model_name(model, body)) or local_name(body),
        }
    for joint in joints:
        mjcf.elements[str(joint)] = {
            "instance": instance_of(child_of_joint[joint]),
            "name": local_name(joint),
        }
    added_cameras = {camera.name for camera in mjcf.static_cameras}
    for assembly in agent_assemblies(model):
        for sensor in assembly.sensors:
            frame_body = body_of_frame(graph.value(URIRef(sensor.uri), SENSORS.frame), graph)
            mjcf.elements[sensor.uri] = {"instance": instance_of(frame_body), "name": sensor.id}
        for camera in assembly.cameras:
            instance = instance_of(body_of_frame(URIRef(camera.frame_uri), graph))
            # a camera the scene adds keeps its id; a model's own, its authored name
            authored = instance and camera.id not in added_cameras
            mjcf.elements[camera.uri] = {
                "instance": instance,
                "name": local_name(URIRef(camera.uri)) if authored else camera.id,
            }

    return mjcf


def scene_frames(
    model, static_bodies: dict, trees, instance_of
) -> list[MjcfSceneFrame]:
    """The marked frames of the static bodies, as the sites the runtime adds: placed on their
    body, or by the tree segment a drawn frame stands for.
    """
    from motion_spec.rdf_parser import quantities
    from motion_spec.rdf_parser.agents import model_name
    from motion_spec.rdf_parser.model import local_name

    graph = model.graph
    frames = []
    marked = [
        (body.id, frame)
        for body in static_bodies.values()
        for frame in body.frames
        if frame != body.root_frame.id and GEOM_ENT.Frame in get_node_types(graph, frame)
    ]
    # a site name carries its body only on a clash
    counts = Counter(local_name(frame) for _body, frame in marked)
    drawn_frames = {
        entry["iri"]: (tree["cpp_name"], entry) for tree in trees for entry in tree["unplaced_frames"]
    }
    anchor_body = body_of_frame(quantities.anchor_frame(model), graph)
    for body, frame in marked:
        name = local_name(frame)
        instance = instance_of(body)
        # the body the scene is anchored at is MuJoCo's worldbody
        body_name = (
            "world"
            if body == anchor_body
            else (instance and model_name(model, body)) or local_name(body)
        )
        site = f"{body_name}_{name}" if counts[name] > 1 else name
        if str(frame) in drawn_frames:
            tree, entry = drawn_frames[str(frame)]
            frames.append(
                MjcfSceneFrame(
                    instance=instance,
                    body=body_name,
                    name=site,
                    uri=str(frame),
                    segment=entry["name"],
                    body_segment=entry["body"],
                    tree=tree,
                )
            )
            continue
        placement = quantities.frame_placement(
            model, frame, quantities.placement_frame(model, body)
        )
        # left out rather than invent a spot at the body's origin
        if placement is None:
            continue
        position, orientation = placement
        frames.append(
            MjcfSceneFrame(
                instance=instance,
                body=body_name,
                name=site,
                uri=str(frame),
                **dict(zip(("pos_x", "pos_y", "pos_z"), position)),
                **dict(zip(("quat_x", "quat_y", "quat_z", "quat_w"), orientation)),
            )
        )

    return frames


def static_cameras(model, scene: MjcfSceneSpec, static_bodies: dict, anchor) -> list:
    """The cameras the scene mounts rather than a robot: on a marked frame's body, or in the world
    when the camera's frame is posed against the anchor.
    """
    from motion_spec.rdf_parser import quantities

    cameras = []
    frames_by_uri = {frame.uri: frame for frame in scene.frames}
    for camera in scene.cameras:
        frame = frames_by_uri.get(camera.frame_uri)
        if frame is not None:
            cameras.append(
                MjcfSceneCamera(
                    name=camera.id,
                    instance=frame.instance,
                    body=frame.body,
                    fovy_deg=camera.fovy_deg,
                    pos_x=frame.pos_x,
                    pos_y=frame.pos_y,
                    pos_z=frame.pos_z,
                    quat_x=frame.quat_x,
                    quat_y=frame.quat_y,
                    quat_z=frame.quat_z,
                    quat_w=frame.quat_w,
                )
            )
            continue
        # a frame posed against the anchor stands in the world, not on its body
        camera_frame = URIRef(camera.frame_uri)
        if body_of_frame(camera_frame, model.graph) not in static_bodies:
            continue
        placement = quantities.frame_placement(model, camera_frame, anchor)
        if placement is None:
            continue
        position, orientation = placement
        cameras.append(
            MjcfSceneCamera(
                name=camera.id,
                instance="",
                body="",
                fovy_deg=camera.fovy_deg,
                **dict(zip(("pos_x", "pos_y", "pos_z"), position)),
                **dict(zip(("quat_x", "quat_y", "quat_z", "quat_w"), orientation)),
            )
        )

    return cameras


PLACEMENT_VECTORS = (
    ("pos", ("x", "y", "z"), None),
    ("quat", ("x", "y", "z", "w"), [0.0, 0.0, 0.0, 1.0]),
)


def expand_vector(item, name: str, components, default) -> None:
    """Expand a vector field into its `<name>_<component>` parts.

    Raises:
        ConstraintViolation: the value is present but does not have one number per component.
    """
    values = getattr(item, name)
    if values is None:
        values = list(default) if default is not None else [0.0] * len(components)
    if not isinstance(values, list) or len(values) != len(components):
        raise ConstraintViolation(
            "scene",
            f"Scene item '{item.id}' has invalid '{name}'; expected {len(components)} values.",
        )
    for component, value in zip(components, values):
        setattr(item, f"{name}_{component}", float(value))


def mj_kdl_build_checks(checks: list, env, on_progress) -> None:
    """What mj_kdl_wrapper's configure needs, and mj_kdl_wrapper at the pinned version."""
    from motion_spec.health import (
        HealthCheck,
        cmake_library_path,
        cmake_package_path,
        remedy,
        which,
    )
    from motion_spec.setup import shipped_pin

    for name, library in (("OpenGL", "GL"), ("EGL", "EGL")):
        on_progress(len(checks), name)
        path = cmake_library_path(library, env=env)
        checks.append(
            HealthCheck(
                "build[mujoco]", name, "shared library", path, path is not None, remedy(name)
            )
        )
    on_progress(len(checks), "ffmpeg")
    path = which("ffmpeg", env)
    checks.append(
        HealthCheck(
            "build[mujoco]", "ffmpeg", "executable", path, path is not None, remedy("ffmpeg")
        )
    )
    # the generated CMakeLists requires the pinned version
    version = shipped_pin("mj_kdl_wrapper").version.lstrip("v")
    on_progress(len(checks), "mj_kdl_wrapper")
    path = cmake_package_path("mj_kdl_wrapper", version=version, env=env)
    checks.append(
        HealthCheck(
            "build[mujoco]",
            f"mj_kdl_wrapper {version}",
            "CMake package",
            path,
            path is not None,
            remedy("mj_kdl_wrapper"),
            name="mj_kdl_wrapper",
        )
    )


def mjk_scene_spec(scene: MjcfSceneSpec):
    """SCENE as mj_kdl_wrapper's Python scene spec, field for field what robot.stg builds in C++.
    A drawn instance stands where the model places it: this side draws no sample.

    Returns:
        an `mj_kdl_wrapper.SceneSpec`
    """
    import mj_kdl_wrapper as mjk

    spec = mjk.SceneSpec()
    spec.timestep = scene.timestep_s
    spec.gravity = tuple(scene.gravity)
    spec.use_stage = True

    instances = []
    for composed in scene.instances:
        instance = mjk.ModelInstance()
        instance.id = composed.id
        instance.mjcf_path = composed.path
        if composed.parent_kind:
            instance.parent = mjk.ElementRef(
                composed.parent_instance,
                composed.parent_name,
                getattr(mjk.ElementKind, composed.parent_kind),
            )
        if composed.torque:
            instance.modes = [mjk.CtrlModeSpec()]
        instance.free = composed.free
        instance.pos = [composed.pos_x, composed.pos_y, composed.pos_z]
        instance.quat = [composed.quat_x, composed.quat_y, composed.quat_z, composed.quat_w]
        instances.append(instance)
    spec.instances = instances

    sites = []
    for frame in scene.frames:
        site = mjk.SiteSpec()
        site.instance = frame.instance
        site.body = frame.body
        site.name = frame.name
        site.pos = [frame.pos_x, frame.pos_y, frame.pos_z]
        site.quat = [frame.quat_x, frame.quat_y, frame.quat_z, frame.quat_w]
        sites.append(site)
    spec.sites = sites

    cameras = []
    for camera in scene.static_cameras:
        camera_spec = mjk.CameraSpec()
        camera_spec.name = camera.name
        camera_spec.instance = camera.instance
        camera_spec.body = camera.body
        camera_spec.pos = [camera.pos_x, camera.pos_y, camera.pos_z]
        camera_spec.quat = [camera.quat_x, camera.quat_y, camera.quat_z, camera.quat_w]
        camera_spec.fovy = camera.fovy_deg
        cameras.append(camera_spec)
    spec.cameras = cameras
    return spec


def mj_kdl_toolchain(config_dir: Path) -> str | None:
    """The MuJoCo version an mj_kdl_wrapper install links, from the paths its CMake config
    exports in CONFIG_DIR; None when none names one."""
    import re

    for exported in config_dir.glob("*.cmake"):
        if mujoco := re.search(r"mujoco-(\d+\.\d+\.\d+)", exported.read_text()):
            return mujoco.group(1)
    return None


def mj_kdl_view(model, poses: list, title: str, headless: bool) -> None:
    """Compose MODEL's scene in mj_kdl_wrapper, put each `(root, tip, home)` of POSES at its home,
    print what was composed, and open the viewer titled TITLE unless HEADLESS."""
    import mj_kdl_wrapper as mjk

    from motion_spec.rdf_parser.agents import world_trees
    from motion_spec.rdf_parser.scene import read_scene

    scene = mjcf_scene(
        model, read_scene(model), world_trees(model), [body for pose in poses for body in pose[:2]]
    )
    spec = mjk_scene_spec(scene)
    env = mjk.Env.build(spec)
    try:
        # kept alive: the env drives a robot only while it lives
        robots = []
        for root, tip, home in poses:
            root_element, tip_element = scene.elements[str(root)], scene.elements[str(tip)]
            robot = env.create_robot_by_ref(
                mjk.ElementRef(root_element["instance"], root_element["name"], mjk.ElementKind.Body),
                mjk.ElementRef(tip_element["instance"], tip_element["name"], mjk.ElementKind.Body),
            )
            q = home[: robot.n_joints]
            robot.set_joint_pos(q)
            robot.set_control_mode(mjk.CtrlMode.POSITION)
            robot.jnt_pos_cmd = q
            robots.append(robot)
        print(f"timestep: {spec.timestep} s, floor at the anchor (z = {spec.floor_z} m)")
        for instance in spec.instances:
            parent = instance.parent
            mount = f"{parent.instance} {parent.kind} '{parent.name}'" if parent else "world"
            print(f"instance: {instance.id} {instance.mjcf_path} @ {mount}")
            print(f"       pos {list(instance.pos)} quat {list(instance.quat)}")
        print(f"cameras: {[env.model.camera(i).name for i in range(env.model.ncam)]}")
        if headless:
            return
        viewer = mjk.Viewer()
        viewer.open(env, title)
        try:
            while True:
                env.update()
                if not env.step():
                    break
                viewer.pace()  # step() never sleeps; unpaced, the render thread starves
        finally:
            viewer.close()
    finally:
        env.close()
