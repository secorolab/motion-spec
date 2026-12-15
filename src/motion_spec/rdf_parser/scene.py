# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The scene as the model states it: its kinematics as scene-dsl reads and builds them, the
control timestep, the gravity field, the cameras, and every scene object with the body it
spawns, the model that body maps to and its placement.

Nothing here is a backend's: how a simulator composes these into its own scene is its backend's.
"""

from __future__ import annotations

from motion_spec_dsl.vocab import EXEC, GEOM_ENT, QUDT_SCHEMA, RBDYN_COORD
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdf_utils.models.geom_coord import PoseCoordModel, get_orientation_coord_vals
from rdf_utils.models.vocab import URI_GEOM_TYPE_RIGID_BODY
from rdflib import Graph, URIRef
from rdflib.namespace import RDF
from scene_dsl.kdl_tree import build_kdl_trees
from scene_dsl.rdf_parser.kinematics import (
    KinematicGraphModel,
    kinematic_graphs,
    kinematic_trees,
    root_frame_of,
)
from scene_dsl.rdf_parser.mappings import get_model_mappings
from scipy.spatial.transform import RigidTransform

from motion_spec.classes.scene import Scene, SceneObject
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.deployment import read_platform
from motion_spec.rdf_parser.model import local_name, reader, seconds


@reader
def gravity_field(model) -> tuple[URIRef, list[float]]:
    """The uniform gravity field the model states, and its vector in the anchor's axes: the
    simulator's world is the anchor's, and a chain turns the field into its own root's axes
    from these.

    Raises:
        ConstraintViolation: the model states no gravity, or nothing places the frame it is
            stated in within the anchor.
    """
    graph = model.graph
    field = next(graph.subjects(RDF.type, RBDYN_COORD.UniformGravitationalFieldCoordinate), None)
    if field is None:
        raise ConstraintViolation(
            "scene",
            "the model states no gravity, so the simulator's world has no field -- state "
            "'gravity <name> { as-seen-by: <frame> } = (x, y, z) m/s^2' in a shared world block",
        )
    kgraph = scene_kinematics(model)
    field_frame_in_anchor = kgraph.pose_between(
        graph.value(field, RBDYN_COORD["as-seen-by"]), kgraph.anchor.id
    )
    if not isinstance(field_frame_in_anchor, RigidTransform):
        raise ConstraintViolation(
            "scene", "nothing fixes the scene's anchor in the frame gravity is stated in"
        )
    return field, field_frame_in_anchor.rotation.apply(quantities.parse_xyz(model, field)).tolist()


@reader
def read_scene(model) -> Scene:
    """The scene: its timestep, its field, the cameras the agents carry and the scene objects.

    Raises:
        ConstraintViolation: `read_platform` rejects the model, it states no gravity, or nothing
            places the anchor in gravity's frame; an object maps no single root body, or its
            model states no file.
    """
    # agents reads the scene's kinematics through this module
    from motion_spec.rdf_parser.agents import agent_cameras

    graph = model.graph
    timestep = graph.value(URIRef(read_platform(model)["uri"]), EXEC.timestep)

    kgraph = scene_kinematics(model)
    instance = quantities.scene_instance(model)
    objects = []
    for obj, models in instance.object_models.items():
        mapped = [
            (asset_id, mapping.target_id, mapping.entity or "")
            for asset_id, asset in models.items()
            for mapping in get_model_mappings(asset, URI_GEOM_TYPE_RIGID_BODY)
        ]
        if not mapped:
            continue
        # the body the others hang from is spawned; the rest are named, not spawned again
        mapped_bodies = {mapped_body for _asset, mapped_body, _entity in mapped}
        roots = [
            (asset_id, mapped_body)
            for asset_id, mapped_body, _entity in mapped
            if mapped_body not in kgraph.tree_of
            or kgraph.tree_of[mapped_body].parent.get(mapped_body) not in mapped_bodies
        ]
        if len(roots) != 1:
            raise ConstraintViolation(
                "scene",
                f"scene object '{local_name(obj)}' maps {len(roots)} bodies none of its other "
                "bodies hang from -- one is spawned and the rest move with it",
            )
        asset, body = roots[0]
        if asset not in instance.located:
            raise ConstraintViolation("scene", f"asset '{asset}' states no file")
        mount = kgraph.mount(body)
        hosted = quantities.mount_host(model, mount, kgraph) if mount else None
        placement = quantities.placement_of(model, body, mount, kgraph)
        placed = placement if isinstance(placement, RigidTransform) else None
        sampled = placement if isinstance(placement, PoseCoordModel) else None
        sampled_wrt_in_anchor = None
        draw_rotation = None
        if sampled is not None:
            draw_rotation = get_orientation_coord_vals(sampled.orientation_coord, graph)
            if draw_rotation is None:
                raise ConstraintViolation(
                    "scene",
                    f"scene object '{local_name(obj)}' is oriented by the sampled coordinate "
                    f"'{sampled.orientation_coord.id}': the runtime samples positions only",
                )
            sampled_wrt = sampled.relation.wrt_id
            sampled_wrt_in_anchor = kgraph.pose_between(sampled_wrt, kgraph.anchor.id)
            if not isinstance(sampled_wrt_in_anchor, RigidTransform):
                raise ConstraintViolation(
                    "scene",
                    f"scene object '{local_name(obj)}' is sampled against '{sampled_wrt}', which "
                    "nothing fixes in the anchor",
                )
        objects.append(
            SceneObject(
                id=local_name(obj),
                body_iri=str(body),
                asset_iri=str(asset),
                fixed=mount is not None,
                parent_iri=str(hosted[0] if hosted else mount.parent_body) if mount else None,
                pos=placed.translation.tolist() if placed is not None else None,
                quat=placed.rotation.as_quat().tolist() if placed is not None else None,
                draw=model.id(sampled.position_coord.id) if sampled else None,
                draw_uri=str(sampled.position_coord.id) if sampled else "",
                draw_rotation=draw_rotation.as_quat().tolist() if sampled else None,
                draw_base_pos=sampled_wrt_in_anchor.translation.tolist() if sampled else None,
                draw_base_quat=(
                    sampled_wrt_in_anchor.rotation.as_quat().tolist() if sampled else None
                ),
                secondary_entities={
                    str(secondary_body): entity
                    for _asset, secondary_body, entity in mapped
                    if secondary_body != body and entity
                },
            )
        )

    return Scene(
        timestep_s=seconds(
            float(graph.value(timestep, QUDT_SCHEMA.value).toPython()),
            graph.value(timestep, QUDT_SCHEMA.unit),
        ),
        gravity=gravity_field(model)[1],
        cameras=agent_cameras(model),
        objects=objects,
    )


@reader
def scene_graph(model):
    """The imported scene documents on their own, which is what a KDL tree is built from.

    The builder walks every pose relation the graph holds and reads coordinates off each one. A
    motion-spec world quantity is a measurement: it states the frames it relates and carries no
    coordinates at all, so handing the builder the merged graph makes it demand numbers of a
    reading the run has yet to take.

    Returns:
        `(graph, documents, trees)`: the scene documents merged, each one on its own, which is
        what a document's header is generated from, and the kinematic trees read from them once
    """
    graph, documents = Graph(), []
    for document in model.graph.graphs():
        if (None, RDF["type"], GEOM_ENT.KinematicTree) in document:
            graph += document
            documents.append(document)
    return graph, documents, kinematic_trees(graph)


@reader
def world_trees(model) -> list[dict]:
    """Every scene tree as scene-dsl builds it, with the header and namespace its document is
    generated into: the trees the one world model is built from.
    """
    graph, documents, scene_trees = scene_graph(model)
    trees = []
    for tree in build_kdl_trees(graph, scene_trees, [quantities.scene_instance(model)]):
        # generated into the header of the document that declares the tree
        declaring = next(
            document for document in documents if (URIRef(tree["iri"]), RDF.type, None) in document
        )
        header, namespace = model.scene_headers.get(declaring.identifier, (None, None))
        trees.append({**tree, "namespace": namespace, "header": header})
    return trees


@reader
def segment_index(model) -> tuple[dict, dict]:
    """Where the world model holds each element the world trees carry.

    Returns:
        `(segment_by_iri, segment_by_joint)`: the segment name of every tree root, body and frame
        -- a drawn frame's too, which the run adds to its tree at start -- and of the segment each
        joint moves, all by IRI
    """
    segment_by_iri, segment_by_joint = {}, {}
    for tree in world_trees(model):
        segment_by_iri[tree["root_iri"]] = tree["root"]
        for segment in tree["segments"]:
            segment_by_iri[segment["iri"]] = segment["name"]
            if segment["joint"] is not None:
                segment_by_joint[segment["joint"]["iri"]] = segment["name"]
        for frame in tree["unplaced_frames"]:
            segment_by_iri[frame["iri"]] = frame["name"]
    return segment_by_iri, segment_by_joint


@reader
def scene_kinematics(model) -> KinematicGraphModel:
    """The scene's kinematic graph as scene-dsl reads it, standing on the one anchor it declares
    -- never guessed from its roots.

    Raises:
        ConstraintViolation: the scene declares no anchor to stand on, or several.
    """
    graph, _documents, trees = scene_graph(model)
    kgraphs = kinematic_graphs(graph, trees)
    if len(kgraphs) != 1:
        anchors = [str(kgraph.anchor.id) for kgraph in kgraphs]
        raise ConstraintViolation(
            "kinematics",
            f"the scene needs exactly one anchor to stand on, found {len(anchors)}"
            f"{': ' + ', '.join(anchors) if anchors else ''}",
        )
    return kgraphs[0]


def tree_segments(model) -> dict:
    """Every scene element the built trees carry, by IRI, named as the world model names it.

    Every tree the world model holds resolves -- a chain's whole tree, not only the part it
    articulates, and a free body's tree of its own -- so a frame no chain reaches, a fixed
    camera watching the scene, resolves just the same. A body's root frame is where the body's
    segment is, so it resolves to that segment.
    """
    graph = model.graph
    segment_by_iri, _segment_by_joint = segment_index(model)
    return segment_by_iri | {
        str(root_frame_of(URIRef(iri), graph).id): name
        for iri, name in segment_by_iri.items()
        if GEOM_ENT.RigidBody in get_node_types(graph, URIRef(iri))
    }
