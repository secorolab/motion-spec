# SPDX-License-Identifier: MPL-2.0
"""The solver chain each robot assembly builds, taken from scene-dsl's KDL trees."""

from __future__ import annotations

from rdf_utils.constraints import ConstraintViolation

from motion_spec.classes.bindings import Joint


def chain_for_iri(chains: dict, chain_iri: str) -> dict:
    """The generated C++ builders, MuJoCo joints and segment lookups for one declared chain.

    Parameters:
        chains: every chain the built trees declare, `{chain iri: (tree, chain)}`

    Raises:
        ConstraintViolation: no built tree declares the chain.
    """
    if chain_iri not in chains:
        raise ConstraintViolation(
            "kinematics", f"chain '{chain_iri}' is declared by no tree the scene builds"
        )
    tree, chain = chains[chain_iri]
    # the world model binds measurements to segments, not joints
    segment_by_joint = {
        segment["joint"]["name"]: segment["name"]
        for segment in tree["segments"]
        if segment["joint"] is not None
    }
    iri_by_joint = {
        segment["joint"]["name"]: segment["joint"]["iri"]
        for segment in tree["segments"]
        if segment["joint"] is not None
    }
    for joint in chain["joints"]:
        if joint["name"] not in segment_by_joint:
            raise ConstraintViolation(
                "kinematics",
                f"chain '{chain['name']}' articulates joint '{joint['name']}', which "
                f"no segment of tree '{tree['name']}' carries",
            )
    # a body's root frame has no segment: resolve it through its chain placement
    world_segments = {
        tree["root_iri"]: tree["root"],
        **{segment["iri"]: segment["name"] for segment in tree["segments"]},
    }
    name_by_index = {
        0: chain["root"],
        **{index: world_segments[body] for body, index in chain["bodies"].items()},
    }
    for iri, placement in chain["frames"].items():
        if iri not in world_segments and placement["index"] in name_by_index:
            world_segments[iri] = name_by_index[placement["index"]]
    return {
        "name": chain["cpp_name"],
        "tree": tree["cpp_name"],
        "namespace": tree["namespace"],
        "joints": [Joint(joint["local_name"], iri_by_joint[joint["name"]]) for joint in chain["joints"]],
        "joint_segments": [segment_by_joint[joint["name"]] for joint in chain["joints"]],
        "frames": chain["frames"],
        "bodies": chain["bodies"],
        "tip_segment": chain["tip_index"],
        "world_root": chain["root"],
        "world_tip": chain["tip"],
        "tree_root": tree["root"],
        "world_segments": world_segments,
    }
