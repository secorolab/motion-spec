# SPDX-License-Identifier: MPL-2.0
"""The solver chain each robot assembly builds, taken from scene-dsl's KDL trees."""

from __future__ import annotations

from rdf_utils.constraints import ConstraintViolation

from motion_spec.classes.bindings import Joint


def chain_for_iri(chains: dict, chain_iri: str) -> dict:
    """The generated C++ builders, joint names and segment lookups for one declared chain.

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
    world_segments = {
        tree["root_iri"]: tree["root"],
        **{segment["iri"]: segment["name"] for segment in tree["segments"]},
    }
    return {
        "name": chain["cpp_name"],
        "tree": tree["cpp_name"],
        "namespace": tree["namespace"],
        "joints": [Joint(joint["local_name"], joint["iri"]) for joint in chain["joints"]],
        "joint_segments": [joint["segment"] for joint in chain["joints"]],
        # the payload is JSON, so an offset goes as its quaternion and translation
        "frames": {
            iri: {
                "index": placement["index"],
                "offset": None
                if placement["offset"] is None
                else {
                    "rotation": placement["offset"].rotation.as_quat().tolist(),
                    "translation": placement["offset"].translation.tolist(),
                },
            }
            for iri, placement in chain["frames"].items()
        },
        "bodies": chain["bodies"],
        "tip_segment": chain["tip_index"],
        "world_root": chain["root"],
        "world_tip": chain["tip"],
        "tree_root": tree["root"],
        "world_segments": world_segments,
    }
