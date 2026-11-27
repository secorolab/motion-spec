# SPDX-License-Identifier: MPL-2.0
"""Robots whose assets declare the same name take a prefix, so the scene can be assembled.

MuJoCo merges an asset attached without a prefix into the scene's names as they are, and two
assets that both declare a `black` material fail to attach. The names are read from small MJCF
files written per test.
"""

from __future__ import annotations

from pathlib import Path

from rdflib import URIRef

from motion_spec.classes.scene import MjcfSceneAttachment
from motion_spec.rdf_parser.agents import AgentAssembly, _clashing_agents, mjcf_names

EX = "https://example.test/agents/"


def _mjcf(path: Path, body: str) -> Path:
    path.write_text(f'<mujoco model="{path.stem}">{body}</mujoco>')
    return path


def _assembly(name: str, urdf: Path, prefix: str = "", attachments=(), chain=True):
    return AgentAssembly(
        agent=URIRef(f"{EX}{name}"),
        device="",
        config_key=name,
        sensors=[],
        cameras=[],
        devices=[],
        urdf=str(urdf),
        prefix=prefix,
        owned_trees=[],
        serial_chain=URIRef(f"{EX}{name}/chain") if chain else None,
        root_body=None,
        chain_root="",
        tip="",
        tool_body="",
        tcp_frame="",
        attach_kind="World",
        attach_name="",
        pos=None,
        quat=None,
        attachments=list(attachments),
    )


def test_names_are_read_per_namespace_through_includes(tmp_path: Path) -> None:
    _mjcf(tmp_path / "actuators.xml", '<actuator><motor name="a1" joint="j1"/></actuator>')
    arm = _mjcf(
        tmp_path / "arm.xml",
        '<default><default class="arm"/></default>'
        '<asset><material name="black"/><mesh file="meshes/link0.obj"/></asset>'
        '<worldbody><body name="base"><freejoint name="free"/><geom name="base"/></body>'
        "</worldbody>"
        '<include file="actuators.xml"/>',
    )

    assert mjcf_names(arm) == {
        ("default", "arm"),
        ("material", "black"),
        # A mesh that states no name is named after its file.
        ("mesh", "link0"),
        ("body", "base"),
        ("joint", "free"),
        # A body and a geom may share a name: each kind has its own namespace.
        ("geom", "base"),
        # Every actuator tag shares one namespace, and an included file's elements count.
        ("actuator", "a1"),
    }


def test_an_unreadable_asset_declares_nothing(tmp_path: Path) -> None:
    (tmp_path / "broken.xml").write_text("<mujoco>")
    assert mjcf_names(tmp_path / "broken.xml") == set()
    assert mjcf_names(tmp_path / "missing.xml") == set()


def test_robots_sharing_a_name_unprefixed_are_all_prefixed(tmp_path: Path) -> None:
    black = '<asset><material name="black"/></asset>'
    panda = _assembly("panda", _mjcf(tmp_path / "panda.xml", black))
    ur10 = _assembly("ur10", _mjcf(tmp_path / "ur10.xml", black), chain=False)
    other = _assembly(
        "other", _mjcf(tmp_path / "other.xml", '<asset><material name="red"/></asset>')
    )
    # Already prefixed, so its `black` is `arm1_black` and meets no one's.
    arm1 = _assembly("arm1", _mjcf(tmp_path / "arm1.xml", black), prefix="arm1_")

    clashing = _clashing_agents([panda, ur10, other, arm1], tmp_path / "app.ld.json")

    # A chainless robot is prefixed too: it is attached the same way.
    assert clashing == {panda.agent, ur10.agent}


def test_a_mounted_asset_counts_under_its_own_prefix(tmp_path: Path) -> None:
    gripper = _mjcf(tmp_path / "gripper.xml", '<worldbody><body name="base"/></worldbody>')
    arm = _assembly(
        "arm",
        _mjcf(tmp_path / "arm.xml", '<worldbody><body name="link0"/></worldbody>'),
        attachments=[
            MjcfSceneAttachment(
                id="gripper", path=str(gripper), attach_to="tool", attach_kind="Site", prefix="g_"
            )
        ],
    )
    plain = _assembly(
        "plain", _mjcf(tmp_path / "plain.xml", '<worldbody><body name="base"/></worldbody>')
    )
    mounted_clash = _assembly(
        "other", _mjcf(tmp_path / "other.xml", '<worldbody><body name="g_base"/></worldbody>')
    )

    # The gripper's `base` joins the scene as `g_base`: it meets `other`'s, not `plain`'s.
    assert _clashing_agents([arm, plain], tmp_path / "app.ld.json") == set()
    assert _clashing_agents([arm, plain, mounted_clash], tmp_path / "app.ld.json") == {
        arm.agent,
        mounted_clash.agent,
    }
