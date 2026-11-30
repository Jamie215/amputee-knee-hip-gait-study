"""Measurement setup: which sensor node sits on which segment, and which joints to compute.

A setup is a small YAML file (see configs/setups/). Nothing else in gaitimu hard-codes
segment names: adding a joint means adding a node and a few lines of YAML.

Example::

    name: two_node_knee
    hardware: legacy_dual        # legacy_dual (2 Nano boards) | hub (future N-port hub)
    sample_rate_hz: 50
    segments:
      - {name: thigh, node: thigh, placement: lateral femur}
      - {name: shank, node: shank, placement: lateral, over the fibula}
    joints:
      - {name: knee, parent: thigh, child: shank, type: hinge}
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Union

import yaml

JOINT_TYPES = ("hinge", "ball")
HARDWARE_TYPES = ("legacy_dual", "hub", "simulated")


@dataclass
class Segment:
    name: str
    node: Union[str, int]          # node id: 'thigh'/'shank' for legacy_dual, port number for hub
    placement: str = ""
    kind: str = "body"             # body | socket | pylon (prosthetic components are rigid)


@dataclass
class Joint:
    name: str
    parent: str                    # proximal segment
    child: str                     # distal segment
    type: str = "hinge"            # hinge (knee) | ball (hip)
    flexion_positive: bool = True  # report flexion as positive angles


@dataclass
class Setup:
    name: str
    segments: List[Segment]
    joints: List[Joint]
    hardware: str = "legacy_dual"
    sample_rate_hz: float = 50.0
    side: Optional[str] = None
    notes: str = ""
    extra: Dict = field(default_factory=dict)

    def __post_init__(self):
        self.validate()

    # ------------------------------------------------------------------ #
    def validate(self) -> None:
        if len(self.segments) < 2:
            raise ValueError("a setup needs at least two segments (one joint)")
        names = [s.name for s in self.segments]
        if len(set(names)) != len(names):
            raise ValueError(f"duplicate segment names: {names}")
        nodes = [s.node for s in self.segments]
        if len(set(map(str, nodes))) != len(nodes):
            raise ValueError(f"two segments share a node: {nodes}")
        if self.hardware not in HARDWARE_TYPES:
            raise ValueError(f"hardware must be one of {HARDWARE_TYPES}")
        if not self.joints:
            raise ValueError("a setup needs at least one joint")
        for j in self.joints:
            if j.type not in JOINT_TYPES:
                raise ValueError(f"joint {j.name}: type must be one of {JOINT_TYPES}")
            for seg in (j.parent, j.child):
                if seg not in names:
                    raise ValueError(f"joint {j.name} references unknown segment {seg!r}")
            if j.parent == j.child:
                raise ValueError(f"joint {j.name}: parent and child are the same segment")
        jnames = [j.name for j in self.joints]
        if len(set(jnames)) != len(jnames):
            raise ValueError(f"duplicate joint names: {jnames}")

    def segment(self, name: str) -> Segment:
        for s in self.segments:
            if s.name == name:
                return s
        raise KeyError(name)

    def segment_for_node(self, node) -> Optional[Segment]:
        for s in self.segments:
            if str(s.node) == str(node):
                return s
        return None

    @property
    def segment_names(self) -> List[str]:
        return [s.name for s in self.segments]

    def to_dict(self) -> Dict:
        return {
            "name": self.name,
            "hardware": self.hardware,
            "sample_rate_hz": self.sample_rate_hz,
            "side": self.side,
            "notes": self.notes,
            "segments": [vars(s) for s in self.segments],
            "joints": [vars(j) for j in self.joints],
        }

    @classmethod
    def from_dict(cls, d: Dict) -> "Setup":
        known = {"name", "hardware", "sample_rate_hz", "side", "notes", "segments", "joints"}
        return cls(
            name=d["name"],
            hardware=d.get("hardware", "legacy_dual"),
            sample_rate_hz=float(d.get("sample_rate_hz", 50.0)),
            side=d.get("side"),
            notes=d.get("notes", ""),
            segments=[Segment(**s) for s in d["segments"]],
            joints=[Joint(**j) for j in d["joints"]],
            extra={k: v for k, v in d.items() if k not in known},
        )


def load_setup(path: Union[str, Path]) -> Setup:
    with open(path) as f:
        return Setup.from_dict(yaml.safe_load(f))
