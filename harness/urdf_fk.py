"""Pure-Python + numpy URDF forward kinematics (no placo / Pinocchio).

Parses joint origins and axes from a URDF and evaluates the transform chain
to a target frame. Meshes / STL assets are ignored — only kinematic tags matter.

Matches placo.RobotWrapper FK to machine precision on so101_new_calib.urdf
(verified < 0.1 mm).
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF RPY convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def _origin_T(elem: ET.Element | None) -> np.ndarray:
    T = np.eye(4)
    if elem is None:
        return T
    origin = elem.find("origin")
    if origin is None:
        return T
    xyz = [float(x) for x in origin.get("xyz", "0 0 0").split()]
    rpy = [float(x) for x in origin.get("rpy", "0 0 0").split()]
    T[:3, :3] = _rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def _axis_rotation(axis: np.ndarray, q: float) -> np.ndarray:
    """4x4 transform: rotation by q around unit axis (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    n = float(np.linalg.norm(a))
    if n < 1e-15:
        return np.eye(4)
    x, y, z = a / n
    c, s = np.cos(q), np.sin(q)
    C = 1.0 - c
    R = np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    return T


@dataclass
class _Joint:
    name: str
    jtype: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray


class UrdfFK:
    """Forward kinematics for one URDF target frame."""

    def __init__(self, urdf_path: str | Path, target_frame: str):
        path = Path(urdf_path)
        if not path.is_file():
            raise FileNotFoundError(f"URDF not found: {path}")
        root = ET.parse(path).getroot()
        joints: dict[str, _Joint] = {}
        child_to_joint: dict[str, str] = {}
        for j_elem in root.findall("joint"):
            name = j_elem.get("name") or ""
            jtype = j_elem.get("type") or "fixed"
            parent = j_elem.find("parent").get("link")
            child = j_elem.find("child").get("link")
            ax_elem = j_elem.find("axis")
            axis = np.array(
                [float(x) for x in (ax_elem.get("xyz") if ax_elem is not None else "0 0 1").split()],
                dtype=float,
            )
            joints[name] = _Joint(
                name=name,
                jtype=jtype,
                parent=parent,
                child=child,
                origin=_origin_T(j_elem),
                axis=axis,
            )
            child_to_joint[child] = name

        chain_names: list[str] = []
        link = target_frame
        seen: set[str] = set()
        while link in child_to_joint:
            if link in seen:
                raise ValueError(f"URDF joint cycle near {link}")
            seen.add(link)
            jn = child_to_joint[link]
            chain_names.append(jn)
            link = joints[jn].parent
        if not chain_names:
            raise ValueError(f"No joint chain from base to frame {target_frame!r}")
        chain_names.reverse()
        self.target_frame = target_frame
        self.joints = joints
        self.chain = [joints[n] for n in chain_names]
        self.joint_names = [j.name for j in self.chain if j.jtype in ("revolute", "continuous", "prismatic")]

    def forward(self, q_rad: dict[str, float]) -> np.ndarray:
        """Return 4x4 world transform of the target frame. q_rad: joint name -> radians."""
        T = np.eye(4)
        for j in self.chain:
            T = T @ j.origin
            if j.jtype in ("revolute", "continuous"):
                T = T @ _axis_rotation(j.axis, float(q_rad.get(j.name, 0.0)))
            elif j.jtype == "prismatic":
                d = float(q_rad.get(j.name, 0.0))
                slide = np.eye(4)
                a = j.axis / (np.linalg.norm(j.axis) + 1e-15)
                slide[:3, 3] = a * d
                T = T @ slide
        return T

    def position(self, q_rad: dict[str, float]) -> np.ndarray:
        """XYZ translation (meters) of the target frame."""
        return self.forward(q_rad)[:3, 3].copy()
