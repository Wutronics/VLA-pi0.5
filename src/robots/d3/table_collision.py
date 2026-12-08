"""MuJoCo kinematic collision guard for the measured table in front of D3.

The guard loads the vendor D3 model once, adds a large static box representing
the forbidden tabletop-and-below volume, and performs kinematic contact checks
without stepping simulation.  It has no controller SDK or actuator access.
"""

from __future__ import annotations

from dataclasses import dataclass
from html import escape
import math
from pathlib import Path
import re
import threading
from typing import Iterable


PROJECT_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MODEL_PATH = (
    PROJECT_ROOT / "third_party" / "carm-mujoco" / "models" / "carm_d3_mjcf" / "carm_d3.xml"
)


@dataclass(frozen=True)
class TableCollisionConfig:
    """Forbidden table block expressed in the D3 shoulder/base frame."""

    near_x_m: float
    top_z_m: float
    safety_margin_m: float = 0.02
    path_samples: int = 5
    max_joint_sample_step_rad: float = math.radians(2.0)
    model_path: Path = DEFAULT_MODEL_PATH

    def __post_init__(self) -> None:
        for name in (
            "near_x_m",
            "top_z_m",
            "safety_margin_m",
            "max_joint_sample_step_rad",
        ):
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError(f"{name} must be finite")
        if self.safety_margin_m < 0.0 or self.safety_margin_m > 0.20:
            raise ValueError("safety_margin_m must be in [0, 0.20] m")
        if not isinstance(self.path_samples, int) or self.path_samples < 2:
            raise ValueError("path_samples must be an integer of at least 2")
        if (
            self.max_joint_sample_step_rad <= 0.0
            or self.max_joint_sample_step_rad > math.pi
        ):
            raise ValueError("max_joint_sample_step_rad must be in (0, pi] rad")
        object.__setattr__(self, "model_path", Path(self.model_path).resolve())


@dataclass(frozen=True)
class TableCollision:
    """First unsafe interpolated state found along a requested joint path."""

    path_fraction: float
    body_names: tuple[str, ...]
    joint_position_rad: tuple[float, ...]


def _finite_joint_vector(values: Iterable[float], label: str) -> tuple[float, ...]:
    vector = tuple(float(value) for value in values)
    if len(vector) != 7 or not all(math.isfinite(value) for value in vector):
        raise ValueError(f"{label} must contain seven finite joint values")
    return vector


class D3TableCollisionGuard:
    """Check the full right-arm mesh against an inflated table block."""

    TABLE_GEOM_NAME = "project_table_collision_guard"
    # The D3 right arm cannot reach these extents.  They approximate an
    # unbounded solid while keeping MuJoCo's box dimensions finite.
    _BLOCK_HALF_EXTENT_M = 2.0

    def __init__(self, config: TableCollisionConfig):
        try:
            import mujoco
            import numpy as np
        except ImportError as exc:  # pragma: no cover - environment failure
            raise RuntimeError("mujoco is required for the table collision guard") from exc

        if not config.model_path.is_file():
            raise FileNotFoundError(f"D3 model not found: {config.model_path}")
        self.config = config
        self._mujoco = mujoco
        self._np = np
        xml = config.model_path.read_text(encoding="utf-8")
        mesh_directory = escape(str(config.model_path.parent / "meshes"), quote=True)
        if 'meshdir="meshes"' not in xml:
            raise RuntimeError("unexpected D3 model: relative meshdir was not found")
        xml = xml.replace('meshdir="meshes"', f'meshdir="{mesh_directory}"', 1)

        # Inflate both the near vertical face and the top surface.  The table
        # then occupies X >= near-margin and Z <= top+margin for all useful Y.
        half = self._BLOCK_HALF_EXTENT_M
        inflated_near_x = config.near_x_m - config.safety_margin_m
        inflated_top_z = config.top_z_m + config.safety_margin_m
        center_x = inflated_near_x + half
        center_z = inflated_top_z - half
        table_geom = (
            f'<geom name="{self.TABLE_GEOM_NAME}" type="box" '
            f'pos="{center_x:.12g} 0 {center_z:.12g}" '
            f'size="{half} {half} {half}" rgba="1 0 0 0.25" '
            'contype="1" conaffinity="15"/>'
        )
        # Attach the block to the fixed D3 root body so all configured table
        # coordinates stay in the same shoulder/base frame used by vendor FK.
        # This deliberately avoids baking the model's world-height offset into
        # the guard, which would silently move the table if the MJCF changes.
        root_pattern = r'(<body\s+name="root"[^>]*>)'
        xml, substitutions = re.subn(
            root_pattern, rf"\1{table_geom}", xml, count=1
        )
        if substitutions != 1:
            raise RuntimeError("unexpected D3 model: root body was not found")

        self._model = mujoco.MjModel.from_xml_string(xml)
        self._data = mujoco.MjData(self._model)
        self._table_geom_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_GEOM, self.TABLE_GEOM_NAME
        )
        self._right_joint_qpos_addresses: list[int] = []
        for index in range(1, 8):
            joint_id = mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{index}-RIGHT"
            )
            if joint_id < 0:
                raise RuntimeError(f"official D3 model is missing joint{index}-RIGHT")
            self._right_joint_qpos_addresses.append(
                int(self._model.jnt_qposadr[joint_id])
            )

        self._right_geom_ids: set[int] = set()
        for geom_id in range(self._model.ngeom):
            body_id = int(self._model.geom_bodyid[geom_id])
            body_name = mujoco.mj_id2name(
                self._model, mujoco.mjtObj.mjOBJ_BODY, body_id
            ) or ""
            if body_name.endswith("-RIGHT"):
                self._right_geom_ids.add(geom_id)
        if not self._right_geom_ids:
            raise RuntimeError("official D3 model contains no right-arm collision geometry")
        self._lock = threading.Lock()

    def colliding_bodies(self, joint_position_rad: Iterable[float]) -> tuple[str, ...]:
        """Return right-arm bodies touching the inflated table volume."""
        joint = _finite_joint_vector(joint_position_rad, "joint_position_rad")
        mujoco = self._mujoco
        with self._lock:
            self._data.qpos[:] = 0.0
            self._data.qvel[:] = 0.0
            self._data.qpos[self._right_joint_qpos_addresses] = joint
            mujoco.mj_forward(self._model, self._data)
            bodies: set[str] = set()
            for contact_index in range(self._data.ncon):
                contact = self._data.contact[contact_index]
                first, second = int(contact.geom[0]), int(contact.geom[1])
                if first == self._table_geom_id and second in self._right_geom_ids:
                    robot_geom = second
                elif second == self._table_geom_id and first in self._right_geom_ids:
                    robot_geom = first
                else:
                    continue
                body_id = int(self._model.geom_bodyid[robot_geom])
                name = mujoco.mj_id2name(
                    self._model, mujoco.mjtObj.mjOBJ_BODY, body_id
                )
                bodies.add(name or f"body_{body_id}")
            return tuple(sorted(bodies))

    def first_path_collision(
        self,
        start_joint_rad: Iterable[float],
        target_joint_rad: Iterable[float],
    ) -> TableCollision | None:
        """Check evenly spaced states from the last safe command to target."""
        start = self._np.asarray(
            _finite_joint_vector(start_joint_rad, "start_joint_rad"), dtype=float
        )
        target = self._np.asarray(
            _finite_joint_vector(target_joint_rad, "target_joint_rad"), dtype=float
        )
        max_joint_delta = float(self._np.max(self._np.abs(target - start)))
        adaptive_samples = (
            int(math.ceil(max_joint_delta / self.config.max_joint_sample_step_rad)) + 1
        )
        sample_count = max(self.config.path_samples, adaptive_samples)
        for fraction in self._np.linspace(0.0, 1.0, sample_count):
            joint = start + (target - start) * float(fraction)
            bodies = self.colliding_bodies(joint)
            if bodies:
                return TableCollision(
                    path_fraction=float(fraction),
                    body_names=bodies,
                    joint_position_rad=tuple(float(value) for value in joint),
                )
        return None
