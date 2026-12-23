from __future__ import annotations

import pybullet

from core.config import get_arm_spec, resource_path


# 相邻或结构上允许接触的连杆对，关闭它们的自碰撞检测
_IGNORED_COLLISION_PAIRS: tuple[tuple[int, int], ...] = (
    (2, 4),
    (1, 2),
    (2, 3),
    (3, 4),
    (4, 5),
    (3, 6),
    (4, 6),
    (3, 5),
    (7, 8),
)

_LINK_MAPS: dict[str, dict[int, str]] = {
    "dm": {
        -1: "base_link",
        0: "link1",
        1: "link2",
        2: "link3",
        3: "link4",
        4: "link5",
        5: "link6",
        6: "end_link",
        7: "finger_left_link",
        8: "finger_right_link",
    },
    "rs": {
        -1: "base_link",
        0: "link1",
        1: "link2",
        2: "link3",
        3: "link4",
        4: "link5",
        5: "link6",
        6: "gripper_end",
        7: "gripper_left",
        8: "gripper_right",
    },
}


class PyBulletCollisionDetector:
    """基于 PyBullet 无头模式（DIRECT）的机械臂自碰撞检测器，不依赖 Qt。"""

    def __init__(self, arm_type: str = "dm") -> None:
        self._client_id: int = pybullet.connect(pybullet.DIRECT)
        self._robot_id: int | None = None
        self._link_map: dict[int, str] = {}
        self.load_arm(arm_type)

    def load_arm(self, arm_type: str) -> None:
        """加载指定型号（dm / rs）的碰撞检测 URDF 并配置忽略碰撞对。"""
        spec = get_arm_spec(arm_type)
        pybullet.resetSimulation(physicsClientId=self._client_id)
        plane_shape = pybullet.createCollisionShape(
            pybullet.GEOM_PLANE, physicsClientId=self._client_id
        )
        pybullet.createMultiBody(0, plane_shape, physicsClientId=self._client_id)
        self._robot_id = pybullet.loadURDF(
            str(resource_path(spec.collision_urdf)),
            useFixedBase=True,
            flags=pybullet.URDF_USE_SELF_COLLISION,
            physicsClientId=self._client_id,
        )
        for link_a, link_b in _IGNORED_COLLISION_PAIRS:
            pybullet.setCollisionFilterPair(
                self._robot_id,
                self._robot_id,
                link_a,
                link_b,
                enableCollision=0,
                physicsClientId=self._client_id,
            )
        self._link_map = dict(_LINK_MAPS[spec.key])

    def all_link_names(self) -> tuple[str, ...]:
        return tuple(self._link_map.values())

    def check_collision(self, sim_positions: list[float]) -> set[str]:
        """根据当前仿真关节位置执行一次自碰撞检测，返回发生碰撞的连杆名称集合。

        sim_positions: [j1..j6 (rad), gripper_disp (m)]，与 GLURDFRenderer 输入一致。
        """
        if self._robot_id is None:
            return set()

        num_joints = pybullet.getNumJoints(self._robot_id, physicsClientId=self._client_id)
        for idx in range(min(6, len(sim_positions), num_joints)):
            pybullet.resetJointState(
                self._robot_id,
                idx,
                float(sim_positions[idx]),
                targetVelocity=0.0,
                physicsClientId=self._client_id,
            )

        if len(sim_positions) > 6:
            gripper_disp = float(sim_positions[6])
            for idx in (7, 8):
                if idx < num_joints:
                    pybullet.resetJointState(
                        self._robot_id,
                        idx,
                        gripper_disp,
                        targetVelocity=0.0,
                        physicsClientId=self._client_id,
                    )

        pybullet.performCollisionDetection(physicsClientId=self._client_id)
        contacts = pybullet.getContactPoints(
            bodyA=self._robot_id,
            bodyB=self._robot_id,
            physicsClientId=self._client_id,
        )

        colliding_links: set[str] = set()
        for c in contacts:
            for link_idx in (c[3], c[4]):
                name = self._link_map.get(link_idx)
                if name:
                    colliding_links.add(name)
        return colliding_links

    def close(self) -> None:
        if self._client_id >= 0:
            try:
                pybullet.disconnect(physicsClientId=self._client_id)
            except Exception:
                pass
            self._client_id = -1
            self._robot_id = None
