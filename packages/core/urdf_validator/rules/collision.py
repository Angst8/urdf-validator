"""COLLISION-001：零姿态下非相邻 link 的 AABB 相交检测。"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Set, Tuple

import numpy as np

from ..engine import Joint, RuleSet, URDFModel
from ..report import Issue


def _rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    """URDF 的 rpy → 3×3 旋转矩阵（intrinsic XYZ = extrinsic ZYX）。"""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp,  cy * sp * sr - sy * cr,  cy * sp * cr + sy * sr],
        [sy * cp,  sy * sp * sr + cy * cr,  sy * sp * cr - cy * sr],
        [-sp,      cp * sr,                 cp * cr               ],
    ])


def _make_transform(xyz: Tuple, rpy: Tuple) -> np.ndarray:
    """返回 4×4 齐次变换矩阵。"""
    T = np.eye(4)
    T[:3, :3] = _rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def _compute_fk(model: URDFModel) -> Dict[str, np.ndarray]:
    """
    零姿态下的正向运动学。
    返回 {link_name: 4×4 world transform}
    """
    child_set = {j.child for j in model.joints.values()}
    root_names = [n for n in model.links if n not in child_set]
    if not root_names:
        return {}

    transforms: Dict[str, np.ndarray] = {}
    transforms[root_names[0]] = np.eye(4)

    # BFS
    queue = [root_names[0]]
    visited: Set[str] = {root_names[0]}
    while queue:
        parent_name = queue.pop(0)
        T_parent = transforms[parent_name]
        for j in model.joints.values():
            if j.parent != parent_name or j.child in visited:
                continue
            T_joint = _make_transform(j.origin.xyz, j.origin.rpy)
            transforms[j.child] = T_parent @ T_joint
            visited.add(j.child)
            queue.append(j.child)

    return transforms


def _link_aabb(link_name: str, T_world: np.ndarray, model: URDFModel, raw_xml: str) -> Optional[Tuple]:
    """
    从 URDF collision geometry 里推断 link 的世界坐标 AABB。
    只处理 box/cylinder/sphere primitive；mesh 因无文件跳过。
    返回 (min_xyz, max_xyz) 或 None。
    """
    import xml.etree.ElementTree as ET
    try:
        root = ET.fromstring(raw_xml)
    except ET.ParseError:
        return None

    for link_el in root.findall('link'):
        if link_el.get('name') != link_name:
            continue
        for col_el in link_el.findall('collision'):
            origin_el = col_el.find('origin')
            xyz = tuple(float(v) for v in (origin_el.get('xyz', '0 0 0') if origin_el is not None else '0 0 0').split())
            rpy = tuple(float(v) for v in (origin_el.get('rpy', '0 0 0') if origin_el is not None else '0 0 0').split())
            T_col = _make_transform(xyz, rpy)
            T = T_world @ T_col

            geo = col_el.find('geometry')
            if geo is None:
                continue

            half = None
            box = geo.find('box')
            if box is not None:
                sz = [float(v) / 2 for v in box.get('size', '0.1 0.1 0.1').split()]
                half = sz

            cyl = geo.find('cylinder')
            if cyl is not None:
                r = float(cyl.get('radius', 0.05))
                l = float(cyl.get('length', 0.1)) / 2
                half = [r, r, l]

            sph = geo.find('sphere')
            if sph is not None:
                r = float(sph.get('radius', 0.05))
                half = [r, r, r]

            if half is None:
                continue

            # 8 corners of the local bounding box → world space
            corners = np.array([
                [sx * h for sx, h in zip(s, half)]
                for s in [
                    (1, 1, 1), (1, 1, -1), (1, -1, 1), (1, -1, -1),
                    (-1, 1, 1), (-1, 1, -1), (-1, -1, 1), (-1, -1, -1),
                ]
            ])
            # Apply transform
            ones = np.ones((8, 1))
            world = (T @ np.hstack([corners, ones]).T).T[:, :3]
            return (world.min(axis=0), world.max(axis=0))

    return None


def _aabbs_overlap(a: Tuple, b: Tuple) -> bool:
    a_min, a_max = a
    b_min, b_max = b
    return all(a_min[i] <= b_max[i] and b_min[i] <= a_max[i] for i in range(3))


def _adjacent_pairs(model: URDFModel) -> Set[frozenset]:
    """返回所有通过 joint 直接相连的 link 对（不检查相邻 link 之间的碰撞）。"""
    pairs: Set[frozenset] = set()
    for j in model.joints.values():
        pairs.add(frozenset([j.parent, j.child]))
    return pairs


class CollisionRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        issues: List[Issue] = []

        transforms = _compute_fk(model)
        if not transforms:
            return []

        adjacent = _adjacent_pairs(model)
        link_names = list(model.links.keys())

        # 收集有 AABB 的 link
        aabbs: Dict[str, Tuple] = {}
        for name in link_names:
            if name not in transforms:
                continue
            aabb = _link_aabb(name, transforms[name], model, model.raw_xml)
            if aabb is not None:
                aabbs[name] = aabb

        # 检查非相邻 link 对
        names_with_aabb = list(aabbs.keys())
        reported: Set[frozenset] = set()
        for i in range(len(names_with_aabb)):
            for j in range(i + 1, len(names_with_aabb)):
                a, b = names_with_aabb[i], names_with_aabb[j]
                pair = frozenset([a, b])
                if pair in adjacent or pair in reported:
                    continue
                if _aabbs_overlap(aabbs[a], aabbs[b]):
                    reported.add(pair)
                    issues.append(Issue(
                        id='COLLISION-001',
                        severity='warning',
                        category='collision',
                        target=f'{a} ↔ {b}',
                        target_type='link',
                        message=(
                            f"零姿态下非相邻 link '{a}' 与 '{b}' 的碰撞包围盒（AABB）相交。"
                            f" 可能导致仿真启动时产生爆炸力。"
                        ),
                        fix_suggestion=(
                            "调整 link 的 collision geometry 位置或尺寸，"
                            "或检查 joint origin 是否正确设置了间隙。"
                        ),
                        detail={'link_a': a, 'link_b': b},
                    ))

        return issues
