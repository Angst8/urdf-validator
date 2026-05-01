"""MESH-001 ~ MESH-006：网格文件校验（纯 numpy/struct，无需 trimesh）。"""
from __future__ import annotations

import re
import struct
from typing import Dict, List, Optional

import numpy as np

from ..engine import RuleSet, URDFModel
from ..report import Issue


def _e(rule_id, target, msg, fix, *, sev="error", detail=None) -> Issue:
    return Issue(
        id=rule_id, severity=sev, category="mesh",
        target=target, target_type="link",
        message=msg, fix_suggestion=fix, detail=detail,
    )


def _parse_scale(scale_str: Optional[str]):
    if scale_str is None:
        return None
    try:
        return [float(v) for v in scale_str.split()]
    except ValueError:
        return None


def _resolve_mesh_key(filename: str, meshes: Dict[str, bytes]) -> Optional[str]:
    """Return the key in meshes that matches the URDF mesh filename."""
    m = re.match(r'package://[^/]+/(.*)', filename)
    rel = m.group(1) if m else (
        filename[len('package://'):] if filename.startswith('package://') else filename
    )
    if rel in meshes:
        return rel
    for key in meshes:
        if key.endswith(rel) or key.endswith(rel.replace('/', '\\')):
            return key
    return None


def parse_binary_stl(data: bytes) -> Optional[np.ndarray]:
    """
    Parse binary STL → (N, 3, 3) float32 array (N triangles, 3 verts, xyz).
    Returns None if data is malformed.
    """
    if len(data) < 84:
        return None
    num_tri = struct.unpack_from('<I', data, 80)[0]
    if num_tri == 0 or len(data) < 84 + num_tri * 50:
        return None
    dtype = np.dtype([
        ('normal', '<f4', (3,)),
        ('v0', '<f4', (3,)),
        ('v1', '<f4', (3,)),
        ('v2', '<f4', (3,)),
        ('attr', '<u2'),
    ])
    try:
        tris = np.frombuffer(data, dtype=dtype, count=num_tri, offset=84)
    except (ValueError, OverflowError):
        return None
    return np.stack([tris['v0'], tris['v1'], tris['v2']], axis=1)


def _is_convex_stl(tri_verts: np.ndarray) -> bool:
    """
    Convexity check: for each sampled face, all mesh vertices must lie on
    the non-positive side of the face's outward-facing half-space.
    Normal direction is resolved using the mesh centroid so winding order
    does not matter.
    tri_verts: (N, 3, 3)
    """
    N = len(tri_verts)
    if N < 4:
        return True

    all_verts = tri_verts.reshape(-1, 3)          # (3N, 3)
    centroid = all_verts.mean(axis=0)

    sample = min(N, 200)
    rng = np.random.default_rng(42)
    idx = rng.choice(N, size=sample, replace=False)

    for i in idx:
        v0, v1, v2 = tri_verts[i]
        normal = np.cross(v1 - v0, v2 - v0)
        nlen = np.linalg.norm(normal)
        if nlen < 1e-12:
            continue
        normal /= nlen
        # Orient normal to point away from centroid (outward)
        face_center = (v0 + v1 + v2) / 3.0
        if np.dot(normal, face_center - centroid) < 0:
            normal = -normal
        # Any vertex strictly outside this half-space → not convex
        if np.any((all_verts - v0) @ normal > 1e-4):
            return False
    return True


class MeshRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        import xml.etree.ElementTree as ET
        try:
            root = ET.fromstring(model.raw_xml)
        except ET.ParseError:
            return []

        issues: List[Issue] = []
        for link_el in root.findall('link'):
            link_name = link_el.get('name', '')
            for role in ('visual', 'collision'):
                for elem in link_el.findall(role):
                    geo = elem.find('geometry')
                    if geo is None:
                        continue
                    mesh_el = geo.find('mesh')
                    if mesh_el is None:
                        continue

                    filename = mesh_el.get('filename', '')
                    scale_str = mesh_el.get('scale')

                    # MESH-006：scale 含负数或零
                    scale = _parse_scale(scale_str)
                    if scale is not None:
                        bad = [v for v in scale if v <= 0]
                        if bad:
                            issues.append(_e(
                                'MESH-006', link_name,
                                f"Link '{link_name}' {role} mesh scale={scale} "
                                f"含零或负值 {bad}。负值会翻转法线，零值使几何体消失。",
                                "将 scale 的每个分量设为正数（通常用 '1 1 1'）。",
                                sev='warning', detail={'scale': scale},
                            ))

                    if not filename:
                        continue

                    if filename.startswith('package://'):
                        if meshes is None:
                            # MESH-002：单文件模式，无法验证
                            issues.append(_e(
                                'MESH-002', link_name,
                                f"Link '{link_name}' {role} 引用 '{filename}'，"
                                f"单文件模式下无法验证 mesh 文件是否存在。",
                                "上传包含 mesh 的 ZIP 包以启用完整 mesh 检查。",
                                sev='info',
                            ))
                        else:
                            key = _resolve_mesh_key(filename, meshes)
                            if key is None:
                                # MESH-002：ZIP 中找不到
                                issues.append(_e(
                                    'MESH-002', link_name,
                                    f"Link '{link_name}' {role} 引用 '{filename}'，"
                                    f"在 ZIP 包中未找到该文件。",
                                    "检查路径拼写，或确保 ZIP 包含 package:// 路径对应的目录结构。",
                                    sev='warning',
                                ))
                            else:
                                ext = filename.rsplit('.', 1)[-1].lower()
                                if ext == 'stl':
                                    issues += self._check_stl(
                                        link_name, role, filename, meshes[key],
                                    )
                                # DAE/OBJ：不做深度检查（无纯 Python 解析器）

        # MESH-005：visual 和 collision 使用相同高精度 mesh
        issues += self._check_same_mesh(root)
        return issues

    def _check_stl(
        self, link_name: str, role: str, filename: str, data: bytes,
    ) -> List[Issue]:
        """MESH-001 / MESH-003 / MESH-004 —— 纯 numpy binary STL 检查。"""
        issues = []

        # MESH-001：文件可被解析
        tri_verts = parse_binary_stl(data)
        if tri_verts is None:
            issues.append(_e(
                'MESH-001', link_name,
                f"Link '{link_name}' {role} STL '{filename}' 无法解析（数据损坏或非 binary STL）。",
                "用 MeshLab 或 Blender 将 ASCII STL 转换为 binary STL 后重新导出。",
            ))
            return issues

        n_faces = len(tri_verts)

        if role == 'collision':
            # MESH-003：collision mesh 面数过多
            if n_faces > 1000:
                issues.append(_e(
                    'MESH-003', link_name,
                    f"Link '{link_name}' collision STL '{filename}' 有 {n_faces} 个面（> 1000）。"
                    f" 高面数 collision mesh 会严重拖慢 PhysX 仿真。",
                    "将 collision mesh 简化至 < 100 个面，或改用 box/cylinder/sphere primitive。",
                    sev='warning', detail={'face_count': n_faces},
                ))

            # MESH-004：非凸
            if n_faces >= 4 and not _is_convex_stl(tri_verts):
                issues.append(_e(
                    'MESH-004', link_name,
                    f"Link '{link_name}' collision STL '{filename}' 非凸。"
                    f" Isaac Sim PhysX 要求 collision mesh 为凸包。",
                    "将 collision mesh 替换为其凸包，或改用 box/cylinder/sphere。",
                    sev='warning', detail={'face_count': n_faces},
                ))

        return issues

    def _check_same_mesh(self, root) -> List[Issue]:
        """MESH-005：visual 和 collision 使用同一高精度 mesh。"""
        issues = []
        for link_el in root.findall('link'):
            name = link_el.get('name', '')
            v_paths = [
                v.find('geometry/mesh').get('filename', '')
                for v in link_el.findall('visual')
                if v.find('geometry/mesh') is not None
            ]
            c_paths = [
                c.find('geometry/mesh').get('filename', '')
                for c in link_el.findall('collision')
                if c.find('geometry/mesh') is not None
            ]
            for path in set(v_paths) & set(c_paths):
                if path:
                    issues.append(_e(
                        'MESH-005', name,
                        f"Link '{name}' visual 和 collision 使用同一 mesh '{path}'。"
                        f" 高精度 visual mesh 作碰撞体会严重影响仿真性能。",
                        "为 collision 创建低面数凸包，或改用 box/cylinder。",
                        sev='info',
                    ))
        return issues
