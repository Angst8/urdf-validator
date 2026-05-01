"""INERTIA-001 ~ INERTIA-008：惯量物理性校验。"""
from __future__ import annotations

import math
from typing import List, Optional, Set, Tuple

import numpy as np

from ..engine import Inertial, RuleSet, URDFModel
from ..report import Issue


def _e(rule_id, target, msg, fix, *, sev="error", detail=None) -> Issue:
    return Issue(
        id=rule_id, severity=sev, category="inertia",
        target=target, target_type="link",
        message=msg, fix_suggestion=fix, detail=detail,
    )


def _moving_links(model: URDFModel) -> Set[str]:
    """所有非 fixed joint 的 child link。"""
    return {j.child for j in model.joints.values() if j.type != "fixed"}


def _inertia_matrix(I: Inertial) -> np.ndarray:
    return np.array([
        [I.ixx, I.ixy, I.ixz],
        [I.ixy, I.iyy, I.iyz],
        [I.ixz, I.iyz, I.izz],
    ], dtype=float)


class InertiaRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        moving = _moving_links(model)
        issues: List[Issue] = []

        for name, link in model.links.items():
            is_moving = name in moving
            issues += self._check_link(name, link, is_moving, meshes, model.raw_xml)

        return issues

    def _check_link(self, name: str, link, is_moving: bool, meshes=None, raw_xml: str = '') -> List[Issue]:
        issues: List[Issue] = []

        # ── INERTIA-001：非 fixed link 必须有 inertial ───────────────
        if link.inertial is None:
            if is_moving:
                issues.append(_e(
                    "INERTIA-001", name,
                    f"Link '{name}' 被非 fixed joint 驱动，但没有 <inertial> 标签。"
                    f" Isaac Sim 会崩溃或产生错误动力学。",
                    "添加 <inertial><mass value=\"...\"/><inertia .../></inertial>。",
                ))
            return issues  # 后续规则依赖 inertial，提前返回

        I = link.inertial

        # ── INERTIA-002：mass > 0 ─────────────────────────────────────
        if I.mass <= 0:
            sev = "error" if is_moving else "warning"
            issues.append(_e(
                "INERTIA-002", name,
                f"Link '{name}' mass={I.mass} kg。"
                + ("非 fixed link 的质量必须 > 0，否则加速度无穷大。" if is_moving
                   else "质量 <= 0 虽是 fixed link，仍属物理上不合理。"),
                "将 <mass value=\"...\"/> 设为正数（单位 kg）。",
                sev=sev,
                detail={"mass": I.mass},
            ))

        # ── INERTIA-003：对角线 > 0 ───────────────────────────────────
        bad_diag = [(k, v) for k, v in
                    [("Ixx", I.ixx), ("Iyy", I.iyy), ("Izz", I.izz)] if v <= 0]
        if bad_diag:
            issues.append(_e(
                "INERTIA-003", name,
                f"Link '{name}' 惯量对角分量 {bad_diag} <= 0，物理上不可能。",
                "Ixx/Iyy/Izz 必须为正数（对应绕各轴的转动惯量）。",
                detail={k: v for k, v in bad_diag},
            ))

        # ── INERTIA-004：正定性 ───────────────────────────────────────
        mat = _inertia_matrix(I)
        try:
            eigenvalues, _ = np.linalg.eigh(mat)
        except np.linalg.LinAlgError:
            eigenvalues = np.zeros(3)

        is_pd = bool(np.all(eigenvalues > 1e-10))
        if not is_pd:
            ev_str = [f"{e:.4e}" for e in eigenvalues]
            issues.append(_e(
                "INERTIA-004", name,
                f"Link '{name}' 惯量矩阵不正定，特征值 = {ev_str}。"
                f" 任何真实刚体的惯量矩阵都必须正定，这通常是 CAD 导出时的舍入误差或符号错误。",
                "检查 ixy/ixz/iyz 的符号；或用质量和几何形状重新计算惯量。",
                detail={"eigenvalues": list(eigenvalues)},
            ))

        # ── INERTIA-005：三角不等式（对 principal moments）──────────
        # 对特征值排序后：λ₁ ≤ λ₂ ≤ λ₃，要求 λ₁+λ₂ ≥ λ₃
        sorted_ev = np.sort(eigenvalues)
        if not (sorted_ev[0] + sorted_ev[1] >= sorted_ev[2] - 1e-10):
            issues.append(_e(
                "INERTIA-005", name,
                f"Link '{name}' 主惯量矩 {[f'{e:.4e}' for e in sorted_ev]} "
                f"违反三角不等式（λ₁+λ₂ ≥ λ₃）。没有任何刚体可以有这样的惯量值。",
                "重新计算惯量，最大主惯量不能超过另外两个之和。",
                detail={"principal_moments": list(sorted_ev)},
            ))

        # ── INERTIA-006：数量级合理性（单位错误检测）──────────────
        if I.mass > 0:
            issues += self._check_magnitude(name, I, eigenvalues, is_moving)

        # ── INERTIA-007：质心应在 visual mesh AABB 内（有 STL 时），否则做距离检查
        issues += self._check_com(name, link, meshes, raw_xml)

        # ── INERTIA-008：mass 数量级提示（info）─────────────────────
        if 0 < I.mass < 0.001:
            issues.append(_e(
                "INERTIA-008", name,
                f"Link '{name}' mass={I.mass} kg（< 1g），请确认单位正确（URDF 用 kg）。",
                "若数据来自 CAD 软件 g 单位，需除以 1000。",
                sev="info",
                detail={"mass": I.mass},
            ))
        elif I.mass > 10000:
            issues.append(_e(
                "INERTIA-008", name,
                f"Link '{name}' mass={I.mass} kg（> 10 t），请确认单位正确。",
                "若数据来自 CAD 软件 g 单位，需除以 1000。",
                sev="info",
                detail={"mass": I.mass},
            ))

        return issues

    def _check_magnitude(
        self, name: str, I: Inertial,
        eigenvalues: np.ndarray, is_moving: bool,
    ) -> List[Issue]:
        """
        INERTIA-006：用质量估算参考惯量，与实际对角线最大值对比。
        参考模型：均匀球体，r = (3M/4πρ)^(1/3)，ρ = 1000 kg/m³（水密度，合理中间值）
          I_sphere = 2/5 * M * r²
        """
        rho = 1000.0  # kg/m³
        r = (3 * I.mass / (4 * math.pi * rho)) ** (1 / 3)
        i_ref = 0.4 * I.mass * r ** 2   # 球体惯量

        i_actual = max(abs(I.ixx), abs(I.iyy), abs(I.izz))
        if i_ref <= 0 or i_actual <= 0:
            return []

        ratio = i_actual / i_ref

        if ratio > 1e4:
            # 实际值远大于参考 → 可能 g·mm² 未转换（差 1e6 倍）
            return [_e(
                "INERTIA-006", name,
                f"Link '{name}' 惯量值（最大对角线 {i_actual:.3e} kg·m²）"
                f"比同质量球体参考值（{i_ref:.3e} kg·m²）大 {ratio:.0f} 倍。"
                f" 常见原因：CAD 导出时单位为 g·mm²，需乘以 1e-6 转换为 kg·m²。",
                "将 ixx/iyy/izz/ixy/ixz/iyz 全部乘以 1e-6（若 CAD 单位是 g·mm²）。",
                sev="warning",
                detail={"actual": i_actual, "reference": i_ref, "ratio": ratio},
            )]
        elif ratio < 1e-4:
            return [_e(
                "INERTIA-006", name,
                f"Link '{name}' 惯量值（最大对角线 {i_actual:.3e} kg·m²）"
                f"比同质量球体参考值（{i_ref:.3e} kg·m²）小 {1/ratio:.0f} 倍。"
                f" 惯量过小会导致仿真数值不稳定。",
                "重新计算或测量该 link 的转动惯量。",
                sev="warning",
                detail={"actual": i_actual, "reference": i_ref, "ratio": ratio},
            )]
        return []

    def _check_com(self, name: str, link, meshes, raw_xml: str) -> List[Issue]:
        """
        INERTIA-007：
        - 有 STL mesh 时，检查质心是否在 mesh 顶点 AABB 内（20% 扩展容差）。
        - 否则退化为：质心距原点 > 10 m 报警（单位错误检测）。
        """
        if link.inertial is None:
            return []

        com = np.array(link.inertial.origin.xyz, dtype=float)
        com_dist = float(np.linalg.norm(com))

        # 尝试从 raw XML 找该 link 的 visual STL
        if meshes:
            import xml.etree.ElementTree as ET
            from .mesh import parse_binary_stl, _resolve_mesh_key
            try:
                root_el = ET.fromstring(raw_xml)
                link_el = next(
                    (l for l in root_el.findall('link') if l.get('name') == name), None
                )
                if link_el is not None:
                    for visual in link_el.findall('visual'):
                        mesh_el = visual.find('geometry/mesh')
                        if mesh_el is None:
                            continue
                        filename = mesh_el.get('filename', '')
                        if not filename.lower().endswith('.stl'):
                            continue
                        key = _resolve_mesh_key(filename, meshes)
                        if key is None:
                            continue
                        tri_verts = parse_binary_stl(meshes[key])
                        if tri_verts is None:
                            continue
                        all_v = tri_verts.reshape(-1, 3)
                        aabb_min = all_v.min(axis=0)
                        aabb_max = all_v.max(axis=0)
                        extents = aabb_max - aabb_min
                        margin = extents * 0.20 + 0.005  # 20% + 5 mm
                        if np.any(com < aabb_min - margin) or np.any(com > aabb_max + margin):
                            return [_e(
                                "INERTIA-007", name,
                                f"Link '{name}' 质心 {list(np.round(com, 4))} m 位于"
                                f" visual mesh 包围盒之外"
                                f"（min={list(np.round(aabb_min, 3))},"
                                f" max={list(np.round(aabb_max, 3))}）。"
                                f" 质心严重偏离几何体通常意味着坐标系或单位错误。",
                                "检查 <inertial><origin xyz=\"...\"/>，确保与 visual"
                                " origin 在同一坐标系且单位为 m。",
                                sev="warning",
                                detail={
                                    "com_xyz": list(np.round(com, 4)),
                                    "aabb_min": list(np.round(aabb_min, 4)),
                                    "aabb_max": list(np.round(aabb_max, 4)),
                                },
                            )]
                        return []  # 质心在 AABB 内，通过
            except Exception:
                pass  # 解析失败时退化到距离检查

        # 退化检查：质心距原点 > 10 m
        if com_dist > 10.0:
            return [_e(
                "INERTIA-007", name,
                f"Link '{name}' 质心距原点 {com_dist:.2f} m，超过 10 m，"
                f"可能是坐标单位错误（mm 写成 m）。",
                "检查 <origin xyz=\"...\"/> 的单位，URDF 要求米制（m）。",
                sev="warning",
                detail={"com_xyz": list(com), "distance_m": com_dist},
            )]
        return []
