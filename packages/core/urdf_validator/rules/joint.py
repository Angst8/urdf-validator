"""JOINT-001 ~ JOINT-009：关节属性校验。"""
from __future__ import annotations

import math
from typing import List

from ..engine import Joint, RuleSet, URDFModel
from ..report import Issue

_NEEDS_LIMIT = {"revolute", "prismatic"}
_TWO_PI = 2 * math.pi


def _e(rule_id, target, msg, fix, *, sev="error", detail=None) -> Issue:
    return Issue(
        id=rule_id, severity=sev, category="joint",
        target=target, target_type="joint",
        message=msg, fix_suggestion=fix, detail=detail,
    )


class JointRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        issues: List[Issue] = []
        for name, joint in model.joints.items():
            issues += self._check_joint(name, joint, model)
        return issues

    def _check_joint(self, name: str, j: Joint, model: URDFModel) -> List[Issue]:
        issues: List[Issue] = []

        # ── JOINT-001：revolute/prismatic 必须有 limit ───────────────
        if j.type in _NEEDS_LIMIT and j.limit is None:
            issues.append(_e(
                "JOINT-001", name,
                f"Joint '{name}'（type={j.type}）没有 <limit> 标签。"
                f" Isaac Sim RL 需要 effort 和 velocity 限制。",
                "添加 <limit lower=\"...\" upper=\"...\" effort=\"...\" velocity=\"...\"/>。",
            ))
            return issues  # 后续 limit 检查无意义

        if j.limit is not None:
            lim = j.limit

            # ── JOINT-002：lower < upper ──────────────────────────────
            if j.type in _NEEDS_LIMIT and lim.lower >= lim.upper:
                issues.append(_e(
                    "JOINT-002", name,
                    f"Joint '{name}' limit.lower={lim.lower:.4g} >= upper={lim.upper:.4g}，"
                    f"无效的关节范围（关节无法运动）。",
                    "确保 lower < upper，例如 lower=\"-1.57\" upper=\"1.57\"。",
                    detail={"lower": lim.lower, "upper": lim.upper},
                ))

            # ── JOINT-003：velocity > 0, effort > 0 ──────────────────
            if j.type in _NEEDS_LIMIT:
                if lim.effort <= 0:
                    issues.append(_e(
                        "JOINT-003", name,
                        f"Joint '{name}' limit.effort={lim.effort}，必须 > 0。"
                        f" Isaac Sim RL 用此值限制施加的力矩/力。",
                        "设置 effort 为正数，如 effort=\"100\"（N·m 或 N）。",
                        detail={"effort": lim.effort},
                    ))
                if lim.velocity <= 0:
                    issues.append(_e(
                        "JOINT-003", name,
                        f"Joint '{name}' limit.velocity={lim.velocity}，必须 > 0。",
                        "设置 velocity 为正数，如 velocity=\"1.0\"（rad/s 或 m/s）。",
                        detail={"velocity": lim.velocity},
                    ))

            # ── JOINT-004：continuous joint 不应有 limit ─────────────
            if j.type == "continuous":
                issues.append(_e(
                    "JOINT-004", name,
                    f"Joint '{name}'（type=continuous）有 <limit> 标签，"
                    f"continuous joint 是无限旋转的，limit 通常是错误配置。",
                    "若关节有角度范围限制，改为 type=\"revolute\"。",
                    sev="warning",
                ))

        # ── JOINT-005 / 006：axis 校验 ────────────────────────────────
        ax = j.axis
        norm = math.sqrt(sum(a**2 for a in ax))

        if norm < 1e-9:
            issues.append(_e(
                "JOINT-006", name,
                f"Joint '{name}' axis 是零向量 {ax}，关节旋转轴未定义。",
                "设置合法的单位向量，如 <axis xyz=\"0 0 1\"/>。",
            ))
        elif abs(norm - 1.0) > 1e-3:
            issues.append(_e(
                "JOINT-005", name,
                f"Joint '{name}' axis={ax} 不是单位向量（norm={norm:.6f}）。"
                f" URDF 规范要求 axis 是归一化向量。",
                f"将 axis 归一化，应为 ({ax[0]/norm:.4f}, {ax[1]/norm:.4f}, {ax[2]/norm:.4f})。",
                detail={"axis": list(ax), "norm": norm},
            ))

        # ── JOINT-007：mimic 引用的 joint 必须存在 ───────────────────
        if j.mimic is not None:
            if j.mimic.joint not in model.joints:
                issues.append(_e(
                    "JOINT-007", name,
                    f"Joint '{name}' mimic 引用的 joint '{j.mimic.joint}' 不存在。",
                    f"将 <mimic joint=\"...\"/> 中的名字改为已定义的 joint 名。",
                ))

        # ── JOINT-008：rpy 绝对值 > 2π（可能用了角度而非弧度）──────
        rpy = j.origin.rpy
        for axis_name, val in zip(("roll", "pitch", "yaw"), rpy):
            if abs(val) > _TWO_PI:
                issues.append(_e(
                    "JOINT-008", name,
                    f"Joint '{name}' origin {axis_name}={val:.4g} rad，"
                    f"绝对值 > 2π，疑似把角度（度）当弧度写了。",
                    f"URDF 的 rpy 单位是弧度。若原值是 {math.degrees(val):.1f}°，"
                    f"请保持，若是 {val:.1f}°，需转换为 {math.radians(val):.4f} rad。",
                    sev="warning",
                    detail={"axis": axis_name, "value_rad": val},
                ))

        # ── JOINT-009：revolute/prismatic 缺 dynamics（info）───────
        if j.type in _NEEDS_LIMIT and j.dynamics is None:
            issues.append(_e(
                "JOINT-009", name,
                f"Joint '{name}' 没有 <dynamics> 标签（无 damping/friction 定义）。"
                f" RL 训练时摩擦和阻尼会显著影响策略效果。",
                "添加 <dynamics damping=\"0.1\" friction=\"0.0\"/>（值依实际硬件调整）。",
                sev="info",
            ))

        return issues
