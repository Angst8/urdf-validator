"""STRUCT-001 ~ STRUCT-006：结构性校验。"""
from __future__ import annotations

from typing import Dict, List, Optional

import networkx as nx

from ..engine import RuleSet, URDFModel
from ..report import Issue


def _e(rule_id, target, msg, fix, *, target_type="link", line=None, sev="error") -> Issue:
    cat = "structure"
    return Issue(
        id=rule_id, severity=sev, category=cat,
        target=target, target_type=target_type,
        message=msg, fix_suggestion=fix, line=line,
    )


class StructureRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        issues: List[Issue] = []
        # STRUCT-001 已在 engine.validate() 的 try/except 里处理

        issues += self._struct002(model)
        issues += self._struct003(model)
        issues += self._struct004(model)
        issues += self._struct005(model)
        issues += self._struct006(model)
        return issues

    # ── STRUCT-002：恰好一个 root link ──────────────────────────────────
    def _struct002(self, model: URDFModel) -> List[Issue]:
        child_links = {j.child for j in model.joints.values()}
        roots = [name for name in model.links if name not in child_links]

        if len(roots) == 0:
            return [_e(
                "STRUCT-002", "file",
                "未找到 root link：所有 link 都是某个 joint 的 child，说明存在环。",
                "检查 joint 的 parent/child 关系，确保运动学树有唯一根。",
                target_type="file",
            )]
        if len(roots) > 1:
            return [_e(
                "STRUCT-002", "file",
                f"发现 {len(roots)} 个 root link：{roots}。URDF 必须是单棵树。",
                "用 fixed joint 将多余的 root link 连接到主树，或删除孤立 link。",
                target_type="file",
            )]
        return []

    # ── STRUCT-003：joint 引用的 link 必须存在 ──────────────────────────
    def _struct003(self, model: URDFModel) -> List[Issue]:
        issues = []
        for jname, j in model.joints.items():
            for role, link_name in (("parent", j.parent), ("child", j.child)):
                if link_name not in model.links:
                    issues.append(_e(
                        "STRUCT-003", jname,
                        f"Joint '{jname}' 的 {role} link '{link_name}' 不存在。",
                        f"在 <link name=\"{link_name}\"> 补全 link 定义，或修正 joint 的引用。",
                        target_type="joint",
                    ))
        return issues

    # ── STRUCT-004：运动学树无环 ─────────────────────────────────────────
    def _struct004(self, model: URDFModel) -> List[Issue]:
        G = nx.DiGraph()
        for j in model.joints.values():
            G.add_edge(j.parent, j.child)

        try:
            cycles = list(nx.simple_cycles(G))
        except Exception:
            cycles = []

        if cycles:
            cycle_str = " → ".join(cycles[0]) + " → ..."
            return [_e(
                "STRUCT-004", "file",
                f"运动学树存在环：{cycle_str}。URDF 必须是有向无环图（DAG）。",
                "检查 joint 的 parent/child 是否形成闭环，断开其中一条连接。",
                target_type="file",
            )]
        return []

    # ── STRUCT-005：name 唯一性 ─────────────────────────────────────────
    def _struct005(self, model: URDFModel) -> List[Issue]:
        issues = []
        # link 名字重复（字典 key 已去重，检测原始 XML 里的重复需要额外扫描）
        # engine.parse() 用 dict 会静默覆盖，这里检测 joint 引用出现重名即可
        # 对于真正完善的检测，需要在原始 XML 中扫描
        seen_links: Dict[str, int] = {}
        seen_joints: Dict[str, int] = {}

        import xml.etree.ElementTree as ET
        try:
            root = ET.fromstring(model.raw_xml)
        except ET.ParseError:
            return []

        for el in root.findall("link"):
            name = el.get("name", "")
            seen_links[name] = seen_links.get(name, 0) + 1
        for el in root.findall("joint"):
            name = el.get("name", "")
            seen_joints[name] = seen_joints.get(name, 0) + 1

        for name, cnt in seen_links.items():
            if cnt > 1:
                issues.append(_e(
                    "STRUCT-005", name,
                    f"Link 名字 '{name}' 重复出现 {cnt} 次，URDF 要求名字全局唯一。",
                    f"将重复的 link 重命名。",
                ))
        for name, cnt in seen_joints.items():
            if cnt > 1:
                issues.append(_e(
                    "STRUCT-005", name,
                    f"Joint 名字 '{name}' 重复出现 {cnt} 次，URDF 要求名字全局唯一。",
                    f"将重复的 joint 重命名。",
                    target_type="joint",
                ))
        return issues

    # ── STRUCT-006：孤立 link（warning）───────────────────────────────
    def _struct006(self, model: URDFModel) -> List[Issue]:
        if not model.joints:
            return []  # 单 link 无关节的机器人不报错

        # referenced = 所有出现在任意 joint 的 parent 或 child 中的 link
        referenced: set = set()
        for j in model.joints.values():
            referenced.add(j.parent)
            referenced.add(j.child)

        issues = []
        for name in model.links:
            if name not in referenced:
                issues.append(_e(
                    "STRUCT-006", name,
                    f"Link '{name}' 未被任何 joint 引用（既不是 parent 也不是 child），是孤立节点。",
                    "删除该 link，或用 fixed joint 将其连接到主树。",
                    sev="warning",
                ))
        return issues
