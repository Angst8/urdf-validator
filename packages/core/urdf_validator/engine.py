"""
校验引擎。解析 URDF XML，构建中间表示，依次运行所有规则模块。
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .report import Issue, Report

# ── 中间表示（规则只读这个，不自己解析 XML）─────────────────────────────


@dataclass
class Origin:
    xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class Inertial:
    mass: float
    origin: Origin
    ixx: float; ixy: float; ixz: float
    iyy: float; iyz: float; izz: float
    line: Optional[int] = None


@dataclass
class Link:
    name: str
    inertial: Optional[Inertial] = None
    has_visual: bool = False
    has_collision: bool = False
    visual_mesh_path: Optional[str] = None
    collision_mesh_path: Optional[str] = None
    line: Optional[int] = None


@dataclass
class Limit:
    lower: float; upper: float
    effort: float; velocity: float


@dataclass
class Dynamics:
    damping: float; friction: float


@dataclass
class Mimic:
    joint: str; multiplier: float; offset: float


@dataclass
class Joint:
    name: str
    type: str                                  # revolute/prismatic/fixed/…
    parent: str
    child: str
    origin: Origin = field(default_factory=Origin)
    axis: Tuple[float, float, float] = (0.0, 0.0, 1.0)
    limit: Optional[Limit] = None
    dynamics: Optional[Dynamics] = None
    mimic: Optional[Mimic] = None
    line: Optional[int] = None


@dataclass
class URDFModel:
    robot_name: str
    links: Dict[str, Link]
    joints: Dict[str, Joint]
    raw_xml: str                               # 原始字符串，供 line 定位


# ── 解析 ──────────────────────────────────────────────────────────────────

def _floats(s: str) -> List[float]:
    return [float(v) for v in s.split()]


def _origin(elem) -> Origin:
    if elem is None:
        return Origin()
    xyz = tuple(_floats(elem.get("xyz", "0 0 0")))
    rpy = tuple(_floats(elem.get("rpy", "0 0 0")))
    return Origin(xyz=xyz, rpy=rpy)   # type: ignore[arg-type]


def _mesh_path(geometry_elem) -> Optional[str]:
    if geometry_elem is None:
        return None
    mesh = geometry_elem.find("mesh")
    if mesh is not None:
        return mesh.get("filename")
    return None


def parse(urdf_content: str) -> URDFModel:
    """
    解析 URDF XML 字符串，返回 URDFModel。
    若 XML 格式非法抛 ET.ParseError（由 STRUCT-001 捕获）。
    """
    root = ET.fromstring(urdf_content)

    # ── links ──
    links: Dict[str, Link] = {}
    for el in root.findall("link"):
        name = el.get("name", "")
        inertial_el = el.find("inertial")
        inertial = None
        if inertial_el is not None:
            mass_el = inertial_el.find("mass")
            mass = float(mass_el.get("value", 0)) if mass_el is not None else 0.0
            origin = _origin(inertial_el.find("origin"))
            I_el = inertial_el.find("inertia")
            if I_el is not None:
                inertial = Inertial(
                    mass=mass, origin=origin,
                    ixx=float(I_el.get("ixx", 0)),
                    ixy=float(I_el.get("ixy", 0)),
                    ixz=float(I_el.get("ixz", 0)),
                    iyy=float(I_el.get("iyy", 0)),
                    iyz=float(I_el.get("iyz", 0)),
                    izz=float(I_el.get("izz", 0)),
                )
            else:
                inertial = Inertial(
                    mass=mass, origin=origin,
                    ixx=0, ixy=0, ixz=0,
                    iyy=0, iyz=0, izz=0,
                )

        visual_el = el.find("visual")
        collision_el = el.find("collision")
        links[name] = Link(
            name=name,
            inertial=inertial,
            has_visual=visual_el is not None,
            has_collision=collision_el is not None,
            visual_mesh_path=_mesh_path(
                visual_el.find("geometry") if visual_el is not None else None
            ),
            collision_mesh_path=_mesh_path(
                collision_el.find("geometry") if collision_el is not None else None
            ),
        )

    # ── joints ──
    joints: Dict[str, Joint] = {}
    for el in root.findall("joint"):
        name = el.get("name", "")
        jtype = el.get("type", "fixed")
        parent_el = el.find("parent")
        child_el = el.find("child")
        parent = parent_el.get("link", "") if parent_el is not None else ""
        child = child_el.get("link", "") if child_el is not None else ""

        axis_el = el.find("axis")
        if axis_el is not None:
            ax = tuple(_floats(axis_el.get("xyz", "0 0 1")))
        else:
            ax = (0.0, 0.0, 1.0)

        limit_el = el.find("limit")
        limit = None
        if limit_el is not None:
            limit = Limit(
                lower=float(limit_el.get("lower", 0)),
                upper=float(limit_el.get("upper", 0)),
                effort=float(limit_el.get("effort", 0)),
                velocity=float(limit_el.get("velocity", 0)),
            )

        dyn_el = el.find("dynamics")
        dynamics = None
        if dyn_el is not None:
            dynamics = Dynamics(
                damping=float(dyn_el.get("damping", 0)),
                friction=float(dyn_el.get("friction", 0)),
            )

        mimic_el = el.find("mimic")
        mimic = None
        if mimic_el is not None:
            mimic = Mimic(
                joint=mimic_el.get("joint", ""),
                multiplier=float(mimic_el.get("multiplier", 1)),
                offset=float(mimic_el.get("offset", 0)),
            )

        joints[name] = Joint(
            name=name, type=jtype,
            parent=parent, child=child,
            origin=_origin(el.find("origin")),
            axis=ax,     # type: ignore[arg-type]
            limit=limit, dynamics=dynamics, mimic=mimic,
        )

    return URDFModel(
        robot_name=root.get("name", ""),
        links=links,
        joints=joints,
        raw_xml=urdf_content,
    )


# ── 规则基类 ──────────────────────────────────────────────────────────────

class RuleSet:
    """每个规则模块继承此类，实现 check()。"""

    def check(
        self,
        model: URDFModel,
        meshes: Optional[Dict[str, bytes]] = None,
    ) -> List[Issue]:
        raise NotImplementedError


# ── 入口 ──────────────────────────────────────────────────────────────────

def validate(
    urdf_content: str,
    meshes: Optional[Dict[str, bytes]] = None,
    urdf_path: str = "",
) -> Report:
    """
    主入口。解析 URDF，运行所有规则，返回 Report。

    urdf_content : URDF XML 字符串
    meshes       : {相对路径: bytes}，ZIP 模式传入；None 表示跳过 mesh 检查
    urdf_path    : 仅用于报告显示
    """
    # STRUCT-001：XML 格式
    try:
        model = parse(urdf_content)
    except ET.ParseError as e:
        issue = Issue(
            id="STRUCT-001", severity="error",
            category="structure", target="file", target_type="file",
            message=f"XML 解析失败：{e}",
            fix_suggestion="检查 URDF 文件是否是合法 XML，注意特殊字符转义。",
        )
        return Report([issue], urdf_path)

    # 动态导入各规则模块（避免循环依赖）
    from .rules.structure import StructureRules
    from .rules.inertia import InertiaRules
    from .rules.joint import JointRules

    rule_sets: List[RuleSet] = [
        StructureRules(),
        InertiaRules(),
        JointRules(),
    ]

    # mesh 规则（始终加载；trimesh 依赖的子规则内部 try/except）
    from .rules.mesh import MeshRules
    rule_sets.append(MeshRules())

    # collision 规则
    from .rules.collision import CollisionRules
    rule_sets.append(CollisionRules())

    # material 规则
    from .rules.material import MaterialRules
    rule_sets.append(MaterialRules())

    issues: List[Issue] = []
    for rs in rule_sets:
        issues.extend(rs.check(model, meshes))

    _attach_line_numbers(issues, urdf_content)

    return Report(issues, urdf_path)


# ── 自动修复入口 ──────────────────────────────────────────────────────────

def fix(
    urdf_content: str,
    meshes: Optional[Dict[str, bytes]] = None,
    urdf_path: str = "",
) -> Tuple[str, "Report", List[Tuple[str, List[str]]]]:
    """
    跑全部 fixer，再验证一次返回 (修复后 xml, 新报告, fix log)。
    """
    from .fixer import fix_all
    fixed, log = fix_all(urdf_content)
    new_report = validate(fixed, meshes=meshes, urdf_path=urdf_path)
    return fixed, new_report, log


# ── 行号附加（后处理）────────────────────────────────────────────────────

def _attach_line_numbers(issues: List[Issue], xml: str) -> None:
    """在所有规则跑完后，按 target_type + name 查找 XML 行号并写回 issue.line。"""
    import re
    cache: Dict[Tuple[str, str], Optional[int]] = {}

    def find(tag: str, name: str) -> Optional[int]:
        key = (tag, name)
        if key in cache:
            return cache[key]
        pat = re.compile(rf'<{tag}[^>]*\bname="{re.escape(name)}"')
        for i, line in enumerate(xml.splitlines(), 1):
            if pat.search(line):
                cache[key] = i
                return i
        cache[key] = None
        return None

    for issue in issues:
        if issue.line is not None:
            continue
        if issue.target_type == "link":
            issue.line = find("link", issue.target)
        elif issue.target_type == "joint":
            issue.line = find("joint", issue.target)
