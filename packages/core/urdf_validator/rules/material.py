"""材质引用检查（sw2urdf 风格）。

MATERIAL-001 (warning): 引用了未在 URDF 里定义、且不在材质库里的 material name
MATERIAL-002 (info)   : 顶层 material 定义缺 <color> 也缺 <texture>
"""
from __future__ import annotations

import re
from typing import List

from ..engine import RuleSet, URDFModel
from ..materials import MATERIAL_LIBRARY, material_references, parse_materials
from ..report import Issue


class MaterialRules(RuleSet):
    def check(self, model: URDFModel, meshes=None) -> List[Issue]:
        issues: List[Issue] = []
        xml = model.raw_xml

        defined = set(parse_materials(xml).keys())
        # 顶层 material 定义但只有 name（无 color/texture）
        for m in re.finditer(r'<material\b[^>]*\bname\s*=\s*"([^"]+)"[^>]*>(.*?)</material>',
                             xml, re.DOTALL):
            name, body = m.group(1), m.group(2)
            if '<color' not in body and '<texture' not in body:
                issues.append(Issue(
                    id='MATERIAL-002', severity='info', category='structure',
                    target=name, target_type='link',
                    message=f"材质 '{name}' 既无 <color> 也无 <texture>，仿真器可能渲染为默认灰色。",
                    fix_suggestion=f"添加 <color rgba=\"...\"/>。可使用材质库里的预设名称 "
                                   f"(steel/aluminum/plastic_white/...) 自动注入。",
                    detail={'auto_fix': 'inject_materials' if name in MATERIAL_LIBRARY else None},
                ))

        # 引用但未定义
        referenced = material_references(xml)
        for name in sorted(referenced - defined):
            in_lib = name in MATERIAL_LIBRARY
            issues.append(Issue(
                id='MATERIAL-001',
                severity='warning' if not in_lib else 'info',
                category='structure',
                target=name, target_type='link',
                message=(
                    f"引用了未定义的材质 '{name}'。"
                    + ("（材质库可自动注入定义）" if in_lib else "")
                ),
                fix_suggestion=(
                    f"在 <robot> 顶层添加 <material name=\"{name}\"><color rgba=\"...\"/></material>，"
                    + ("或运行 --fix 自动从材质库注入。" if in_lib else "")
                ),
                detail={'auto_fix': 'inject_materials' if in_lib else None},
            ))

        return issues
