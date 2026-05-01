"""
材质库（sw2urdf 风格）。
14 种常见工业材质，rgba 取值参考 SolidWorks 默认外观 + Gazebo 约定。
"""
from __future__ import annotations

# rgba 字符串："R G B A"，0-1 范围
MATERIAL_LIBRARY = {
    # 金属
    'steel':         '0.65 0.65 0.7 1.0',
    'stainless':     '0.78 0.78 0.82 1.0',
    'aluminum':      '0.85 0.85 0.88 1.0',
    'brass':         '0.90 0.75 0.30 1.0',
    'copper':        '0.85 0.55 0.35 1.0',
    # 塑料
    'plastic_white': '0.95 0.95 0.95 1.0',
    'plastic_black': '0.10 0.10 0.10 1.0',
    'plastic_red':   '0.85 0.15 0.15 1.0',
    'plastic_blue':  '0.15 0.30 0.85 1.0',
    'plastic_green': '0.20 0.70 0.30 1.0',
    # 其他
    'rubber':        '0.05 0.05 0.05 1.0',
    'glass':         '0.70 0.85 0.95 0.5',
    'wood':          '0.60 0.40 0.20 1.0',
    'carbon_fiber':  '0.15 0.15 0.18 1.0',
}


def parse_materials(xml: str) -> dict:
    """提取 URDF 里的 material 定义：{name: rgba_str}。"""
    import re
    out: dict = {}
    pat = re.compile(
        r'<material\b[^>]*\bname\s*=\s*"([^"]+)"[^>]*>\s*'
        r'<color\b[^>]*\brgba\s*=\s*"([^"]+)"',
    )
    for m in pat.finditer(xml):
        out[m.group(1)] = m.group(2)
    return out


def material_references(xml: str) -> set:
    """提取 URDF 里所有引用的 material name（visual 内 <material name="X"/>）。"""
    import re
    return set(re.findall(r'<material\b[^>]*\bname\s*=\s*"([^"]+)"[^>]*/>', xml))
