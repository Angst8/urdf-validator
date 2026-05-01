"""
URDF 自动修复器。

设计原则（遵循 Karpathy skills 的 Surgical Changes）：
- 每个 fix 函数是纯文本变换：(xml_str) → (new_xml_str, [描述])
- 用正则在原字符串上做最小改动，保留用户的注释/缩进/换行
- 安全 fixes 直接做；惯量重构类（risky）保证矩阵半正定 + 三角不等式
- 不改任何标签结构，只动属性值
"""
from __future__ import annotations

import math
import re
from typing import List, Tuple

import numpy as np


_FloatRE = r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?'


# ── 工具：定位单个元素并替换属性 ─────────────────────────────────────────

def _replace_attr(xml: str, tag_match: str, attr: str, new_value: str) -> str:
    """在已定位到的 tag 字符串上，把 attr="..." 替换为 attr="new_value"。"""
    pat = re.compile(rf'(\b{attr}\s*=\s*")[^"]*(")')
    return pat.sub(rf'\g<1>{new_value}\g<2>', tag_match, count=1)


def _iter_elements(xml: str, tag: str):
    """yield (start, end, tag_str) for each <tag ... /> or <tag ...>...</tag> opening."""
    for m in re.finditer(rf'<{tag}\b[^>]*?/?>', xml):
        yield m.start(), m.end(), m.group(0)


# ── 1. JOINT-005：归一化 axis 向量 ──────────────────────────────────────

def fix_axis_normalize(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    for m in list(re.finditer(r'<axis\b[^>]*xyz\s*=\s*"([^"]+)"[^>]*/>', out)):
        try:
            parts = [float(v) for v in m.group(1).split()]
            if len(parts) != 3:
                continue
            n = math.sqrt(sum(p * p for p in parts))
            if n == 0 or abs(n - 1.0) < 1e-6:
                continue
            new = ' '.join(f'{p / n:.6f}' for p in parts)
            new_tag = m.group(0).replace(f'"{m.group(1)}"', f'"{new}"', 1)
            out = out.replace(m.group(0), new_tag, 1)
            msgs.append(f"axis 归一化: [{m.group(1)}] → [{new}]")
        except ValueError:
            continue
    return out, msgs


# ── 2. JOINT-002：交换反转的 lower/upper ────────────────────────────────

def fix_swap_limits(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    for m in list(re.finditer(
        r'<limit\b[^>]*\blower\s*=\s*"(' + _FloatRE + r')"[^>]*\bupper\s*=\s*"(' + _FloatRE + r')"[^>]*/?>',
        out,
    )):
        lo, up = float(m.group(1)), float(m.group(2))
        if lo <= up:
            continue
        tag = m.group(0)
        new_tag = _replace_attr(tag, tag, 'lower', f'{up}')
        new_tag = _replace_attr(new_tag, new_tag, 'upper', f'{lo}')
        out = out.replace(tag, new_tag, 1)
        msgs.append(f"limit 交换: lower={lo} upper={up} → lower={up} upper={lo}")
    return out, msgs


# ── 3. INERTIA-006：单位换算 ×1e-6（启发式：所有对角元 > 100） ──────────

def fix_inertia_units(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    for m in list(re.finditer(r'<inertia\b[^/>]*/>', out)):
        tag = m.group(0)
        attrs = dict(re.findall(rf'(\w+)\s*=\s*"({_FloatRE})"', tag))
        try:
            diag = [float(attrs.get(k, '0')) for k in ('ixx', 'iyy', 'izz')]
        except ValueError:
            continue
        if not all(d > 100 for d in diag):
            continue
        new_tag = tag
        for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'):
            if k in attrs:
                v = float(attrs[k]) * 1e-6
                new_tag = _replace_attr(new_tag, new_tag, k, f'{v:.9g}')
        out = out.replace(tag, new_tag, 1)
        msgs.append(f"inertia 单位换算 ×1e-6 (diag={diag})")
    return out, msgs


# ── 4. JOINT-009：注入默认 dynamics ─────────────────────────────────────

def fix_inject_dynamics(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    # 匹配 revolute/prismatic 关节里没有 <dynamics> 的
    pat = re.compile(
        r'(<joint\b[^>]*\btype\s*=\s*"(?:revolute|prismatic|continuous)"[^>]*>)(.*?)(</joint>)',
        re.DOTALL,
    )
    def _inject(m: re.Match) -> str:
        head, body, tail = m.group(1), m.group(2), m.group(3)
        if '<dynamics' in body:
            return m.group(0)
        name = (re.search(r'\bname\s*=\s*"([^"]+)"', head) or [None, '?'])[1]
        msgs.append(f"joint '{name}': 注入 <dynamics damping=\"0.1\" friction=\"0.0\"/>")
        # 保留缩进风格：找最后一个非空行的缩进
        lines = body.rstrip('\n').split('\n')
        indent = ''
        for ln in reversed(lines):
            stripped = ln.lstrip()
            if stripped.startswith('<'):
                indent = ln[:len(ln) - len(stripped)]
                break
        injected = f'\n{indent}<dynamics damping="0.1" friction="0.0"/>'
        return head + body.rstrip('\n') + injected + '\n' + tail.lstrip()
    out = pat.sub(_inject, out)
    return out, msgs


# ── 5. INERTIA-004：特征分解使矩阵半正定 ────────────────────────────────

def _inertia_matrix(attrs: dict) -> np.ndarray:
    return np.array([
        [float(attrs.get('ixx', 0)), float(attrs.get('ixy', 0)), float(attrs.get('ixz', 0))],
        [float(attrs.get('ixy', 0)), float(attrs.get('iyy', 0)), float(attrs.get('iyz', 0))],
        [float(attrs.get('ixz', 0)), float(attrs.get('iyz', 0)), float(attrs.get('izz', 0))],
    ])


def _matrix_to_attrs(I: np.ndarray) -> dict:
    return {
        'ixx': f'{I[0, 0]:.9g}', 'ixy': f'{I[0, 1]:.9g}', 'ixz': f'{I[0, 2]:.9g}',
        'iyy': f'{I[1, 1]:.9g}', 'iyz': f'{I[1, 2]:.9g}', 'izz': f'{I[2, 2]:.9g}',
    }


def _rewrite_inertia(tag: str, new_attrs: dict) -> str:
    out = tag
    for k, v in new_attrs.items():
        out = _replace_attr(out, out, k, v)
    return out


def fix_inertia_pd(xml: str) -> Tuple[str, List[str]]:
    """特征分解 → 钳负特征值 → 同时强制三角不等式 → 重建。

    一步处理 INERTIA-004 (PD) + INERTIA-005 (triangle) 避免分两次造成误差累积。
    """
    msgs: List[str] = []
    out = xml
    EPS = 1e-9  # > 规则的 1e-10 阈值
    for m in list(re.finditer(r'<inertia\b[^/>]*/>', out)):
        tag = m.group(0)
        attrs = dict(re.findall(rf'(\w+)\s*=\s*"({_FloatRE})"', tag))
        try:
            I = _inertia_matrix(attrs)
        except ValueError:
            continue
        evals_orig, evecs = np.linalg.eigh(I)
        evals = evals_orig.copy()
        # Step 1: PD — 钳到稳健阈值
        evals = np.maximum(evals, EPS)
        # Step 2: 三角不等式 — 反复钳 + 重建后再验证（eigh 重排 + 浮点误差）
        I_new = None
        for safety in (0.99, 0.95, 0.9, 0.8, 0.5, 0.3):
            evals_try = evals.copy()
            for _ in range(8):
                idx_max = int(np.argmax(evals_try))
                sum_others = float(evals_try.sum() - evals_try[idx_max])
                if evals_try[idx_max] <= sum_others * safety:
                    break
                evals_try[idx_max] = sum_others * safety
            evals_try = np.maximum(evals_try, EPS)
            I_try = evecs @ np.diag(evals_try) @ evecs.T
            check_evals = np.sort(np.linalg.eigvalsh(I_try))
            ok_pd = bool(check_evals[0] > 1e-10)
            ok_tri = bool(check_evals[0] + check_evals[1] >= check_evals[2] - 1e-10)
            if ok_pd and ok_tri:
                I_new = I_try
                evals = evals_try
                break
        if I_new is None:
            # 兜底：直接写各向同性矩阵 (sum_evals/3) * I 保证肯定通过
            iso = float(max(EPS, np.maximum(evals_orig, EPS).mean()))
            I_new = np.eye(3) * iso
            evals = np.array([iso, iso, iso])
        if np.allclose(evals, evals_orig, rtol=1e-10):
            continue
        new_tag = _rewrite_inertia(tag, _matrix_to_attrs(I_new))
        out = out.replace(tag, new_tag, 1)
        msgs.append(
            f"inertia 重建: {np.array2string(evals_orig, precision=4)} "
            f"→ {np.array2string(evals, precision=4)}"
        )
    return out, msgs


# ── 6. INERTIA-005：特征值三角不等式（最大 ≤ 其他两个之和）─────────────

def fix_inertia_triangle(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    for m in list(re.finditer(r'<inertia\b[^/>]*/>', out)):
        tag = m.group(0)
        attrs = dict(re.findall(rf'(\w+)\s*=\s*"({_FloatRE})"', tag))
        try:
            I = _inertia_matrix(attrs)
        except ValueError:
            continue
        evals, evecs = np.linalg.eigh(I)
        if (evals <= 0).any():
            continue  # 留给 fix_inertia_pd
        idx_max = int(np.argmax(evals))
        sum_others = float(evals.sum() - evals[idx_max])
        if evals[idx_max] <= sum_others + 1e-9:
            continue
        evals[idx_max] = sum_others * 0.999
        I_new = evecs @ np.diag(evals) @ evecs.T
        new_tag = _rewrite_inertia(tag, _matrix_to_attrs(I_new))
        out = out.replace(tag, new_tag, 1)
        msgs.append(f"inertia 三角不等式修复: 最大特征值钳到 {evals[idx_max]:.6g}")
    return out, msgs


# ── 7. INERTIA-002：mass 取绝对值 ───────────────────────────────────────

def fix_mass_abs(xml: str) -> Tuple[str, List[str]]:
    msgs: List[str] = []
    out = xml
    for m in list(re.finditer(r'<mass\b[^>]*\bvalue\s*=\s*"(' + _FloatRE + r')"[^>]*/>', out)):
        v = float(m.group(1))
        if v >= 0:
            continue
        tag = m.group(0)
        new_tag = _replace_attr(tag, tag, 'value', f'{abs(v):.9g}')
        out = out.replace(tag, new_tag, 1)
        msgs.append(f"mass 取绝对值: {v} → {abs(v)}")
    return out, msgs


# ── 8. 材质库注入（sw2urdf 风格）────────────────────────────────────────

def fix_inject_materials(xml: str) -> Tuple[str, List[str]]:
    """如果 URDF 引用了未定义的材质名，从材质库里注入定义。"""
    from .materials import MATERIAL_LIBRARY

    msgs: List[str] = []
    # 已定义的材质名（顶层 <material name="X"><color/></material>）
    defined = set(re.findall(
        r'<material\b[^>]*\bname\s*=\s*"([^"]+)"[^>]*>\s*<color\b',
        xml,
    ))
    # 引用（<material name="X"/> 无 color/texture 子元素）
    referenced = set(re.findall(
        r'<material\b[^>]*\bname\s*=\s*"([^"]+)"[^>]*/>',
        xml,
    ))
    missing = (referenced - defined) & set(MATERIAL_LIBRARY.keys())
    if not missing:
        return xml, msgs

    block_lines = []
    for name in sorted(missing):
        rgba = MATERIAL_LIBRARY[name]
        block_lines.append(
            f'  <material name="{name}">\n'
            f'    <color rgba="{rgba}"/>\n'
            f'  </material>'
        )
        msgs.append(f"注入材质 '{name}' rgba=({rgba})")
    block = '\n'.join(block_lines) + '\n'

    # 注入到 <robot ...> 标签后
    out = re.sub(
        r'(<robot\b[^>]*>\s*\n)',
        r'\1' + block,
        xml,
        count=1,
    )
    return out, msgs


# ── 总入口 ──────────────────────────────────────────────────────────────

ALL_FIXES = [
    ('axis_normalize',   fix_axis_normalize),
    ('swap_limits',      fix_swap_limits),
    ('inertia_units',    fix_inertia_units),
    ('inject_dynamics',  fix_inject_dynamics),
    ('inertia_pd',       fix_inertia_pd),
    ('inertia_triangle', fix_inertia_triangle),
    ('mass_abs',         fix_mass_abs),
    ('inject_materials', fix_inject_materials),
]


def fix_all(xml: str) -> Tuple[str, List[Tuple[str, List[str]]]]:
    """依次跑所有 fixer，返回 (修复后 xml, [(fix_name, [详情])])。"""
    out = xml
    log: List[Tuple[str, List[str]]] = []
    for name, fn in ALL_FIXES:
        out, msgs = fn(out)
        if msgs:
            log.append((name, msgs))
    return out, log
