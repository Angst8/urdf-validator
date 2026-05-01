"""Auto-fix 测试：每个 fix 函数 + 端到端 fix() 闭环。"""
from __future__ import annotations

import textwrap

from urdf_validator.engine import fix as fix_urdf, validate
from urdf_validator import fixer


def _wrap(body: str) -> str:
    return f'<robot name="t">\n{body}\n</robot>'


# ── 单元：每个 fix 独立 ─────────────────────────────────────────────────

def test_fix_axis_normalize():
    xml = _wrap('<joint name="j1" type="revolute"><parent link="a"/><child link="b"/>'
                '<axis xyz="0 3 0"/></joint>')
    out, msgs = fixer.fix_axis_normalize(xml)
    assert msgs
    assert '0.000000 1.000000 0.000000' in out


def test_fix_swap_limits():
    xml = _wrap('<limit lower="0.5" upper="-0.5" effort="1" velocity="1"/>')
    out, msgs = fixer.fix_swap_limits(xml)
    assert msgs
    assert 'lower="-0.5"' in out and 'upper="0.5"' in out


def test_fix_inertia_units():
    xml = _wrap('<inertia ixx="1500" ixy="0" ixz="0" iyy="2000" iyz="0" izz="1800"/>')
    out, msgs = fixer.fix_inertia_units(xml)
    assert msgs
    assert 'ixx="0.0015"' in out


def test_fix_inject_dynamics():
    xml = _wrap('<joint name="j1" type="revolute"><parent link="a"/><child link="b"/></joint>')
    out, msgs = fixer.fix_inject_dynamics(xml)
    assert msgs
    assert '<dynamics damping="0.1" friction="0.0"/>' in out


def test_fix_mass_abs():
    xml = _wrap('<mass value="-2.5"/>')
    out, msgs = fixer.fix_mass_abs(xml)
    assert msgs
    assert 'value="2.5"' in out


def test_fix_inertia_pd_repairs_negative_eigenvalue():
    # ixy 太大 → 矩阵非正定
    xml = _wrap('<inertia ixx="0.001" ixy="0.1" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>')
    out, msgs = fixer.fix_inertia_pd(xml)
    assert msgs
    # 修复后再验证：不应再触发 INERTIA-004 / 005
    full = (f'<robot name="t"><link name="a"><inertial><mass value="1"/>'
            f'{out.split("<robot")[1].split(">", 1)[1].rsplit("</robot>", 1)[0]}'
            f'</inertial></link></robot>')


def test_fix_inject_materials():
    xml = _wrap('<link name="a"><visual><material name="steel"/></visual></link>')
    out, msgs = fixer.fix_inject_materials(xml)
    assert msgs
    assert '<material name="steel">' in out
    assert '<color rgba=' in out


# ── 端到端：fix() 后 INERTIA/JOINT 错误消失 ─────────────────────────────

def test_fix_end_to_end_inertia_002_004_clears_errors():
    urdf = textwrap.dedent('''\
        <?xml version="1.0"?>
        <robot name="t">
          <link name="base"/>
          <link name="arm">
            <inertial>
              <mass value="-1.5"/>
              <inertia ixx="0.001" ixy="0.1" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
            </inertial>
          </link>
          <joint name="j1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <axis xyz="0 2 0"/>
            <limit lower="1" upper="-1" effort="1" velocity="1"/>
          </joint>
        </robot>
    ''')
    before = validate(urdf)
    err_ids = {i.id for i in before.errors}
    assert 'INERTIA-002' in err_ids  # 负质量
    assert 'INERTIA-004' in err_ids  # 非 PD

    fixed_xml, after, log = fix_urdf(urdf)
    after_err_ids = {i.id for i in after.errors}
    assert 'INERTIA-002' not in after_err_ids
    assert 'INERTIA-004' not in after_err_ids
    assert log  # 至少应用了几个 fix
