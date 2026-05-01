"""
回归测试套件。
每条规则至少一个负样本（触发该规则）+ valid fixture 零 error 验证。
"""
from __future__ import annotations

from pathlib import Path

import pytest

from urdf_validator.engine import validate

FIXTURES = Path(__file__).parent / "fixtures"
VALID = FIXTURES / "valid"
INVALID = FIXTURES / "invalid"


# ── 工具函数 ──────────────────────────────────────────────────────────────

def ids_of(report):
    return [i.id for i in report.issues]

def errors_of(report):
    return [i for i in report.issues if i.severity == "error"]

def load(path: Path) -> str:
    return path.read_text(encoding="utf-8")


# ── Valid：无 error ───────────────────────────────────────────────────────

def test_valid_minimal_no_errors():
    report = validate(load(VALID / "minimal_valid.urdf"))
    assert errors_of(report) == [], f"Unexpected errors: {errors_of(report)}"


# ── STRUCT ────────────────────────────────────────────────────────────────

def test_struct001_bad_xml():
    report = validate(load(INVALID / "STRUCT-001_bad_xml.urdf"))
    assert "STRUCT-001" in ids_of(report)


def test_struct002_multi_root():
    report = validate(load(INVALID / "STRUCT-002_multi_root.urdf"))
    assert "STRUCT-002" in ids_of(report)


def test_struct004_cycle():
    report = validate(load(INVALID / "STRUCT-004_cycle.urdf"))
    assert "STRUCT-004" in ids_of(report)


def test_struct005_duplicate_names():
    urdf = """<?xml version="1.0"?>
<robot name="dup">
  <link name="base"/>
  <link name="base"/>
</robot>"""
    report = validate(urdf)
    assert "STRUCT-005" in ids_of(report)


def test_struct006_orphan_link():
    urdf = """<?xml version="1.0"?>
<robot name="orphan">
  <link name="base_link"/>
  <link name="orphan_link"/>
  <link name="child">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="child"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "STRUCT-006" in ids_of(report)


# ── INERTIA ───────────────────────────────────────────────────────────────

def test_inertia001_missing_inertial():
    report = validate(load(INVALID / "INERTIA-001_missing_inertial.urdf"))
    assert "INERTIA-001" in ids_of(report)


def test_inertia002_zero_mass():
    report = validate(load(INVALID / "INERTIA-002_zero_mass.urdf"))
    assert "INERTIA-002" in ids_of(report)


def test_inertia003_negative_diagonal():
    urdf = """<?xml version="1.0"?>
<robot name="neg_diag">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="-0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "INERTIA-003" in ids_of(report)


def test_inertia004_not_positive_definite():
    report = validate(load(INVALID / "INERTIA-004_not_pd.urdf"))
    assert "INERTIA-004" in ids_of(report)


def test_inertia005_triangle_inequality():
    report = validate(load(INVALID / "INERTIA-005_triangle.urdf"))
    assert "INERTIA-005" in ids_of(report)


def test_inertia006_unit_error():
    report = validate(load(INVALID / "INERTIA-006_unit_error.urdf"))
    assert "INERTIA-006" in ids_of(report)


def test_inertia007_com_far():
    urdf = """<?xml version="1.0"?>
<robot name="far_com">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <origin xyz="50 0 0" rpy="0 0 0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "INERTIA-007" in ids_of(report)


# ── JOINT ─────────────────────────────────────────────────────────────────

def test_joint001_no_limit():
    report = validate(load(INVALID / "JOINT-001_no_limit.urdf"))
    assert "JOINT-001" in ids_of(report)


def test_joint002_bad_range():
    report = validate(load(INVALID / "JOINT-002_bad_range.urdf"))
    assert "JOINT-002" in ids_of(report)


def test_joint003_zero_effort():
    urdf = """<?xml version="1.0"?>
<robot name="zero_effort">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="0" velocity="1.0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "JOINT-003" in ids_of(report)


def test_joint003_zero_velocity():
    urdf = """<?xml version="1.0"?>
<robot name="zero_vel">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "JOINT-003" in ids_of(report)


def test_joint005_bad_axis():
    report = validate(load(INVALID / "JOINT-005_bad_axis.urdf"))
    assert "JOINT-005" in ids_of(report)


def test_joint006_zero_axis():
    urdf = """<?xml version="1.0"?>
<robot name="zero_axis">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 0"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "JOINT-006" in ids_of(report)


def test_joint007_mimic_missing():
    urdf = """<?xml version="1.0"?>
<robot name="bad_mimic">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
    <mimic joint="nonexistent_joint"/>
  </joint>
</robot>"""
    report = validate(urdf)
    assert "JOINT-007" in ids_of(report)


def test_joint008_degree_rpy():
    report = validate(load(INVALID / "JOINT-008_degree_rpy.urdf"))
    assert "JOINT-008" in ids_of(report)


# ── 报告格式 ──────────────────────────────────────────────────────────────

def test_report_json_serializable():
    import json
    report = validate(load(INVALID / "INERTIA-004_not_pd.urdf"))
    parsed = json.loads(report.to_json())
    assert "issues" in parsed
    assert "summary" in parsed
    assert parsed["summary"]["errors"] > 0


def test_report_markdown_contains_id():
    report = validate(load(INVALID / "JOINT-001_no_limit.urdf"))
    md = report.to_markdown()
    assert "JOINT-001" in md


def test_report_passed_flag():
    report = validate(load(VALID / "minimal_valid.urdf"))
    assert report.passed is True

    report_fail = validate(load(INVALID / "INERTIA-001_missing_inertial.urdf"))
    assert report_fail.passed is False


# ── Valid：simple_arm 无 error ────────────────────────────────────────────

def test_valid_simple_arm_no_errors():
    report = validate(load(VALID / "simple_arm.urdf"))
    errs = errors_of(report)
    assert errs == [], f"Unexpected errors in simple_arm: {errs}"


# ── MESH（纯 numpy STL）────────────────────────────────────────────────────

MESHES_DIR = FIXTURES / "meshes"


def _make_mesh_urdf(stl_key: str, role: str = "collision") -> tuple[str, dict]:
    """Return (urdf_str, meshes_dict) with the given STL key."""
    urdf = f"""<?xml version="1.0"?>
<robot name="mesh_test">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="package://robot/meshes/{stl_key}"/>
      </geometry>
    </visual>
    <{role}>
      <geometry>
        <mesh filename="package://robot/meshes/{stl_key}"/>
      </geometry>
    </{role}>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    mesh_data = (MESHES_DIR / stl_key).read_bytes()
    meshes = {f"robot/meshes/{stl_key}": mesh_data}
    return urdf, meshes


def test_mesh001_valid_stl_parseable():
    urdf, meshes = _make_mesh_urdf("convex_box.stl", role="collision")
    report = validate(urdf, meshes=meshes)
    mesh_ids = [i.id for i in report.issues if i.category == "mesh"]
    assert "MESH-001" not in mesh_ids, "Valid STL should not trigger MESH-001"


def test_mesh001_corrupted_stl():
    urdf, meshes = _make_mesh_urdf("convex_box.stl", role="collision")
    # Corrupt the data
    key = list(meshes.keys())[0]
    meshes[key] = b'\x00' * 20   # too short to be valid binary STL
    report = validate(urdf, meshes=meshes)
    assert "MESH-001" in ids_of(report)


def test_mesh003_high_face_count_collision():
    urdf, meshes = _make_mesh_urdf("highface_1040.stl", role="collision")
    report = validate(urdf, meshes=meshes)
    assert "MESH-003" in ids_of(report)


def test_mesh003_not_triggered_for_visual():
    urdf, meshes = _make_mesh_urdf("highface_1040.stl", role="visual")
    report = validate(urdf, meshes=meshes)
    assert "MESH-003" not in ids_of(report)


def test_mesh004_convex_box_not_triggered():
    urdf, meshes = _make_mesh_urdf("convex_box.stl", role="collision")
    report = validate(urdf, meshes=meshes)
    assert "MESH-004" not in ids_of(report), "Convex box should not trigger MESH-004"


def test_inertia007_com_outside_stl_aabb():
    """CoM set 10 m away from a 0.1 m cube mesh → INERTIA-007."""
    urdf = """<?xml version="1.0"?>
<robot name="bad_com">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <origin xyz="10 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="package://robot/meshes/convex_box.stl"/>
      </geometry>
    </visual>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    mesh_data = (MESHES_DIR / "convex_box.stl").read_bytes()
    meshes = {"robot/meshes/convex_box.stl": mesh_data}
    report = validate(urdf, meshes=meshes)
    assert "INERTIA-007" in ids_of(report)


def test_inertia007_com_inside_stl_aabb_no_trigger():
    """CoM at origin, cube centered at origin → should NOT trigger INERTIA-007."""
    urdf = """<?xml version="1.0"?>
<robot name="good_com">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="package://robot/meshes/convex_box.stl"/>
      </geometry>
    </visual>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="1.0"/>
  </joint>
</robot>"""
    mesh_data = (MESHES_DIR / "convex_box.stl").read_bytes()
    meshes = {"robot/meshes/convex_box.stl": mesh_data}
    report = validate(urdf, meshes=meshes)
    assert "INERTIA-007" not in ids_of(report)
