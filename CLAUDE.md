# URDF Validator — 工程规格

## 当前状态

从零开始。按下方「开发顺序」逐周推进，**不要跳周**。

---

## 产品一句话定位

开发者把 URDF 丢进来，立刻知道**哪里会让 Isaac Sim / MuJoCo 崩、哪里物理不合理**。比 `check_urdf` 强一个数量级。

---

## 架构（已定，不再讨论）

**纯前端 + Pyodide，无后端，静态托管。**

```
packages/
├── core/          ← Python 校验引擎（CLI 和 Pyodide 共用同一份代码）
│   └── urdf_validator/
│       ├── rules/
│       │   ├── structure.py
│       │   ├── inertia.py
│       │   ├── joint.py
│       │   ├── mesh.py
│       │   └── collision.py
│       ├── engine.py   ← 规则注册 + 批量执行
│       ├── report.py   ← Issue dataclass + JSON/Markdown 输出
│       └── cli.py      ← `urdf-validator robot.urdf --format json`
│   pyproject.toml
│
└── web/           ← React + Vite + TypeScript
    ├── src/
    │   ├── components/
    │   │   ├── IssueList.tsx
    │   │   ├── Viewer3D.tsx      ← Three.js + urdf-loader
    │   │   └── XmlEditor.tsx     ← Monaco Editor
    │   ├── workers/
    │   │   └── pyodide.worker.ts ← Pyodide 跑在 Web Worker，不阻塞 UI
    │   └── App.tsx
    └── package.json
```

**关键约束：**
- Pyodide Worker 用 `postMessage` 通信，主线程永远不 block
- 用户文件全程在浏览器内存，不上传任何服务器
- v1 不支持 xacro，检测到立即报错：`检测到 xacro 语法，请先运行: xacro file.xacro > file.urdf`

---

## Issue 数据结构（所有规则输出统一格式）

```python
# core/urdf_validator/report.py
from dataclasses import dataclass
from typing import Literal, Optional

Severity = Literal["error", "warning", "info"]
Category = Literal["structure", "inertia", "joint", "mesh", "collision"]

@dataclass
class Issue:
    id: str            # e.g. "INERTIA-004"
    severity: Severity
    category: Category
    target: str        # link 或 joint 的名字
    target_type: Literal["link", "joint", "file"]
    message: str       # 人看的描述
    line: Optional[int]         # XML 中的行号（能拿到就拿）
    fix_suggestion: str         # 一句话修复建议
    detail: Optional[dict] = None  # 附加数值，如 eigenvalues=[...]
```

---

## 校验规则全集

### STRUCT — 结构性

| ID | Severity | 检查 |
|---|---|---|
| STRUCT-001 | error | XML 格式合法，能被解析 |
| STRUCT-002 | error | 恰好一个 root link（无 parent 的 link） |
| STRUCT-003 | error | joint 引用的 parent/child link 都存在 |
| STRUCT-004 | error | 运动学树无环（用 networkx 检测有向图是否为 DAG） |
| STRUCT-005 | error | link 名字唯一、joint 名字唯一 |
| STRUCT-006 | warning | 孤立 link（未被任何 joint 引用，且不是 root） |

### INERTIA — 惯量物理性（核心价值）

| ID | Severity | 检查 |
|---|---|---|
| INERTIA-001 | error | 每个非 fixed-joint child link 必须有 `<inertial>` |
| INERTIA-002 | error | mass > 0 |
| INERTIA-003 | error | Ixx > 0, Iyy > 0, Izz > 0 |
| INERTIA-004 | error | 惯量矩阵正定：`np.linalg.eigh(I)` 的全部特征值 > 1e-10 |
| INERTIA-005 | error | 三角不等式（对 principal moments 排序后 λ₁+λ₂ ≥ λ₃） |
| INERTIA-006 | warning | 数量级合理性（见下方算法） |
| INERTIA-007 | warning | 质心在 visual mesh 的 AABB 内（有 mesh 时才检查） |
| INERTIA-008 | info | mass < 0.001 kg 或 mass > 10000 kg 时提示 |

**INERTIA-006 算法（专抓单位错误）：**
```python
# 用 mass 和 visual bbox 估算参考惯量，与实际值比较
def estimate_reference_inertia(mass_kg: float, bbox_extents: np.ndarray) -> float:
    # 把 mesh 近似为均匀长方体
    x, y, z = bbox_extents
    ixx = mass_kg / 12 * (y**2 + z**2)
    iyy = mass_kg / 12 * (x**2 + z**2)
    izz = mass_kg / 12 * (x**2 + y**2)
    return max(ixx, iyy, izz)   # 取最大值作为参考

# 实际对角线最大值 vs 参考值，偏差 > 100x 报 warning
ratio = max(Ixx, Iyy, Izz) / reference
if ratio > 100 or ratio < 0.01:
    # 报 INERTIA-006，detail 中附上 ratio 和推测原因
    # ratio > 100：可能是 g·mm² 没转换到 kg·m²（差 1e6）
    # ratio < 0.01：惯量值可能太小
```

### JOINT — 关节属性

| ID | Severity | 检查 |
|---|---|---|
| JOINT-001 | error | revolute/prismatic 必须有 `<limit>` |
| JOINT-002 | error | limit.lower < limit.upper |
| JOINT-003 | error | limit.velocity > 0 且 limit.effort > 0 |
| JOINT-004 | warning | continuous joint 有 `<limit>`（通常是错误） |
| JOINT-005 | error | axis 是单位向量（`abs(norm - 1.0) < 1e-3`） |
| JOINT-006 | error | axis 不是零向量 |
| JOINT-007 | error | `<mimic>` 引用的 joint 存在 |
| JOINT-008 | warning | origin rpy 任一分量的绝对值 > 2π（可能把 degrees 写成了 radians） |
| JOINT-009 | info | revolute/prismatic 缺 `<dynamics>`（damping/friction） |

### MESH — 网格

| ID | Severity | 检查（仅 ZIP 模式可用） |
|---|---|---|
| MESH-001 | error | mesh 文件能被 trimesh 解析 |
| MESH-002 | warning | `package://` 路径无法在 ZIP 内解析（单文件模式降为 info） |
| MESH-003 | warning | collision mesh 面数 > 1000 |
| MESH-004 | warning | collision mesh 非凸（`trimesh.convex.is_convex(mesh)`） |
| MESH-005 | info | visual 和 collision 用了同一个高精度 mesh |
| MESH-006 | warning | `<geometry><mesh scale="..."/>` 含负数或零分量 |

### COLLISION — 自碰撞

| ID | Severity | 检查 |
|---|---|---|
| COLLISION-001 | warning | zero-pose 下非相邻 link 的 AABB 相交（bbox 层面粗检测即可） |

---

## 开发顺序（严格按顺序，不跳周）

### Week 1：Python core — STRUCT + INERTIA

**目标：** `python -m urdf_validator robot.urdf` 能输出 JSON 报告。

**任务清单：**
1. 建 `packages/core/` 目录，写 `pyproject.toml`
2. 实现 `report.py`（Issue dataclass）
3. 实现 `engine.py`（规则注册 + 执行，输出 `List[Issue]`）
4. 实现 `rules/structure.py`（STRUCT-001 ~ 006）
5. 实现 `rules/inertia.py`（INERTIA-001 ~ 008）
6. 写测试（见下方测试数据集）
7. 临时 CLI：`python -m urdf_validator <file>`，打印 JSON

**pyproject.toml 关键部分：**
```toml
[project]
name = "urdf-validator"
requires-python = ">=3.9"
dependencies = [
    "numpy>=1.24",
    "networkx>=3.0",
    "trimesh>=4.0",
]

[project.optional-dependencies]
mesh = ["trimesh[easy]>=4.0"]

[project.scripts]
urdf-validator = "urdf_validator.cli:main"
```

**engine.py 接口：**
```python
def validate(urdf_content: str, meshes: dict[str, bytes] | None = None) -> list[Issue]:
    """
    urdf_content: URDF XML 字符串
    meshes: {相对路径: 文件字节}，ZIP模式下传入，None表示跳过mesh校验
    返回 Issue 列表，按 severity 排序（error 在前）
    """
```

**Week 1 完成标准：**
- 用 UR5 URDF 运行，0 errors（UR5 是干净的）
- 用故意写坏的测试 URDF（见测试数据集），每条规则触发 1 个对应 error

---

### Week 2：JOINT 规则 + 正式 CLI

**目标：** CLI 完整可用，能输出 JSON / Markdown，支持 `--fail-on error` 退出码。

**任务：**
1. 实现 `rules/joint.py`（JOINT-001 ~ 009）
2. 完善 `cli.py`：参数 `--format json|markdown|text`，`--fail-on error|warning`
3. 补齐所有规则的测试

**CLI 接口：**
```bash
urdf-validator robot.urdf                        # text 输出到 stdout
urdf-validator robot.urdf --format json          # JSON 到 stdout
urdf-validator robot.urdf --format json > r.json # 给 CI 用
urdf-validator robot.urdf --fail-on error        # error 时 exit(1)
```

---

### Week 3：Pyodide Worker 集成

**目标：** 前端能上传 URDF，Worker 跑校验，页面显示 Issue 列表（无 3D 视图）。

**Worker 通信协议（postMessage）：**
```typescript
// 主线程 → Worker
type WorkerRequest =
  | { type: 'init' }                          // 初始化 Pyodide
  | { type: 'validate'; urdf: string; meshes?: Record<string, Uint8Array> }

// Worker → 主线程
type WorkerResponse =
  | { type: 'ready' }
  | { type: 'progress'; message: string }     // 加载 Pyodide 包时的进度
  | { type: 'result'; issues: Issue[] }
  | { type: 'error'; message: string }
```

**Worker 初始化顺序：**
```typescript
// pyodide.worker.ts
importScripts('https://cdn.jsdelivr.net/pyodide/v0.25.0/full/pyodide.js')

const pyodide = await loadPyodide()
await pyodide.loadPackage(['numpy', 'networkx'])
// trimesh 体积大，按需加载（只有 ZIP 模式才加载）

// 把 Python core 代码打包成字符串内联进去（wheel 文件或 pyodide.runPython）
```

**Week 3 完成标准：** 上传 UR5 URDF → 页面显示 Issue 列表（即使没有 3D）。

---

### Week 4：三栏 UI + 3D 可视化

**布局：**
```
┌──────────┬─────────────────┬──────────────┐
│          │                 │              │
│ Issue    │   Three.js      │   Monaco     │
│ List     │   Viewer        │   XML Editor │
│ 可筛选   │   urdf-loader   │   只读+跳转  │
│          │                 │              │
└──────────┴─────────────────┴──────────────┘
```

**联动交互（必须实现）：**
- 点击 Issue → 3D 高亮对应 link（红色描边）+ XML 跳到对应行
- 点击 3D 中 link → 左侧过滤该 link 的所有 Issue
- XML gutter：error 行红点，warning 行黄点

**依赖版本：**
```json
{
  "three": "0.160.x",
  "urdf-loader": "0.12.x",
  "@monaco-editor/react": "4.x",
  "jszip": "3.10.x"
}
```

---

### Week 5：ZIP 包支持 + MESH 规则

**ZIP 处理（在主线程用 JSZip，不在 Worker）：**
```typescript
// package:// 路径解析规则
// package://robot_description/meshes/arm.stl
// → ZIP 内查找 robot_description/meshes/arm.stl 或 meshes/arm.stl
function resolvePackagePath(packageUrl: string, zipFiles: Record<string, Uint8Array>): Uint8Array | null
```

---

### Week 6：COLLISION 规则 + 发布

- COLLISION-001：AABB 相交检测（trimesh 的 `bounds` 属性）
- 文档：README + 一个 GitHub Action 示例
- 部署：Netlify / GitHub Pages（静态）

---

## 测试数据集（Week 1 前必须准备）

### 正向测试（应该 0 errors）

从 GitHub 下载，放 `packages/core/tests/fixtures/valid/`：
- `ur5.urdf` — ros-industrial/universal_robot
- `panda.urdf` — frankaemika/franka_ros

### 负向测试（每条规则一个文件）

放 `packages/core/tests/fixtures/invalid/`，文件名 = 规则 ID：

```
STRUCT-002_no_root.urdf       → 两个 link 都有 parent
STRUCT-004_cycle.urdf         → A→B→C→A 形成环
INERTIA-001_missing.urdf      → revolute child link 无 <inertial>
INERTIA-002_zero_mass.urdf    → <mass value="0"/>
INERTIA-004_not_pd.urdf       → Ixx=1, Ixy=10, Iyy=1, Izz=1（不正定）
INERTIA-005_triangle.urdf     → Ixx=1, Iyy=1, Izz=100（违反三角不等式）
INERTIA-006_unit_error.urdf   → mass=1.0kg 但惯量用 g·mm²（偏差1e6倍）
JOINT-001_no_limit.urdf       → revolute joint 无 <limit>
JOINT-002_bad_range.urdf      → lower=1.0, upper=-1.0
JOINT-005_bad_axis.urdf       → axis xyz="2 0 0"（不是单位向量）
JOINT-008_degree_rpy.urdf     → rpy="0 90 0"（应该是弧度，90 >> 2π）
```

**测试写法（pytest）：**
```python
# tests/test_rules.py
import pytest
from pathlib import Path
from urdf_validator.engine import validate

FIXTURES = Path(__file__).parent / "fixtures"

@pytest.mark.parametrize("filename,expected_id", [
    ("INERTIA-004_not_pd.urdf", "INERTIA-004"),
    ("INERTIA-005_triangle.urdf", "INERTIA-005"),
    ("JOINT-001_no_limit.urdf", "JOINT-001"),
])
def test_negative_cases(filename, expected_id):
    urdf = (FIXTURES / "invalid" / filename).read_text()
    issues = validate(urdf)
    ids = [i.id for i in issues]
    assert expected_id in ids, f"Expected {expected_id} in {ids}"

@pytest.mark.parametrize("filename", ["ur5.urdf", "panda.urdf"])
def test_valid_robots_no_errors(filename):
    urdf = (FIXTURES / "valid" / filename).read_text()
    issues = validate(urdf)
    errors = [i for i in issues if i.severity == "error"]
    assert len(errors) == 0, f"Unexpected errors: {errors}"
```

---

## 不做的事（不讨论，直接跳过）

- ❌ xacro 解析（v2）
- ❌ 自动修复 URDF（只报告）
- ❌ 格式转换（MJCF/USD）
- ❌ 在线编辑器
- ❌ 用户账户 / 历史记录

---

## 关键算法备忘

### 惯量矩阵正定性检验

```python
import numpy as np

def check_positive_definite(ixx, ixy, ixz, iyy, iyz, izz):
    I = np.array([
        [ixx, ixy, ixz],
        [ixy, iyy, iyz],
        [ixz, iyz, izz]
    ])
    # eigh 专为对称矩阵设计，结果一定是实数
    eigenvalues, _ = np.linalg.eigh(I)
    return eigenvalues, bool(np.all(eigenvalues > 1e-10))
```

### 三角不等式（对 principal moments）

```python
def check_triangle_inequality(eigenvalues):
    e = np.sort(eigenvalues)   # 升序：λ₁ ≤ λ₂ ≤ λ₃
    # 物理约束：任意两个主惯量之和 ≥ 第三个
    ok = (e[0] + e[1] >= e[2] - 1e-10)
    return ok
```

### kinematic tree 无环检测

```python
import networkx as nx

def build_kinematic_graph(joints):
    G = nx.DiGraph()
    for j in joints:
        G.add_edge(j.parent, j.child)
    return G

def check_no_cycle(G):
    return nx.is_directed_acyclic_graph(G)
```

---

## 从 Week 1 开始的第一条命令

```bash
mkdir -p packages/core/urdf_validator/rules packages/core/tests/fixtures/{valid,invalid}
touch packages/core/urdf_validator/__init__.py
touch packages/core/urdf_validator/{engine,report,cli}.py
touch packages/core/urdf_validator/rules/{structure,inertia,joint,mesh,collision}.py
touch packages/core/pyproject.toml
```

然后按本文档顺序实现，每实现一个规则就写对应测试，测试通过再写下一个。
