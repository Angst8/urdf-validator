# URDF Validator

精准 URDF 校验 + 自动修复工具，专为 Isaac Sim / ROS2 / MuJoCo 强化学习工作流设计。
浏览器原生运行（Pyodide + WebWorker），零后端，支持拖拽 `.urdf` / `.zip`，实时 3D 可视化。

## 功能

### 校验（25+ 规则，6 类）
- **Structure**：XML 合法性、必填字段、运动学树连通性
- **Inertia**：质量正负、惯量矩阵正定（PD）、三角不等式、单位合理性、CoM 在 mesh AABB 内
- **Joint**：limit 反转、axis 归一化、type 合法性、缺失 dynamics
- **Mesh**：STL 可解析性、面数过高、凸包性（碰撞用）、visual==collision 检查
- **Collision**：零姿态非相邻 link AABB 相交（防仿真启动爆炸）
- **Material**：未定义引用、缺 color/texture

### 自动修复（8 个 fixer）
- `axis_normalize` — joint 轴向量归一化
- `swap_limits` — 交换反转的 lower/upper
- `inertia_units` — kg·mm² → kg·m² 换算（×1e-6）
- `inject_dynamics` — 给 revolute/prismatic 注入默认 damping/friction
- `inertia_pd` — 特征分解 → 钳负特征值 → 三角不等式重建（5 级安全因子降级 + 各向同性兜底）
- `mass_abs` — 负质量取绝对值
- `inject_materials` — sw2urdf 风格材质库注入（14 种工业材质：钢/铝/塑料/橡胶/碳纤维…）

### 前端
- Pyodide 在 WebWorker 内运行 Python 引擎
- Three.js 渲染运动学树，按问题严重性着色
- 真实 STL mesh 渲染（来自 ZIP 包），应用 URDF 声明的材质颜色
- Monaco Editor 显示 XML，gutter 高亮问题行
- 一键 "✨ 自动修复并下载"

## 快速开始

### 命令行
```bash
cd packages/core
python -m urdf_validator.cli robot.urdf                     # 校验
python -m urdf_validator.cli robot.urdf --fix --output fixed.urdf  # 修复
```

### 浏览器
```bash
cd packages/web
npm install
npm run dev
```
访问 http://localhost:5173 ，拖入 `.urdf` 或包含 mesh 的 `.zip`。

## 项目结构

```
packages/
├── core/                          # Python 校验/修复引擎
│   ├── urdf_validator/
│   │   ├── engine.py             # 解析 + 入口（validate, fix）
│   │   ├── report.py             # Issue + Report 数据模型
│   │   ├── fixer.py              # 8 个修复函数
│   │   ├── materials.py          # 14 种工业材质库
│   │   ├── cli.py                # CLI 入口
│   │   └── rules/                # 6 个规则模块
│   └── tests/                    # 40 个单元测试
└── web/                          # React + Three.js + Monaco
    └── src/
        ├── App.tsx
        ├── components/           # FileUpload / IssueList / Viewer3D / XmlEditor
        └── workers/validator.worker.ts  # Pyodide worker
```

## 测试

```bash
cd packages/core
pytest tests/ -q
# 40 passed
```

## 许可

MIT
