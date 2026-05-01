/**
 * Pyodide Web Worker — 加载 Python 校验引擎，接受 validate 消息。
 *
 * 通信协议：
 *   Main → Worker :  { type:'init' }
 *                    { type:'validate', urdf:string, meshes?:Record<string,string> }
 *   Worker → Main :  { type:'ready' }
 *                    { type:'progress', message:string }
 *                    { type:'result', data:ValidationReport }
 *                    { type:'error', message:string }
 */

// Vite 在编译时把这些 Python 源码内联为字符串常量
import reportSrc     from '@py/report.py?raw'
import engineSrc     from '@py/engine.py?raw'
import initSrc       from '@py/__init__.py?raw'
import structureSrc  from '@py/rules/structure.py?raw'
import inertiaSrc    from '@py/rules/inertia.py?raw'
import jointSrc      from '@py/rules/joint.py?raw'
import meshSrc       from '@py/rules/mesh.py?raw'
import collisionSrc  from '@py/rules/collision.py?raw'
import materialRuleSrc from '@py/rules/material.py?raw'
import rulesInitSrc  from '@py/rules/__init__.py?raw'
import fixerSrc      from '@py/fixer.py?raw'
import materialsSrc  from '@py/materials.py?raw'

// ── 类型 ─────────────────────────────────────────────────────────────────

type InMsg =
  | { type: 'init' }
  | { type: 'validate'; urdf: string; meshes?: Record<string, string> }
  | { type: 'fix'; urdf: string; meshes?: Record<string, string> }

type OutMsg =
  | { type: 'ready' }
  | { type: 'progress'; message: string }
  | { type: 'result'; data: unknown }
  | { type: 'fixed'; urdf: string; report: unknown; log: [string, string[]][] }
  | { type: 'error'; message: string }

const post = (msg: OutMsg) => self.postMessage(msg)

// ── Pyodide 初始化 ────────────────────────────────────────────────────────

let pyodide: any = null

async function initPyodide() {
  post({ type: 'progress', message: 'Loading Pyodide runtime (first load ~10s)…' })

  // 从 CDN 加载 Pyodide（vite-ignore 防止 Vite 试图 bundle CDN URL）
  const { loadPyodide } = await import(
    /* @vite-ignore */
    'https://cdn.jsdelivr.net/pyodide/v0.25.0/full/pyodide.mjs'
  )
  pyodide = await loadPyodide({
    indexURL: 'https://cdn.jsdelivr.net/pyodide/v0.25.0/full/',
  })

  post({ type: 'progress', message: 'Installing numpy & networkx…' })
  await pyodide.loadPackage(['numpy', 'networkx'])

  post({ type: 'progress', message: 'Loading validator engine…' })

  // 写 Python 源码到 Pyodide 虚拟文件系统
  pyodide.FS.mkdirTree('/urdf_validator/rules')

  const vfs: [string, string][] = [
    ['/urdf_validator/__init__.py',       initSrc],
    ['/urdf_validator/report.py',         reportSrc],
    ['/urdf_validator/engine.py',         engineSrc],
    ['/urdf_validator/rules/__init__.py', rulesInitSrc],
    ['/urdf_validator/rules/structure.py',structureSrc],
    ['/urdf_validator/rules/inertia.py',  inertiaSrc],
    ['/urdf_validator/rules/joint.py',    jointSrc],
    ['/urdf_validator/rules/mesh.py',     meshSrc],
    ['/urdf_validator/rules/collision.py',collisionSrc],
    ['/urdf_validator/rules/material.py', materialRuleSrc],
    ['/urdf_validator/fixer.py',          fixerSrc],
    ['/urdf_validator/materials.py',      materialsSrc],
  ]
  for (const [path, src] of vfs) {
    pyodide.FS.writeFile(path, src)
  }

  // 注册根路径，导入 urdf_validator
  pyodide.runPython(`
import sys
sys.path.insert(0, '/')
from urdf_validator.engine import validate as _validate, fix as _fix
`)

  post({ type: 'ready' })
}

// ── 消息处理 ─────────────────────────────────────────────────────────────

self.onmessage = async (e: MessageEvent<InMsg>) => {
  const msg = e.data

  if (msg.type === 'init') {
    try {
      await initPyodide()
    } catch (err: any) {
      post({ type: 'error', message: `Pyodide init failed: ${err.message ?? err}` })
    }
    return
  }

  if (msg.type === 'validate') {
    if (!pyodide) {
      post({ type: 'error', message: 'Pyodide not ready' })
      return
    }
    try {
      // 传 URDF 字符串
      pyodide.globals.set('_urdf_content', msg.urdf)

      // 处理 meshes（base64 → Python bytes）
      if (msg.meshes && Object.keys(msg.meshes).length > 0) {
        pyodide.globals.set('_meshes_b64', pyodide.toPy(msg.meshes))
        pyodide.runPython(`
import base64
_meshes_py = {k: base64.b64decode(v) for k, v in _meshes_b64.items()}
`)
      } else {
        pyodide.runPython('_meshes_py = None')
      }

      const json: string = pyodide.runPython(
        `_validate(_urdf_content, meshes=_meshes_py).to_json()`
      )
      post({ type: 'result', data: JSON.parse(json) })
    } catch (err: any) {
      post({ type: 'error', message: err.message ?? String(err) })
    }
    return
  }

  if (msg.type === 'fix') {
    if (!pyodide) {
      post({ type: 'error', message: 'Pyodide not ready' })
      return
    }
    try {
      pyodide.globals.set('_urdf_content', msg.urdf)
      if (msg.meshes && Object.keys(msg.meshes).length > 0) {
        pyodide.globals.set('_meshes_b64', pyodide.toPy(msg.meshes))
        pyodide.runPython(`
import base64
_meshes_py = {k: base64.b64decode(v) for k, v in _meshes_b64.items()}
`)
      } else {
        pyodide.runPython('_meshes_py = None')
      }
      pyodide.runPython(`
_fixed_xml, _new_report, _log = _fix(_urdf_content, meshes=_meshes_py)
import json as _json
_payload = _json.dumps({
    'urdf': _fixed_xml,
    'report': _json.loads(_new_report.to_json()),
    'log': [[name, msgs] for name, msgs in _log],
})
`)
      const payload = JSON.parse(pyodide.globals.get('_payload'))
      post({ type: 'fixed', urdf: payload.urdf, report: payload.report, log: payload.log })
    } catch (err: any) {
      post({ type: 'error', message: err.message ?? String(err) })
    }
  }
}
