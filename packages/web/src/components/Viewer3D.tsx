import { useEffect, useRef } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import type { Issue } from '../types'

interface Props {
  urdfXml: string | null
  meshes: Record<string, string>   // base64-encoded files from ZIP
  issues: Issue[]
  selected: string | null
  onSelect: (target: string | null) => void
}

interface LinkNode {
  name: string
  mesh: THREE.Mesh
  worldPos: THREE.Vector3
}

function rpy2matrix(r: number, p: number, y: number): THREE.Matrix4 {
  const m = new THREE.Matrix4()
  m.makeRotationFromEuler(new THREE.Euler(r, p, y, 'XYZ'))
  return m
}

function parseVec3(s: string | null, def = [0, 0, 0]): [number, number, number] {
  if (!s) return def as [number, number, number]
  const parts = s.trim().split(/\s+/).map(Number)
  return [parts[0] ?? 0, parts[1] ?? 0, parts[2] ?? 0]
}

/** Resolve a URDF package:// path to a key in the meshes dict. */
function resolveKey(filename: string, meshes: Record<string, string>): string | null {
  const m = filename.match(/^package:\/\/[^/]+\/(.*)/)
  const rel = m ? m[1] : filename
  if (rel in meshes) return rel
  for (const key of Object.keys(meshes)) {
    if (key.endsWith(rel) || key.endsWith(rel.replace(/\//g, '\\'))) return key
  }
  return null
}

/** Decode base64 → ArrayBuffer → STL BufferGeometry. Returns null on failure. */
function loadStlGeometry(b64: string): THREE.BufferGeometry | null {
  try {
    const bin = atob(b64)
    const buf = new Uint8Array(bin.length)
    for (let i = 0; i < bin.length; i++) buf[i] = bin.charCodeAt(i)
    return new STLLoader().parse(buf.buffer)
  } catch {
    return null
  }
}

function buildScene(
  urdfXml: string,
  meshes: Record<string, string>,
  issues: Issue[],
  selected: string | null,
): { scene: THREE.Scene; nodes: LinkNode[]; dispose: () => void } {
  const scene = new THREE.Scene()
  scene.background = new THREE.Color(0x1a1a2e)

  scene.add(new THREE.AmbientLight(0xffffff, 0.6))
  const dir = new THREE.DirectionalLight(0xffffff, 0.8)
  dir.position.set(5, 10, 5)
  scene.add(dir)
  scene.add(new THREE.GridHelper(4, 20, 0x333355, 0x222244))

  const parser = new DOMParser()
  const doc = parser.parseFromString(urdfXml, 'text/xml')

  // Severity per link (worst wins)
  const SEV_RANK: Record<string, number> = { error: 3, warning: 2, info: 1 }
  const severityMap: Record<string, string> = {}
  for (const issue of issues) {
    const cur = SEV_RANK[severityMap[issue.target] ?? ''] ?? 0
    if ((SEV_RANK[issue.severity] ?? 0) > cur) severityMap[issue.target] = issue.severity
  }

  const linkElements = Array.from(doc.querySelectorAll('link'))
  const jointElements = Array.from(doc.querySelectorAll('joint'))

  // 材质表（sw2urdf 风格）：顶层 <material name><color rgba=.../></material>
  const materialColors: Record<string, number> = {}
  const materialOpacity: Record<string, number> = {}
  for (const matEl of Array.from(doc.querySelectorAll('robot > material'))) {
    const mname = matEl.getAttribute('name') ?? ''
    const colorEl = matEl.querySelector('color')
    const rgba = colorEl?.getAttribute('rgba')
    if (!mname || !rgba) continue
    const parts = rgba.trim().split(/\s+/).map(Number)
    const [r, g, b, a = 1] = parts
    materialColors[mname] = (Math.round(r * 255) << 16) | (Math.round(g * 255) << 8) | Math.round(b * 255)
    materialOpacity[mname] = a
  }

  // Forward kinematics at zero pose
  const childSet = new Set(
    jointElements.map(j => j.querySelector('child')?.getAttribute('link') ?? '')
  )
  const rootName = linkElements.find(l => !childSet.has(l.getAttribute('name') ?? ''))
    ?.getAttribute('name') ?? ''

  const linkPoses: Record<string, THREE.Matrix4> = {}
  for (const l of linkElements) linkPoses[l.getAttribute('name') ?? ''] = new THREE.Matrix4()

  const processed = new Set([rootName])
  const queue = [rootName]
  while (queue.length) {
    const parent = queue.shift()!
    for (const joint of jointElements) {
      if (joint.querySelector('parent')?.getAttribute('link') !== parent) continue
      const child = joint.querySelector('child')?.getAttribute('link') ?? ''
      if (processed.has(child)) continue
      processed.add(child)
      queue.push(child)
      const origin = joint.querySelector('origin')
      const xyz = parseVec3(origin?.getAttribute('xyz') ?? null)
      const rpy = parseVec3(origin?.getAttribute('rpy') ?? null)
      const local = new THREE.Matrix4()
        .makeTranslation(xyz[0], xyz[1], xyz[2])
        .multiply(rpy2matrix(rpy[0], rpy[1], rpy[2]))
      linkPoses[child] = new THREE.Matrix4().multiplyMatrices(linkPoses[parent] ?? new THREE.Matrix4(), local)
    }
  }

  const nodes: LinkNode[] = []
  const fallbackGeo = new THREE.SphereGeometry(0.03, 10, 10)
  const disposables: THREE.BufferGeometry[] = [fallbackGeo]

  const hasMeshes = Object.keys(meshes).length > 0

  for (const linkEl of linkElements) {
    const name = linkEl.getAttribute('name') ?? ''
    const sev = severityMap[name]
    const isSelected = name === selected

    // 材质：visual > material name → 顶层定义
    const visualMatName = linkEl.querySelector('visual material')?.getAttribute('name') ?? ''
    const matColor = materialColors[visualMatName]
    const matOpacity = materialOpacity[visualMatName]

    // 严重性优先于材质（让用户能立刻看到问题）；无问题时用材质色
    const color = sev === 'error' ? 0xf44336
                : sev === 'warning' ? 0xff9800
                : sev === 'info' ? 0x2196f3
                : matColor !== undefined ? matColor
                : 0x4caf50

    const pose = linkPoses[name] ?? new THREE.Matrix4()
    const worldPos = new THREE.Vector3().setFromMatrixPosition(pose)

    // Try visual STL mesh first when meshes are available
    let geo: THREE.BufferGeometry | null = null
    let meshOriginMatrix = new THREE.Matrix4()

    if (hasMeshes) {
      const visualEl = linkEl.querySelector('visual')
      const meshEl = visualEl?.querySelector('geometry mesh') ?? null
      const filename = meshEl?.getAttribute('filename') ?? ''
      if (filename.toLowerCase().endsWith('.stl')) {
        const key = resolveKey(filename, meshes)
        if (key) {
          geo = loadStlGeometry(meshes[key])
          if (geo) {
            disposables.push(geo)
            // Apply visual origin offset
            const vOrigin = visualEl?.querySelector('origin')
            const vXyz = parseVec3(vOrigin?.getAttribute('xyz') ?? null)
            const vRpy = parseVec3(vOrigin?.getAttribute('rpy') ?? null)
            meshOriginMatrix = new THREE.Matrix4()
              .makeTranslation(vXyz[0], vXyz[1], vXyz[2])
              .multiply(rpy2matrix(vRpy[0], vRpy[1], vRpy[2]))
          }
        }
      }
    }

    // 没有 issue 时用材质 alpha；有 issue 时强制半透明便于看到背后结构
    const baseOpacity = sev ? (geo ? 0.75 : 1.0)
                            : (matOpacity ?? (geo ? 0.9 : 1.0))
    const mat = new THREE.MeshPhongMaterial({
      color,
      transparent: baseOpacity < 1.0,
      opacity: baseOpacity,
      emissive: isSelected ? 0xffffff : 0x000000,
      emissiveIntensity: isSelected ? 0.3 : 0,
    })

    const obj = new THREE.Mesh(geo ?? fallbackGeo, mat)
    if (geo) {
      // Full pose = link world pose × visual origin
      const fullMatrix = new THREE.Matrix4().multiplyMatrices(pose, meshOriginMatrix)
      obj.applyMatrix4(fullMatrix)
    } else {
      obj.position.copy(worldPos)
    }
    obj.userData = { linkName: name }
    scene.add(obj)
    nodes.push({ name, mesh: obj, worldPos: worldPos.clone() })

    // Always render a small joint-origin sphere for click target
    if (geo) {
      const dot = new THREE.Mesh(
        fallbackGeo,
        new THREE.MeshPhongMaterial({ color, opacity: 0.9, transparent: true }),
      )
      dot.position.copy(worldPos)
      dot.userData = { linkName: name }
      scene.add(dot)
      nodes.push({ name, mesh: dot, worldPos: worldPos.clone() })
    }
  }

  // Joint connection lines
  const lineMat = new THREE.LineBasicMaterial({ color: 0x4466aa })
  for (const joint of jointElements) {
    const pName = joint.querySelector('parent')?.getAttribute('link') ?? ''
    const cName = joint.querySelector('child')?.getAttribute('link') ?? ''
    // Use first node entry per link name
    const pPos = nodes.find(n => n.name === pName)?.worldPos
    const cPos = nodes.find(n => n.name === cName)?.worldPos
    if (!pPos || !cPos) continue
    const lineGeo = new THREE.BufferGeometry().setFromPoints([pPos, cPos])
    disposables.push(lineGeo)
    scene.add(new THREE.Line(lineGeo, lineMat))
  }

  return {
    scene,
    nodes,
    dispose: () => {
      for (const g of disposables) g.dispose()
      lineMat.dispose()
      for (const n of nodes) (n.mesh.material as THREE.Material).dispose()
    },
  }
}

export default function Viewer3D({ urdfXml, meshes, issues, selected, onSelect }: Props) {
  const mountRef = useRef<HTMLDivElement>(null)

  useEffect(() => {
    const el = mountRef.current
    if (!el || !urdfXml) return

    const renderer = new THREE.WebGLRenderer({ antialias: true })
    renderer.setPixelRatio(window.devicePixelRatio)
    renderer.setSize(el.clientWidth, el.clientHeight)
    el.appendChild(renderer.domElement)

    const camera = new THREE.PerspectiveCamera(45, el.clientWidth / el.clientHeight, 0.001, 200)
    camera.position.set(1.2, 1.2, 1.2)
    camera.lookAt(0, 0, 0)

    const controls = new OrbitControls(camera, renderer.domElement)
    controls.enableDamping = true

    const { scene, nodes, dispose } = buildScene(urdfXml, meshes, issues, selected)

    let animId = 0
    const animate = () => {
      animId = requestAnimationFrame(animate)
      controls.update()
      renderer.render(scene, camera)
    }
    animate()

    const raycaster = new THREE.Raycaster()
    const mouse = new THREE.Vector2()
    const handleClick = (e: MouseEvent) => {
      const rect = el.getBoundingClientRect()
      mouse.x = ((e.clientX - rect.left) / rect.width) * 2 - 1
      mouse.y = -((e.clientY - rect.top) / rect.height) * 2 + 1
      raycaster.setFromCamera(mouse, camera)
      const hits = raycaster.intersectObjects(nodes.map(n => n.mesh))
      if (hits.length) {
        const name: string = hits[0].object.userData.linkName
        onSelect(name === selected ? null : name)
      }
    }
    renderer.domElement.addEventListener('click', handleClick)

    const handleResize = () => {
      camera.aspect = el.clientWidth / el.clientHeight
      camera.updateProjectionMatrix()
      renderer.setSize(el.clientWidth, el.clientHeight)
    }
    window.addEventListener('resize', handleResize)

    return () => {
      cancelAnimationFrame(animId)
      controls.dispose()
      dispose()
      renderer.dispose()
      renderer.domElement.removeEventListener('click', handleClick)
      window.removeEventListener('resize', handleResize)
      if (el.contains(renderer.domElement)) el.removeChild(renderer.domElement)
    }
  }, [urdfXml, meshes, issues, selected])

  if (!urdfXml) {
    return (
      <div className="viewer-empty">
        <span className="viewer-empty-icon">🤖</span>
        <p>上传 URDF 后在此查看运动学树</p>
      </div>
    )
  }

  return <div ref={mountRef} className="viewer-3d" />
}
