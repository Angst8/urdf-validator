import { useRef, useState } from 'react'
import type { WorkerStatus } from '../types'

interface Props {
  onUrdf: (content: string) => void
  onZip: (urdf: string, meshes: Record<string, string>) => void
  status: WorkerStatus
}

export default function FileUpload({ onUrdf, onZip, status }: Props) {
  const inputRef = useRef<HTMLInputElement>(null)
  const [drag, setDrag] = useState(false)

  async function handleFile(file: File) {
    const name = file.name.toLowerCase()

    if (name.endsWith('.urdf') || name.endsWith('.xml')) {
      const text = await file.text()
      // Detect xacro
      if (text.slice(0, 3000).includes('xacro:')) {
        alert('检测到 xacro 语法。请先运行:\n  xacro file.xacro > robot.urdf\n再上传生成的 .urdf 文件。')
        return
      }
      onUrdf(text)
      return
    }

    if (name.endsWith('.zip')) {
      const { default: JSZip } = await import('jszip')
      const zip = await JSZip.loadAsync(file)
      let urdfContent = ''
      const meshes: Record<string, string> = {}

      for (const [path, entry] of Object.entries(zip.files)) {
        if (entry.dir) continue
        const lower = path.toLowerCase()

        if ((lower.endsWith('.urdf') || lower.endsWith('.xml')) && !urdfContent) {
          urdfContent = await entry.async('string')
          continue
        }
        // Collect mesh files
        if (lower.endsWith('.stl') || lower.endsWith('.dae') || lower.endsWith('.obj')) {
          const bytes = await entry.async('uint8array')
          // Base64-encode for transfer to Pyodide
          const b64 = btoa(String.fromCharCode(...bytes))
          meshes[path] = b64
        }
      }

      if (!urdfContent) {
        alert('ZIP 包中未找到 .urdf 文件')
        return
      }
      onZip(urdfContent, meshes)
      return
    }

    alert('请上传 .urdf 或包含 URDF 的 .zip 文件')
  }

  const busy = status === 'loading' || status === 'validating'

  return (
    <div
      className={`upload-zone${drag ? ' drag-over' : ''}${busy ? ' busy' : ''}`}
      onDragOver={e => { e.preventDefault(); setDrag(true) }}
      onDragLeave={() => setDrag(false)}
      onDrop={e => { e.preventDefault(); setDrag(false); handleFile(e.dataTransfer.files[0]) }}
      onClick={() => !busy && inputRef.current?.click()}
    >
      <input
        ref={inputRef}
        type="file"
        accept=".urdf,.xml,.zip"
        style={{ display: 'none' }}
        onChange={e => e.target.files?.[0] && handleFile(e.target.files[0])}
      />
      {busy ? (
        <><span className="spinner" /><span className="upload-label">处理中…</span></>
      ) : (
        <>
          <span className="upload-icon">📂</span>
          <span className="upload-label">拖入 <strong>.urdf</strong> 或 <strong>.zip</strong> 文件</span>
          <span className="upload-sub">ZIP 包支持 mesh 文件完整检查</span>
        </>
      )}
    </div>
  )
}
