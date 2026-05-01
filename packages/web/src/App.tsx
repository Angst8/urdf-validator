import { useEffect, useRef, useState } from 'react'
import type { ValidationReport, WorkerStatus } from './types'
import FileUpload from './components/FileUpload'
import IssueList from './components/IssueList'
import Viewer3D from './components/Viewer3D'
import XmlEditor from './components/XmlEditor'

export default function App() {
  const workerRef = useRef<Worker | null>(null)
  const [status, setStatus]   = useState<WorkerStatus>('idle')
  const [progress, setProgress] = useState('')
  const [report, setReport]   = useState<ValidationReport | null>(null)
  const [xml, setXml]         = useState<string | null>(null)
  const [meshes, setMeshes]   = useState<Record<string, string>>({})
  const [selected, setSelected] = useState<string | null>(null)
  const [fixLog, setFixLog]   = useState<[string, string[]][] | null>(null)

  useEffect(() => {
    const worker = new Worker(
      new URL('./workers/validator.worker.ts', import.meta.url),
      { type: 'module' }
    )
    workerRef.current = worker
    setStatus('loading')

    worker.onmessage = (e) => {
      const msg = e.data
      if (msg.type === 'ready') {
        setStatus('ready')
        setProgress('')
      } else if (msg.type === 'progress') {
        setProgress(msg.message)
      } else if (msg.type === 'result') {
        setReport(msg.data as ValidationReport)
        setStatus('ready')
        setProgress('')
      } else if (msg.type === 'fixed') {
        setXml(msg.urdf)
        setReport(msg.report as ValidationReport)
        setFixLog(msg.log as [string, string[]][])
        setStatus('ready')
        setProgress('')
        const blob = new Blob([msg.urdf], { type: 'application/xml' })
        const url = URL.createObjectURL(blob)
        const a = document.createElement('a')
        a.href = url
        a.download = 'fixed.urdf'
        a.click()
        URL.revokeObjectURL(url)
      } else if (msg.type === 'error') {
        console.error('Worker error:', msg.message)
        setProgress(`错误: ${msg.message}`)
        setStatus('error')
      }
    }

    worker.postMessage({ type: 'init' })
    return () => worker.terminate()
  }, [])

  function handleUrdf(content: string) {
    setXml(content)
    setMeshes({})
    setReport(null)
    setSelected(null)
    setStatus('validating')
    workerRef.current?.postMessage({ type: 'validate', urdf: content })
  }

  function handleZip(urdf: string, zipMeshes: Record<string, string>) {
    setXml(urdf)
    setMeshes(zipMeshes)
    setReport(null)
    setSelected(null)
    setFixLog(null)
    setStatus('validating')
    workerRef.current?.postMessage({ type: 'validate', urdf, meshes: zipMeshes })
  }

  function handleFix() {
    if (!xml || !workerRef.current) return
    setStatus('validating')
    setProgress('自动修复中…')
    workerRef.current.postMessage({ type: 'fix', urdf: xml, meshes })
  }

  const issues = report?.issues ?? []

  return (
    <div className="app">
      {/* Header */}
      <header className="app-header">
        <div className="header-left">
          <span className="header-logo">⚙</span>
          <span className="header-title">URDF Validator</span>
          <span className="header-sub">Isaac Sim / ROS2 校验工具</span>
        </div>
        <div className="header-right">
          {status === 'loading' && (
            <span className="status-badge loading">
              <span className="spinner" /> {progress || '加载 Pyodide…'}
            </span>
          )}
          {status === 'validating' && (
            <span className="status-badge validating">
              <span className="spinner" /> 校验中…
            </span>
          )}
          {status === 'ready' && report && (
            <span className={`status-badge ${report.passed ? 'passed' : 'failed'}`}>
              {report.passed ? '✓ 通过' : `✗ ${report.summary.errors} 错误`}
            </span>
          )}
          {status === 'error' && (
            <span className="status-badge error-badge">⚠ 引擎错误</span>
          )}
        </div>
      </header>

      {/* Upload bar */}
      <div className="upload-bar">
        <FileUpload onUrdf={handleUrdf} onZip={handleZip} status={status} />
        {report && (
          <div className="summary-pills">
            <span className="pill pill-error">{report.summary.errors} 错误</span>
            <span className="pill pill-warning">{report.summary.warnings} 警告</span>
            <span className="pill pill-info">{report.summary.infos} 提示</span>
            {xml && status === 'ready' && (
              <button className="fix-btn" onClick={handleFix} title="自动修复（axis 归一化 / 单位 / 惯量重建 / 材质注入）并下载">
                ✨ 自动修复并下载
              </button>
            )}
          </div>
        )}
        {fixLog && fixLog.length > 0 && (
          <div className="fix-log">
            <strong>已应用 {fixLog.length} 类修复：</strong>{' '}
            {fixLog.map(([name, msgs]) => `${name} (${msgs.length})`).join(' · ')}
          </div>
        )}
      </div>

      {/* 3-column workspace */}
      <div className="workspace">
        {/* Left: issue list */}
        <aside className="col-issues">
          <div className="col-header">问题列表</div>
          <div className="col-body">
            <IssueList issues={issues} selected={selected} onSelect={setSelected} />
          </div>
        </aside>

        {/* Center: 3D viewer */}
        <main className="col-viewer">
          <div className="col-header">运动学树</div>
          <div className="col-body viewer-body">
            <Viewer3D
              urdfXml={xml}
              meshes={meshes}
              issues={issues}
              selected={selected}
              onSelect={setSelected}
            />
          </div>
        </main>

        {/* Right: XML editor */}
        <aside className="col-editor">
          <div className="col-header">XML 源码</div>
          <div className="col-body editor-body">
            <XmlEditor xml={xml} issues={issues} selected={selected} />
          </div>
        </aside>
      </div>
    </div>
  )
}
