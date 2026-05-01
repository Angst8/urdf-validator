import { useEffect, useRef } from 'react'
import Editor, { type Monaco } from '@monaco-editor/react'
import type { editor } from 'monaco-editor'
import type { Issue } from '../types'

interface Props {
  xml: string | null
  issues: Issue[]
  selected: string | null
}

const SEV_CLASS: Record<string, string> = {
  error:   'xml-gutter-error',
  warning: 'xml-gutter-warning',
  info:    'xml-gutter-info',
}

export default function XmlEditor({ xml, issues, selected }: Props) {
  const editorRef = useRef<editor.IStandaloneCodeEditor | null>(null)
  const monacoRef = useRef<Monaco | null>(null)
  const decorRef  = useRef<editor.IEditorDecorationsCollection | null>(null)

  function applyDecorations() {
    const ed = editorRef.current
    const mo = monacoRef.current
    if (!ed || !mo) return

    const decos: editor.IModelDecoration[] = []
    for (const issue of issues) {
      if (!issue.line) continue
      decos.push({
        id: '',
        ownerId: 0,
        range: new mo.Range(issue.line, 1, issue.line, 1),
        options: {
          isWholeLine: true,
          glyphMarginClassName: SEV_CLASS[issue.severity] ?? '',
          glyphMarginHoverMessage: { value: `**${issue.id}** ${issue.message}` },
          className: issue.severity === 'error' ? 'xml-line-error'
                   : issue.severity === 'warning' ? 'xml-line-warning' : '',
        },
      })
    }

    decorRef.current?.clear()
    decorRef.current = ed.createDecorationsCollection(
      decos.map(d => ({ range: d.range, options: d.options }))
    )
  }

  // Scroll to selected target's line
  useEffect(() => {
    if (!selected || !editorRef.current) return
    const issue = issues.find(i => i.target === selected && i.line)
    if (issue?.line) {
      editorRef.current.revealLineInCenter(issue.line)
    }
  }, [selected, issues])

  // Reapply decorations when issues change
  useEffect(() => {
    applyDecorations()
  }, [issues])

  if (!xml) {
    return (
      <div className="editor-empty">
        <span className="muted">上传文件后在此查看 XML 源码</span>
      </div>
    )
  }

  return (
    <Editor
      height="100%"
      defaultLanguage="xml"
      value={xml}
      theme="vs-dark"
      options={{
        readOnly: true,
        minimap: { enabled: false },
        glyphMargin: true,
        scrollBeyondLastLine: false,
        fontSize: 13,
        lineNumbers: 'on',
        wordWrap: 'on',
      }}
      onMount={(ed, mo) => {
        editorRef.current = ed
        monacoRef.current = mo
        // Register gutter CSS
        mo.editor.defineTheme('urdf-dark', {
          base: 'vs-dark',
          inherit: true,
          rules: [],
          colors: {},
        })
        mo.editor.setTheme('urdf-dark')
        applyDecorations()
      }}
    />
  )
}
