import { useState } from 'react'
import type { Issue, Severity } from '../types'

interface Props {
  issues: Issue[]
  selected: string | null
  onSelect: (target: string | null) => void
}

const SEV_ICON: Record<Severity, string> = { error: '✗', warning: '⚠', info: 'ℹ' }
const SEV_ORDER: Record<Severity, number> = { error: 0, warning: 1, info: 2 }

export default function IssueList({ issues, selected, onSelect }: Props) {
  const [filter, setFilter] = useState<Severity | 'all'>('all')

  const shown = issues
    .filter(i => filter === 'all' || i.severity === filter)
    .sort((a, b) => SEV_ORDER[a.severity] - SEV_ORDER[b.severity])

  const counts = {
    error:   issues.filter(i => i.severity === 'error').length,
    warning: issues.filter(i => i.severity === 'warning').length,
    info:    issues.filter(i => i.severity === 'info').length,
  }

  if (issues.length === 0) {
    return (
      <div className="issue-empty">
        <span className="issue-empty-icon">✓</span>
        <p>未发现问题</p>
        <p className="muted">该 URDF 通过所有校验规则</p>
      </div>
    )
  }

  return (
    <div className="issue-list">
      {/* 过滤器 */}
      <div className="issue-filters">
        {(['all', 'error', 'warning', 'info'] as const).map(f => (
          <button
            key={f}
            className={`filter-btn sev-${f}${filter === f ? ' active' : ''}`}
            onClick={() => setFilter(f)}
          >
            {f === 'all'
              ? `全部 (${issues.length})`
              : `${SEV_ICON[f as Severity]} ${f === 'error' ? '错误' : f === 'warning' ? '警告' : '提示'} (${counts[f as Severity]})`}
          </button>
        ))}
        {selected && (
          <button className="filter-btn clear-btn" onClick={() => onSelect(null)}>
            × 清除高亮
          </button>
        )}
      </div>

      {/* 列表 */}
      <div className="issue-items">
        {shown.length === 0 ? (
          <div className="muted" style={{ padding: '16px', textAlign: 'center' }}>
            该级别无问题
          </div>
        ) : (
          shown.map((issue, i) => (
            <IssueCard
              key={i}
              issue={issue}
              highlighted={issue.target === selected}
              onClick={() => onSelect(issue.target === selected ? null : issue.target)}
            />
          ))
        )}
      </div>
    </div>
  )
}

function IssueCard({
  issue, highlighted, onClick,
}: {
  issue: Issue
  highlighted: boolean
  onClick: () => void
}) {
  const [expanded, setExpanded] = useState(false)

  return (
    <div
      className={`issue-card sev-${issue.severity}${highlighted ? ' highlighted' : ''}`}
      onClick={onClick}
    >
      <div className="issue-card-header">
        <span className={`sev-badge sev-${issue.severity}`}>
          {SEV_ICON[issue.severity]}
        </span>
        <span className="issue-id">{issue.id}</span>
        <span className="issue-target">
          {issue.target_type === 'link' ? '🔗' : issue.target_type === 'joint' ? '⚙' : '📄'}
          {' '}{issue.target}
        </span>
        {issue.line && <span className="issue-line">:{issue.line}</span>}
        <button
          className="issue-expand"
          onClick={e => { e.stopPropagation(); setExpanded(v => !v) }}
        >
          {expanded ? '▲' : '▼'}
        </button>
      </div>

      <div className="issue-message">{issue.message}</div>

      {expanded && (
        <div className="issue-detail">
          <div className="fix-label">修复建议</div>
          <div className="fix-text">{issue.fix_suggestion}</div>
          {issue.detail && (
            <pre className="detail-pre">{JSON.stringify(issue.detail, null, 2)}</pre>
          )}
        </div>
      )}
    </div>
  )
}
