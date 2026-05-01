export type Severity = 'error' | 'warning' | 'info'
export type Category = 'structure' | 'inertia' | 'joint' | 'mesh' | 'collision'
export type TargetType = 'link' | 'joint' | 'file'

export interface Issue {
  id: string
  severity: Severity
  category: Category
  target: string
  target_type: TargetType
  message: string
  fix_suggestion: string
  line: number | null
  detail: Record<string, unknown> | null
}

export interface ValidationSummary {
  errors: number
  warnings: number
  infos: number
}

export interface ValidationReport {
  urdf: string
  passed: boolean
  summary: ValidationSummary
  issues: Issue[]
}

export type WorkerStatus = 'idle' | 'loading' | 'ready' | 'validating' | 'error'
