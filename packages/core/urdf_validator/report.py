from __future__ import annotations

import json
from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Literal, Optional

Severity = Literal["error", "warning", "info"]
Category = Literal["structure", "inertia", "joint", "mesh", "collision"]
TargetType = Literal["link", "joint", "file"]

_SEVERITY_RANK = {"error": 0, "warning": 1, "info": 2}
_SEVERITY_EMOJI = {"error": "✗", "warning": "⚠", "info": "ℹ"}


@dataclass
class Issue:
    id: str                        # e.g. "INERTIA-004"
    severity: Severity
    category: Category
    target: str                    # link / joint 名字，或 "file"
    target_type: TargetType
    message: str
    fix_suggestion: str
    line: Optional[int] = None     # XML 行号（能拿到就拿）
    detail: Optional[Dict[str, Any]] = field(default=None)

    @property
    def rank(self) -> int:
        return _SEVERITY_RANK[self.severity]

    def __lt__(self, other: "Issue") -> bool:
        return (self.rank, self.id) < (other.rank, other.id)


# ── 报告生成 ──────────────────────────────────────────────────────────────

class Report:
    def __init__(self, issues: List[Issue], urdf_path: str = ""):
        self.issues = sorted(issues)
        self.urdf_path = urdf_path

    @property
    def errors(self) -> List[Issue]:
        return [i for i in self.issues if i.severity == "error"]

    @property
    def warnings(self) -> List[Issue]:
        return [i for i in self.issues if i.severity == "warning"]

    @property
    def infos(self) -> List[Issue]:
        return [i for i in self.issues if i.severity == "info"]

    @property
    def passed(self) -> bool:
        return len(self.errors) == 0

    # ── 输出格式 ──────────────────────────────────────────────────────────

    def to_json(self, indent: int = 2) -> str:
        data = {
            "urdf": self.urdf_path,
            "passed": self.passed,
            "summary": {
                "errors": len(self.errors),
                "warnings": len(self.warnings),
                "infos": len(self.infos),
            },
            "issues": [asdict(i) for i in self.issues],
        }
        return json.dumps(data, indent=indent, ensure_ascii=False)

    def to_markdown(self) -> str:
        lines = [
            f"# URDF Validation Report",
            f"",
            f"**File:** `{self.urdf_path or '(unknown)'}`  ",
            f"**Result:** {'✓ PASSED' if self.passed else '✗ FAILED'}  ",
            f"**Summary:** {len(self.errors)} errors · {len(self.warnings)} warnings · {len(self.infos)} info",
            f"",
        ]
        if not self.issues:
            lines.append("No issues found.")
            return "\n".join(lines)

        for sev in ("error", "warning", "info"):
            group = [i for i in self.issues if i.severity == sev]
            if not group:
                continue
            label = {"error": "Errors", "warning": "Warnings", "info": "Info"}[sev]
            lines.append(f"## {label} ({len(group)})")
            lines.append("")
            for iss in group:
                emoji = _SEVERITY_EMOJI[sev]
                loc = f" *(line {iss.line})*" if iss.line else ""
                lines.append(f"### {emoji} `{iss.id}` — {iss.target}{loc}")
                lines.append(f"{iss.message}")
                lines.append(f"> **Fix:** {iss.fix_suggestion}")
                if iss.detail:
                    lines.append(f"> **Detail:** `{iss.detail}`")
                lines.append("")

        return "\n".join(lines)

    def to_text(self) -> str:
        if not self.issues:
            return "✓ No issues found."
        lines = [
            f"{'PASSED' if self.passed else 'FAILED'} — "
            f"{len(self.errors)}E {len(self.warnings)}W {len(self.infos)}I",
            "",
        ]
        for iss in self.issues:
            emoji = _SEVERITY_EMOJI[iss.severity]
            loc = f":{iss.line}" if iss.line else ""
            lines.append(
                f"  {emoji} [{iss.id}] {iss.target}{loc} — {iss.message}"
            )
            lines.append(f"       Fix: {iss.fix_suggestion}")
        return "\n".join(lines)
