"""命令行入口：urdf-validator robot.urdf [--format json|markdown|text] [--fail-on error|warning]"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .engine import fix as fix_urdf, validate


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="urdf-validator",
        description="Accurate URDF validation for Isaac Sim / MuJoCo RL workflows.",
    )
    parser.add_argument("urdf", type=Path, help="URDF 文件路径（.urdf 或 .xml）")
    parser.add_argument(
        "--format", choices=["text", "json", "markdown"], default="text",
        help="输出格式（默认 text）",
    )
    parser.add_argument(
        "--fail-on", choices=["error", "warning"], default="error",
        dest="fail_on",
        help="当存在指定级别问题时以非零退出码退出（默认 error）",
    )
    parser.add_argument(
        "--fix", action="store_true",
        help="自动修复可修复的问题（axis 归一化 / 单位 / 惯量重建 / 材质注入 等）",
    )
    parser.add_argument(
        "--output", "-o", type=Path, default=None,
        help="--fix 时把修复后的 URDF 写到此路径（默认覆盖输入文件）",
    )
    args = parser.parse_args()

    if not args.urdf.exists():
        print(f"错误：文件不存在：{args.urdf}", file=sys.stderr)
        sys.exit(2)

    urdf_content = args.urdf.read_text(encoding="utf-8")

    # 检测 xacro
    if "xacro" in urdf_content[:2000]:
        print(
            "错误：检测到 xacro 语法。请先运行：\n"
            f"  xacro {args.urdf} > robot.urdf\n"
            "然后再校验生成的 .urdf 文件。",
            file=sys.stderr,
        )
        sys.exit(2)

    # 强制 stdout 用 utf-8，避免 Windows GBK 终端编码错误
    import io
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")

    if args.fix:
        fixed_xml, report, log = fix_urdf(urdf_content, urdf_path=str(args.urdf))
        out_path = args.output or args.urdf
        out_path.write_text(fixed_xml, encoding="utf-8")
        print(f"✓ 已写入修复后 URDF: {out_path}")
        print(f"  应用的修复 ({len(log)}):")
        for fix_name, msgs in log:
            print(f"  • {fix_name}:")
            for msg in msgs:
                print(f"      - {msg}")
        print()
    else:
        report = validate(urdf_content, urdf_path=str(args.urdf))

    if args.format == "json":
        print(report.to_json())
    elif args.format == "markdown":
        print(report.to_markdown())
    else:
        print(report.to_text())

    # 退出码
    should_fail = (
        (args.fail_on == "error" and len(report.errors) > 0)
        or (args.fail_on == "warning" and (len(report.errors) + len(report.warnings)) > 0)
    )
    sys.exit(1 if should_fail else 0)


if __name__ == "__main__":
    main()
