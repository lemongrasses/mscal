#!/usr/bin/env python3
"""Semantic regression checks for the mscal agent workflow contract."""

from pathlib import Path
import sys


REPO = Path(__file__).resolve().parents[2]


def read(relative_path, errors):
    path = REPO / relative_path
    if not path.is_file():
        errors.append(f"missing {relative_path}")
        return ""
    return path.read_text(encoding="utf-8")


def require(label, content, needles, errors):
    for needle in needles:
        if needle not in content:
            errors.append(f"{label} missing semantic needle: {needle!r}")


def reject(label, content, needles, errors):
    for needle in needles:
        if needle in content:
            errors.append(f"{label} repeats generic procedure: {needle!r}")


def main():
    errors = []

    protocol_path = "docs/agent_prompts/mscal_wave_protocol.md"
    template_path = "docs/agent_prompts/WAVE_TASK_TEMPLATE.md"
    task_path = "docs/agent_prompts/tasks/M6j6_native_path_picker.md"

    protocol = read(protocol_path, errors)
    template = read(template_path, errors)
    task = read(task_path, errors)
    agents = read("AGENTS.md", errors)
    claude_skill = read(".claude/skills/mscal-wave/SKILL.md", errors)
    cursor_skill = read(".cursor/skills/mscal-wave/SKILL.md", errors)
    claude_command = read(".claude/commands/mscal-wave.md", errors)
    readme = read("docs/agent_prompts/README.md", errors)

    require(
        "canonical protocol",
        protocol,
        [
            "## 1. Contract input",
            "## 5. Wave branch creation",
            "## 9. Focused validation",
            "## 10. Full system baseline",
            "## 12. Exact staging",
            "## 13. Staged-diff review",
            "## 17. Stop conditions",
            "bash scripts/check_env.sh",
            "bash scripts/build_and_test.sh system-deps",
        ],
        errors,
    )

    require(
        "task template",
        template,
        [
            "Wave:",
            "Base branch:",
            "Base commit:",
            "Create branch:",
            "Objective:",
            "Acceptance criteria:",
            "Additional validation:",
            "Commit title:",
            "only details that differ",
        ],
        errors,
    )

    for label, wrapper in (
        ("Claude skill", claude_skill),
        ("Cursor skill", cursor_skill),
    ):
        require(
            label,
            wrapper,
            [
                "AGENTS.md",
                protocol_path,
                "existing file",
                "inline",
                "missing or inconsistent",
            ],
            errors,
        )
        reject(
            label,
            wrapper,
            ["git status -sb", "git diff --cached", "build_and_test.sh"],
            errors,
        )

    require(
        "Claude command",
        claude_command,
        [
            "$ARGUMENTS",
            protocol_path,
            "existing path",
            "task contract",
            "inline",
        ],
        errors,
    )

    require(
        "AGENTS.md",
        agents,
        [
            "Do not push without explicit user approval",
            "Do not make unrelated edits",
            "datasets",
            "`/tmp`",
            "`imgui.ini`",
            "generated GUI",
            "`./~`",
            "unexpected dirty files",
            "public API changes",
            "schema changes",
            "calibration-math changes",
            "Validation is required before commit",
            "unstaged and staged diffs",
            "Stage exact intended files only",
            "unless they were actually performed",
        ],
        errors,
    )

    require(
        "M6j6 task",
        task,
        [
            "native open-file, save-file, and folder dialogs",
            "editable path",
            "Normalize",
            "`~` and `~/...`",
            "`./~`",
            "shared path-picker row",
            "Camera",
            "IMU",
            "Artifact Review",
            "Session",
            "Reports / Export",
            "Use Default",
            "headless",
            "path utility",
            "No calibration-math changes",
            "No CLI behavior changes",
            "No artifact or public schema changes",
            "No broad GUI layout",
        ],
        errors,
    )
    reject(
        "M6j6 task",
        task,
        [
            "Repository preflight",
            "Exact staging",
            "Staged-diff review",
            "Required final report",
            "git status -sb",
            "git diff --cached",
            "git add ",
        ],
        errors,
    )

    invocation = (
        "/mscal-wave "
        "docs/agent_prompts/tasks/M6j6_native_path_picker.md"
    )
    require("agent prompt README", readme, [invocation, "inline"], errors)

    for error in errors:
        print(f"[fail] {error}", file=sys.stderr)
    if errors:
        return 1

    print("[pass] agent workflow contract")
    return 0


if __name__ == "__main__":
    sys.exit(main())
