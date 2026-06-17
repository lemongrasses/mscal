# mscal Agent Instructions

This repository uses bounded development waves.

## Core workflow

- One wave per branch.
- Do not push unless explicitly instructed.
- Do not make unrelated edits.
- Do not modify real datasets or generated `/tmp` outputs.
- Prefer small, testable changes.
- Stop and report before broad refactors, public schema changes, calibration math changes, or test threshold weakening.

## Required preflight

Before editing:

```bash
git status -sb
git branch --show-current
git log -1 --oneline
Validation

Use narrow tests first, then full system-deps:

bash scripts/check_env.sh || true
bash scripts/build_and_test.sh system-deps
Commit

Commit only after validation passes.
Do not push.