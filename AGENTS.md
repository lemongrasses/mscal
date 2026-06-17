# mscal Agent Instructions

This repository uses bounded development waves.

## Core workflow

- One wave per branch.
- Do not push unless explicitly instructed.
- Do not make unrelated edits.
- Do not modify real datasets or generated `/tmp` outputs.
- Prefer small, testable changes.
- Stop and report before broad refactors, public schema changes, calibration math changes, or test threshold weakening.
- Do not downgrade `CMakePresets.json` to work around old CMake; upgrade CMake instead (see `docs/developer_environment.md`).

## Required preflight

Before editing:

```bash
git status -sb
git branch --show-current
git log -1 --oneline
```

## Validation

Run environment check first, then narrow tests, then full system-deps baseline:

```bash
bash scripts/check_env.sh || true
ctest --test-dir build/system-deps --output-on-failure -R <narrow-filter>
bash scripts/build_and_test.sh system-deps
```

Developer environment baseline: [`docs/developer_environment.md`](docs/developer_environment.md).

## Commit

Commit only after validation passes.
Do not push.
