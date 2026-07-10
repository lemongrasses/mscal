# mscal Canonical Wave Protocol

This is the single canonical implement → validate → review → commit workflow
for bounded mscal waves. `AGENTS.md` supplies permanent guardrails; a task
contract supplies only wave-specific requirements.

## 1. Contract input

Load the supplied task contract and require every field from
`WAVE_TASK_TEMPLATE.md`. A field may explicitly say `None`. Stop when required
fields are missing, ambiguous, or mutually inconsistent. Treat the contract as
scope, not as permission to bypass `AGENTS.md`.

## 2. Repository preflight

Before editing, run:

```bash
pwd
git status -sb
git branch --show-current
git log -1 --oneline
git log --oneline --graph --decorate --all --max-count=80
```

Confirm that the working directory is this repository and record the current
branch, current commit, and tree state.

## 3. Base branch and commit verification

Verify that `Base branch` resolves to `Base commit` and that the commit exists.
Do not silently substitute a newer base, an identically named branch at a
different commit, or the current branch. Stop and report any mismatch.

## 4. Dirty-tree handling

If the tree is dirty, identify every changed and untracked path. Continue only
when all changes are clearly part of the current wave and safe to retain.
Otherwise stop and report the unexpected files; do not discard, overwrite, or
absorb them.

## 5. Wave branch creation

Create `Create branch` from the verified base when it does not exist. If it
already exists, verify that its history is consistent with the contract before
using it. Never rewrite or move a branch to make it fit the contract.

## 6. Relevant-code inspection

Use targeted searches, then read the closest implementation, tests, build
registration, and documentation before editing. State a short concrete plan:
likely files, behavior to add and preserve, tests, and validation.

## 7. Scope and non-goal enforcement

Map every planned change to `Objective`, `Required changes`, or `Documentation`.
Treat `Non-goals` as hard boundaries. Stop before expanding into unspecified
architecture, public APIs, schemas, calibration math, threshold changes, or
unrelated cleanup.

## 8. Implementation

Implement the smallest coherent change that satisfies the acceptance criteria.
Reuse established helpers and test patterns. Preserve existing public behavior,
CLI diagnostics, exit codes, artifact contracts, and generated-output rules
unless the contract explicitly changes them.

## 9. Focused validation

Run the contract's `Additional validation` after:

```bash
bash scripts/check_env.sh
```

Use the actual configured test names and run the narrowest relevant tests
first. Stop and explain failures that cannot be resolved within scope.

## 10. Full system baseline

After focused validation passes, run:

```bash
bash scripts/build_and_test.sh system-deps
```

Do not skip or weaken this baseline unless the contract explicitly documents an
approved exception.

## 11. Diff review

Review all unstaged work:

```bash
git status -sb
git diff --stat
git diff
```

Check scope, behavior, tests, docs, generated artifacts, datasets, secrets,
formatting churn, and unexpected files.

## 12. Exact staging

Stage only an explicit list of intended paths:

```bash
git add <path> [<path> ...]
```

Do not use `git add .`, `git add -A`, or another broad staging shortcut.

## 13. Staged-diff review

Review exactly what will be committed:

```bash
git status -sb
git diff --cached --stat
git diff --cached
```

Unstage and correct anything outside the contract. Confirm no intended change
is missing.

## 14. Commit

Commit only after required validation passes and staged review is clean. Use
the contract's `Commit title`. The body must summarize behavior added, behavior
preserved, and validation actually run. Do not amend or bypass hooks.

## 15. No push

Do not push, publish, or open a pull request unless the user explicitly asks.

## 16. Required final report

Report:

- branch and commit hash,
- files added and modified,
- behavior added and preserved,
- tests and documentation added or updated,
- each validation command and observed result,
- current git status,
- known limitations or unperformed validation,
- suggested next bounded wave when useful.

Never imply that unperformed validation succeeded.

## 17. Stop conditions

Stop and report before proceeding when there is a base/branch mismatch,
unexpected dirty work, conflicting or incomplete contract fields, unexpected
large churn, an out-of-scope refactor or public-contract change, unexplained
validation failure, required unavailable dependency, or any need to weaken
tests, rewrite history, delete user work, or bypass repository guardrails.
