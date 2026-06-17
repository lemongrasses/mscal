---
name: mscal-wave
description: Execute one bounded mscal development wave with preflight, scoped implementation, validation, diff review, and commit.
disable-model-invocation: true
---

# mscal wave executor

Use this skill when the user provides a wave ID, branch name, or scoped implementation goal.

## Required workflow

1. Run preflight:
   ```bash
   git status -sb
   git branch --show-current
   git log -1 --oneline
   git log --oneline --graph --decorate --all --max-count=80
Confirm base branch and create the requested wave branch only if the working tree is clean.

Search before editing:

rg "<feature keyword>" apps calibration backends gui tests docs -n
Read the relevant implementation files and closest tests.
Produce a short plan:
files likely to change,
behavior to preserve,
behavior to add,
tests,
validation.
Implement only the scoped task.

Run narrow validation first, then:

bash scripts/build_and_test.sh system-deps

Review:

git diff --stat
git diff
Commit only if validation passes.
Do not push.
Final report

Include:

branch,
commit hash,
files changed,
behavior added,
behavior preserved,
tests added/updated,
docs updated,
validation commands and results,
current git status,
known limitations,
suggested next wave.