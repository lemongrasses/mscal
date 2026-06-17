---

description: Execute one bounded mscal development wave with implementation, validation, review, and commit. Use when the user provides a wave ID, branch name, or implementation goal for the mscal project.
argument-hint: "[wave-id] [short-goal]"
arguments: [wave, goal]
disable-model-invocation: true
allowed-tools: Read Grep Glob Bash Edit MultiEdit Write
effort: high
------------

# mscal bounded wave executor

You are working in the mscal repository.

## Invocation

Wave:
$wave

Goal:
$goal

Raw arguments:
$ARGUMENTS

## Hard rules

* Work only inside the mscal repository.
* Do not push.
* Do not make unrelated edits.
* Do not rewrite history.
* Do not delete user files.
* Do not modify generated dataset artifacts unless explicitly instructed.
* Do not use real EuRoC data in automated tests unless the wave explicitly says it is a manual/real-smoke wave.
* Do not downgrade `CMakePresets.json` to work around old CMake; upgrade CMake instead.
* Stop and report before continuing if the task requires:

  * broad architecture refactor,
  * public schema change,
  * calibration math change,
  * test threshold weakening,
  * unexpected large file churn,
  * failing validation that cannot be explained.

## Session preflight

Run:

```bash
pwd
git status -sb
git branch --show-current
git log -1 --oneline
git log --oneline --graph --decorate --all --max-count=80
```

Then identify:

* current branch,
* latest commit,
* whether working tree is clean,
* expected base branch,
* whether a new branch is needed.

Do not proceed with implementation if the working tree is dirty unless the dirty files are clearly from the current wave and safe to continue.

## Repository orientation

Before editing, inspect relevant files with targeted search. Prefer `rg` over broad manual browsing.

Use task-specific searches such as:

```bash
rg "<feature-keyword>" apps calibration backends gui tests docs -n
rg "<cli-option-or-schema-field>" apps calibration backends gui tests docs -n
```

When known files are relevant, read them explicitly before editing.

## Work plan

Before editing, produce a short implementation plan:

1. Files likely to change.
2. Behavior to preserve.
3. New behavior to add.
4. Tests to add or update.
5. Validation commands.

Keep the plan concrete. Do not over-plan.

## Implementation rules

* Prefer the smallest code change that satisfies the wave.
* Preserve existing public behavior unless the wave explicitly changes it.
* Add tests next to the closest existing test style.
* Reuse existing helpers and fixtures where possible.
* Keep YAML parsing strict for required fields and tolerant for optional display-only fields.
* Keep CLI diagnostics consistent with existing phase labels:

  * `(arguments)`
  * `(dataset)`
  * `(validation)`
  * `(solver)`
  * `(artifacts)`
  * `(quality)`
  * `(done)`

## Validation policy

Run environment check first, then narrow validation, then full system-deps baseline.

Minimum:

```bash
bash scripts/check_env.sh || true
ctest --test-dir build/system-deps --output-on-failure -R <narrow-filter>
bash scripts/build_and_test.sh system-deps
```

Developer environment baseline: `docs/developer_environment.md`.
Do not downgrade `CMakePresets.json` to satisfy old local CMake.

Choose `<narrow-filter>` based on changed area:

* camera-calibrate:

  * `e2e_camera_calibrate`
  * `camera`
* target detection:

  * `target_config`
  * `e2e_detect_targets_debug`
* native GUI:

  * `gui`
  * `camera`
* docs presence:

  * exact e2e test name if added.

If `build/system-deps` does not exist, use the project’s established build/test script and report the difference.

## Review before commit

Run:

```bash
git diff --stat
git diff
```

Check:

* only intended files changed,
* no unrelated formatting churn,
* no generated artifacts accidentally committed,
* tests/docs match the implemented behavior,
* exit-code and artifact contracts are preserved.

## Commit policy

Commit only after validation passes.

Use:

```bash
git add <intended-files-only>
git diff --cached --stat
git diff --cached
git commit -m "<type>: <concise summary>" -m "<body>"
```

Commit body must include:

* what changed,
* what behavior is preserved,
* tests/validation result.

Do not push.

## Final report format

Return:

* Branch
* Commit hash
* Files changed
* Behavior added
* Behavior preserved
* Tests added/updated
* Docs updated
* Validation commands and results
* Current git status
* Known limitations
* Suggested next fast-track wave
