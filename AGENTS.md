# mscal Agent Instructions

These are permanent repository-wide guardrails. Bounded wave execution is
defined once in
[`docs/agent_prompts/mscal_wave_protocol.md`](docs/agent_prompts/mscal_wave_protocol.md).

## Repository guardrails

- Work only inside this repository and keep each change narrowly scoped.
- Do not push without explicit user approval.
- Do not make unrelated edits or rewrite history.
- Do not commit datasets, generated `/tmp` outputs, `imgui.ini`, generated GUI
  outputs, or a literal repo-local `./~` path.
- Stop and report unexpected dirty files or unexpected large file churn.
- Stop before broad refactors, public API changes, schema changes, or
  calibration-math changes unless the task contract explicitly scopes them.
- Do not weaken test thresholds or downgrade `CMakePresets.json` to work around
  an old local CMake; follow `docs/developer_environment.md`.

## Validation and commit integrity

- Validation is required before commit.
- Review both unstaged and staged diffs.
- Stage exact intended files only; never use broad staging to absorb unrelated
  work.
- Commit only when required validation passes and the staged diff matches the
  task scope.
- Never claim that tests, builds, smoke checks, hardware checks, or visual
  validation passed unless they were actually performed and their result was
  observed.
