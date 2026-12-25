# mscal Agent Instructions (vNext)

Permanent repository-wide guardrails for the vNext codebase. What the program should become, and
the owner's rules for the GUI: [`docs/direction.md`](docs/direction.md), read it first. Architecture overview:
[`docs/architecture.md`](docs/architecture.md). The pre-vNext code lives at tag
`legacy/m8h-final` (see [`docs/legacy.md`](docs/legacy.md)).

## Repository guardrails

- Work only inside this repository and keep each change scoped to one stage or feature.
- Do not push without explicit user approval.
- Do not make unrelated edits or rewrite history.
- Never commit datasets, dataset excerpts under a non-commercial license, generated
  workspaces, build outputs, `imgui.ini`, machine-local paths, or `scripts/dev.local.sh`.
  Real data is referenced through `MSCAL_DATASETS` (see `docs/datasets.md`).
- Stop and report unexpected dirty files or unexpected large file churn.
- Stop and ask before: changing a confirmed requirement, a major architecture change,
  or anything that operates real hardware.
- Do not weaken test thresholds to make a test pass. Numeric limits in dataset tests are
  regression guards, labelled as such, not product acceptance tolerances.

## Architecture rules

- Layering: `core -> model -> store -> data/targets -> devices -> algorithms -> engine -> apps`.
  Lower layers never include higher ones.
- Hardware stays behind the gates in `src/devices` (build option, the owner's machine-level policy file,
  no configuration interface); never write the policy file, enumerate or open devices without the
  owner's authorisation; tests use replay and mock devices only.
- No GUI framework (Qt, ImGui, GLFW) below `apps/gui`. OpenCV/third-party types stay out of
  `model`, `store` and `engine` public headers.
- Persisted records are versioned JSON (`schema` field). A schema change bumps the version
  and adds read support or a migration for the previous version.
- Runs are immutable once sealed; Validations are immutable; Active changes only through
  appended adoption events. Never add code that edits sealed records.
- GUI and CLI call the same engine services; the GUI never shells out to the CLI.

## Validation and commit integrity

- How much is tested follows what the work is for (owner, 2026-12-25: research, development
  and trials fail by nature; the whole suite is for what proved good and is to be included):
  - On a trial or research branch: build and run the tests of what you changed before a
    commit. No whole suite.
  - Before work lands on `next` or `main`: build and run the whole suite
    (`scripts/dev.sh build && scripts/dev.sh test`) once, on the tip of the series that lands,
    not once for each commit. The tip's message says which tree was run.
  - The full local CI (`scripts/ci_local.sh`) runs before `main` moves or a release candidate
    is cut, not after every landing.
  - A commit that changes only documents needs no build and no test run, and its message says
    that none was run. Documents are Markdown files and the files under `docs/` and
    `research/` that no build, test or package step reads. Not such a commit: a change to
    `research/camera_imu/draw_recipe.cpp` or any other file a build compiles, renaming or
    removing a document that `cmake/Packaging.cmake` installs, and any change to code, tests,
    CMake files, scripts or test data.
- Review both unstaged and staged diffs. Stage exact intended paths; never `git add -A`.
- Commit only when validation passes and the staged diff matches the stage scope.
- Never claim that tests, builds, dataset runs, hardware checks, or visual checks passed
  unless they were actually performed and their result was observed.
- Label evidence by type: synthetic test, reference-tool comparison, real-hardware test.
