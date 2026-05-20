# Agent Git Instructions

Use this short instruction in every Cursor / agent implementation prompt.

```text
Before editing:
1. Run `git status --short`.
2. Run `git branch --show-current`.
3. Create or switch to a dedicated branch for this wave.
4. Do not modify `/home/point001/lemongrass/kalibr` unless explicitly approved.

During work:
1. Keep changes scoped to the current wave.
2. Do not add build artifacts, reports, cache files, or large datasets.
3. Add or update tests when code changes.

Before finishing:
1. Run relevant tests.
2. Run `git diff --stat`.
3. Commit the completed wave with a clear message.
4. Report branch, commit hash, tests run, and remaining gaps.
```
