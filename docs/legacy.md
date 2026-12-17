# Legacy mscal (pre-vNext)

vNext is a fresh skeleton. The previous implementation (milestones M0–M8h: ImGui
workbench, CLI-driven calibration, live capture backends) is preserved unchanged:

- Tag `legacy/m8h-final` (commit `c493e10`; it is in the history of `main`, and its branch
  `wave/m8h-basler-pylon-camera-backend` was deleted on 2026-12-18).
- Test baseline at that tag: 130/130 ctest tests passing (73 C++ unit + 57 Python e2e),
  `desktop-dev` preset, observed 2026-10-21.

To inspect or run it side by side:

```
git worktree add ../mscal-legacy legacy/m8h-final
cd ../mscal-legacy && cmake --preset desktop-dev && cmake --build --preset desktop-dev \
  && ctest --preset desktop-dev
```

Ported into vNext so far is listed in `docs/architecture.md` ("Ported from legacy").
Files are taken from the tag with `git show legacy/m8h-final:<path>`.

Kept in-tree from legacy: `tests/fixtures/` (small own/synthetic fixtures) and
`references/matlab/` (MATLAB Allan-variance reference used for parity).
