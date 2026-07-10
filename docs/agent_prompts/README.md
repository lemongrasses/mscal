# mscal Agent Prompt Contracts

The repository uses one canonical workflow plus compact per-wave task
contracts. This avoids maintaining separate execution procedures for Claude
Code and Cursor Agent.

## Ownership model

- `AGENTS.md` — permanent repository guardrails.
- `mscal_wave_protocol.md` — canonical execution workflow.
- `WAVE_TASK_TEMPLATE.md` — compact task-contract format.
- `tasks/*.md` — individual wave requirements.
- Claude and Cursor `mscal-wave` skills — thin wrappers that load the same
  guardrails, protocol, and task contract.

Task contracts should contain only requirements that differ from the canonical
protocol.

## Claude Code

Run a checked-in task contract with:

```text
/mscal-wave docs/agent_prompts/tasks/M6j6_native_path_picker.md
```

The command also accepts a complete inline compact task contract through the
standard command arguments mechanism.

## Cursor Agent

Invoke the `mscal-wave` skill and supply either the same task-file path:

```text
docs/agent_prompts/tasks/M6j6_native_path_picker.md
```

or a complete inline contract following `WAVE_TASK_TEMPLATE.md`. The Cursor
wrapper reads `AGENTS.md`, `mscal_wave_protocol.md`, and the supplied contract;
it does not maintain another copy of the workflow.

## One-off work

For work that does not need a checked-in task file, paste an inline contract
using every field from `WAVE_TASK_TEMPLATE.md`. Use `None` for fields without
wave-specific content. Missing or inconsistent required fields must stop
execution.