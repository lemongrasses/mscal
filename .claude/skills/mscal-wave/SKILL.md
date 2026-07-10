---

description: Execute one bounded mscal development wave from a task file or inline compact task contract.
argument-hint: "<task-file-or-inline-contract>"
arguments: [task]
disable-model-invocation: true
allowed-tools: Read Grep Glob Bash Edit MultiEdit Write
effort: high
---

# mscal wave wrapper

Resolve the supplied task input from `$ARGUMENTS` (or `$task` when available):

1. Read `AGENTS.md`.
2. Read `docs/agent_prompts/mscal_wave_protocol.md`.
3. If the supplied input names an existing file, read that file as the task
   contract. Otherwise treat the complete supplied input as an inline compact
   task contract.
4. Execute the task contract using the canonical protocol.

Stop and report when the task input is empty, a referenced file does not exist
and the input is not a complete inline contract, or required contract fields
are missing or inconsistent. Do not duplicate or replace the canonical
protocol here.
