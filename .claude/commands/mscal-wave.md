---

description: Execute one bounded mscal wave from a task file or inline compact task contract.
argument-hint: "<task-file-or-inline-contract>"
disable-model-invocation: true
allowed-tools: Read Grep Glob Bash Edit MultiEdit Write
effort: high
---

# mscal wave

Task input:

```text
$ARGUMENTS
```

Read `AGENTS.md` and `docs/agent_prompts/mscal_wave_protocol.md`.

If `$ARGUMENTS` is an existing path, load it as the task contract; otherwise
treat all arguments as an inline compact task contract. Execute that contract
through the canonical protocol. Stop when required fields are missing or
inconsistent.
