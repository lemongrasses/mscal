---
name: mscal-wave
description: Execute one bounded mscal wave from a task file or inline compact task contract.
disable-model-invocation: true
---

# mscal wave wrapper

Resolve the supplied task input:

1. Read `AGENTS.md`.
2. Read `docs/agent_prompts/mscal_wave_protocol.md`.
3. When the supplied argument names an existing file, read that file as the
   task contract. Otherwise treat the complete argument as an inline compact
   task contract.
4. Execute the task contract using the canonical protocol.

Stop and report when input is empty, a referenced file is unavailable and the
input is not a complete inline contract, or required contract fields are
missing or inconsistent. This wrapper must not contain a second copy of the
protocol.