# ADR-0004: vNext core data model and workspace persistence

**Status:** Accepted (owner, 2026-10-22: "storage uses versioned JSON first"). The open
questions were delegated to engineering by the owner on 2026-10-22 and are decided below.
**Date:** 2026-10-22
**Deciders:** Product/project owner (user); engineering

## Context

- mscal vNext is a fresh skeleton with selective porting (decided 2026-10-21). Its core concept,
  from the v1 requirements baseline (§3, §6, §7 / Step 4.12), is
  Workspace → Task → Dataset → Run → Validation → Active.
- Requirements that shape storage:
  - History must never change silently.
  - Old Runs can be revalidated with newer validators.
  - Validity can carry several reasons at once (Invalid / Stale / Blocked by Upstream).
  - Adoption is manual, and Active is never cleared automatically.
  - Provenance is kept for constraints, inputs and imports.
  - Standalone uses an implicit, persistent workspace.
- Runtime: one user, one process, NVIDIA Jetson Orin NX (ARM64, Ubuntu 22.04), local disk. No
  server, and no dedicated crash/power-loss recovery system (baseline §5), but stored data must
  not be corrupted by a crash.
- Scale: tens to hundreds of Runs per workspace. Artifacts (plots, residuals) are MB–GB. Raw
  sensor data stays outside the workspace and is referenced by path + fingerprint.
- Failure this replaces: the old system wrote ad-hoc artifact folders, read back by three
  independent parsers (CLI writers, GUI loader, JS viewer), with no shared schema.

## Decision

### 1. Model invariants

1. **Run** lifecycle: Pending → Running → Finalized
   {Succeeded | Failed | NotConverged | Cancelled | Aborted}.
   - A Run is writable only while running, in `runs/<id>.partial/`.
   - It is sealed (and from then on immutable) by writing `run.json` last and renaming the folder.
   - Unsealed runs found when a workspace is opened are finalized as Aborted.
2. A Run **copies every input** it used: algorithm id/version/build, settings, constraints
   (Initial / Fixed / Prior with source), dataset revision + fingerprint, sample selection and
   split, and input bindings with parameter values.
3. **Validation** records are immutable.
   - Mode is Exploratory or Acceptance.
   - Each records the validator id/version, a compatibility check, a copy of the acceptance
     settings, the data used, and per-check results.
   - Outcome is one of Passed / Failed / Inconclusive / NotEvaluated.
4. **ActiveSlot** (kind + subject sensors) is a pointer plus an append-only adoption event log.
   The pointer moves only on an explicit user Adopt / Re-adopt. Invalid, Stale and Blocked never
   move or clear it.
5. **Validity reasons are derived**, never edited by hand.
   - Stale fires only when an input binding's identity changes (different upstream run id, or
     a new ExternalParameterSet revision).
   - Revalidating the same run, or re-adopting it, does not fire Stale.
   - Upstream Invalid causes Blocked, not Stale.
6. **Inputs are explicit.**
   - Each algorithm declares its required and optional inputs. Each input comes from an Active
     result or from an explicit `ExternalParameterSet` with its source (vendor certificate,
     datasheet, document, prior system).
   - There are no implicit defaults.
7. **Imports** from a Standalone workspace into a Project:
   - Run and Validation records are copied with new IDs and provenance.
   - Sensor/frame mapping, dataset identity and acceptance compatibility are checked first.
   - Imports are never made Active automatically.

### 2. Persistence (Option A)

A workspace folder with one JSON document per record, an append-only `active/events.jsonl` as
the commit log, and binary sidecar files (with content hashes) for large numeric arrays. A single
persistence module inside the engine owns all reads and writes; nothing else touches the files.
Workspaces are supported only on local POSIX file systems (ext4).

```
<workspace>/workspace.json   datasets/<id>.json   sessions/<id>.json   params/<id>.json
            tasks/<id>.json  runs/<id>/run.json + artifacts/   validations/<id>.json
            active/events.jsonl   cache/status.json (rebuildable)   recordings/   exports/
```

## Options considered

### Option A: JSON document per record + append-only event log

| Dimension | Assessment |
|---|---|
| Complexity | Medium: we must implement and test atomic writes, locking and log recovery ourselves |
| Crash safety | Good, given the rules in Consequences |
| Auditability | Excellent: humans and agents can read and diff the files; golden-file tests are easy |
| Query capability | Weak: load into memory; fine at hundreds of records |
| Scalability | Comfortable up to low thousands of records per workspace |
| Team familiarity | High: the old code already writes and reads YAML/text artifacts |
| Dependencies (Jetson) | One small JSON library (header-only candidates exist) |

**Pros:**
- Matches the immutable, append-only model directly.
- Easy to back up (copy the folder).
- Workspaces can serve as test fixtures in CI.
- The same files feed reports and exports.

**Cons:**
- No transactions spanning several files.
- No indexed queries.
- Unsafe on exFAT, NTFS or network shares.

### Option B: SQLite single-file database

| Dimension | Assessment |
|---|---|
| Complexity | Low–Medium: ACID and WAL come for free; schema migrations are written in SQL |
| Crash safety | Excellent on local disks |
| Auditability | Poor without tooling (binary file) |
| Query capability | Excellent |
| Scalability | High |
| Team familiarity | Unknown or lower |
| Dependencies (Jetson) | System `libsqlite3` (public domain) |

**Pros:**
- Real transactions.
- Fast queries, including across many runs.

**Cons:**
- History is harder to inspect and diff.
- Large artifacts still live outside the database, so the system has two storage kinds anyway.
- Migrations are less transparent.

### Option C: JSON records as truth + rebuildable SQLite index

| Dimension | Assessment |
|---|---|
| Complexity | High: two representations to keep consistent |
| Crash safety | Good (the index can always be rebuilt) |
| Auditability | Excellent |
| Query capability | Excellent |
| Scalability | High |
| Team familiarity | Medium |

**Pros:** keeps A's auditability and adds B's queries.
**Cons:** extra moving parts not justified at the expected scale.

## Trade-off analysis

- **A's main weakness hardly matters here.** Because Runs and Validations are immutable and
  Active changes are single appended events, almost no operation needs a transaction spanning
  several records. Where one does (applying new acceptance settings), we write the records first
  and the event last; that event is the single commit point, and leftover unreferenced records
  are harmless.
- **The requirements favour A's strengths.** Auditability, reviewable provenance and alignment
  with JSON/YAML exports all come from the requirements, not from preference.
- **B wins only on querying and scale,** neither of which v1 needs.
- **C stays open without changing the model:** the persistence module sits behind a repository
  interface, and an index can be added later.
- **YAML is rejected for records** because of type ambiguity and float round-trip issues. It is
  kept as an export format.

## Consequences

**Easier:**
- Debugging and audits.
- Golden-file and fault-injection tests.
- Workspace fixtures in CI.
- Backup and copy.
- Building reports straight from the records.

**Harder (must be built and tested):**
- **Atomic write:** temp file → fsync → rename → fsync of the folder.
- **Event log:** each line carries a sequence number and CRC. A torn *last* line is moved to
  quarantine; any other corruption stops the open and is reported.
- **Ordering:** by sequence number, not wall-clock time (the Jetson clock can jump).
- **Concurrency:** an exclusive workspace lock (`flock`), one writer queue inside the engine,
  read-only opens allowed.
- **Tamper evidence:** each sealed record stores a content hash. Records are never hard-deleted
  while referenced; free space is checked before runs.
- **Schema versions:** a version per file; migrations write new files and keep a backup; a newer
  schema than the app understands opens read-only.
- **Numbers:** doubles written so they round-trip exactly; NaN/Inf encoded explicitly.

**Also harder:**
- Searching across workspaces.
- Concurrent multi-process writes are not supported.
- Non-ext4 file systems are not supported.

**Revisit if:**
- a workspace exceeds a few thousand Runs, or cross-project queries are needed (→ Option C);
- multiple users need access;
- projects must live on external drives formatted as exFAT/NTFS.

## Former open questions (decided 2026-10-22, engineering, delegated by the owner)

1. Manual retire of an Active: **not in v1.** An Active changes only by adopting a replacement;
   Invalid / Stale / Blocked are shown, never cleared by hand.
2. Inputs from external parameter sets (datasheet, vendor certificate, document, prior system,
   reference dataset): **allowed in formal acceptance, always labelled.** The owner confirmed
   external calibrations may be imported if their source and frames are kept and they are not
   treated as mscal Runs. Implemented as `ExternalParameterSet` (`params/<id>.json`, immutable,
   content-hashed; kind, sensors, values in the kind's result format, source type / description /
   file / file sha256 / format / selector, frame conventions). A Task names it per input
   (`input_sources`, Task schema v2; v1 tasks read as "all inputs from Active"); the Run binding
   records `source: external` + id + revision, and exports print the source. Parameter sets are
   never Active and cannot be adopted.
3. Workspaces on local POSIX file systems (ext4 on the Jetson): **accepted.**

## Action items

1. [x] Open questions decided (see above).
2. [ ] Draft JSON Schemas for every entity, the ID scheme (ULID candidate), and unit / frame /
       time-offset conventions (E-02).
3. [ ] Specify the persistence contract and fault-injection tests: kill during a write, torn log
       line, lock contention, clock jump, disk full.
4. [ ] Write the validity evaluation as a transition table, with scenario tests (E-03).
5. [ ] Choose the JSON library (check license and ARM64 packaging).
6. [ ] Fold into the Target Architecture Design after approval. No implementation before that.
