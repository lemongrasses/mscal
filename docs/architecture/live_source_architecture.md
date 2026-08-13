# Live Camera and IMU Source Architecture (M8a)

Status: **design only** — nothing in this document is implemented. M8a defines
the contracts, lifecycle, timing semantics, buffering rules, recording model,
GUI behavior, and a bounded implementation roadmap for adding a live
single-camera source and a live six-axis IMU source to the existing guided
calibration workflows. Production code for live capture lands in M8b–M8h.

Scope guardrails, repeated from the task contract because they shape every
decision below:

- **Single camera only.** No stereo, camera-pair, rig, or multi-camera
  abstractions anywhere in this design.
- **One local Camera source and one local IMU source.** This is not a
  distributed-streaming framework.
- **No Camera–IMU temporal or extrinsic calibration**, no PTP implementation,
  no calibration-math or detector changes, no artifact-schema migration.

---

## 1. Audit of the existing source paths

Everything below was verified against the repository at commit `c3ca402`
(M7d). File references are to real code.

### 1.1 What exists today

| Area | Location | Behavior |
|------|----------|----------|
| Camera adapter contract | `adapters/common/.../camera_dataset_reader.hpp` | `ICameraDatasetReader::read(config) -> Expected<CameraDataset>` — one-shot, finite, batch load |
| Camera dataset | `adapters/common/.../camera_dataset.hpp` | `CameraDataset` = SensorId + `vector<CameraFrame>` + `CameraAdapterMetadata`. Frames hold `ImageRef` **locators**, never pixel buffers |
| image_folder adapter | `adapters/camera_image_folder/` | Non-recursive directory scan; optional **timestamp sidecar CSV** (`filename` + `timestamp`/`timestamp_ns` columns, header-driven unit inference) via `camera_timestamp_sidecar.{hpp,cpp}` |
| euroc_camera adapter | `adapters/euroc_camera/` | `mav0/camN/data.csv` + `data/*.png`; nanosecond timestamps from `data.csv` |
| IMU adapter contract | `adapters/common/.../imu_dataset_reader.hpp` | `IImuDatasetReader::read(config) -> Expected<ImuDatasetLoad>`; canonical SI units (rad/s, m/s²), canonical int64 ns timestamps; no throwing across the boundary; no silent format fallback |
| imu_csv adapter | `adapters/imu_csv/` | One header row; recognized aliases (`t`/`timestamp`/`timestamp_ns`…, `wx..wz`, `ax..az`); unit inference from header first, then median magnitude |
| Canonical time | `core/include/mscal/time/timestamp.hpp` | `Timestamp` = int64 nanoseconds since an **arbitrary epoch**; epoch interpretation is adapter-defined and recorded in diagnostics |
| Canonical camera frame | `core/include/mscal/sensors/camera_frame.hpp` | `CameraFrame{SensorId, Timestamp, ImageRef, ImageMetadata}`; `ImageMetadata` already has `exposure_s`, `iso`, `notes` |
| Canonical IMU sample | `core/include/mscal/sensors/imu_sample.hpp` | `ImuSample{Timestamp, Vec3 gyro_rad_s, Vec3 accel_m_s2}`; `ImuMetadata` has `inferred_sample_rate_hz`, `row_count` |
| Guided Camera workflow | `gui/workbench/camera_guided_workflow.{hpp,cpp}` | Managed workspace, generated target/camera YAML, validation, `data_source_type` ∈ {`image_folder`, `euroc_camera`} |
| Guided IMU workflow | `gui/workbench/imu_guided_workflow.{hpp,cpp}` | CSV inspection/suggestion, normalization into `imu/guided_input.csv` when needed |
| Managed workspace | `managed_session_root()` in `camera_guided_workflow.cpp` + `sanitize_session_component()` in `ui_util.cpp` | `/tmp/mscal/<sanitized-session-name>/` with `generated/`, `camera/{detect,selected,calibration}`, `imu/{calibration}`, `reports/` |
| Session persistence | `gui/workbench/session_file_model.hpp`, loader/writer | `mscal.gui_session.v1`; optional `camera.guided` / `imu.guided` blocks; paths + preferences only; legacy files load |
| Execution hooks | `camera_detector_execution.*`, `camera_calibration_run.*`, `imu_calibration_execution.*` | **Synchronous, blocking** `mscal-cli` subprocess runs (documented prototype; GUI freezes during runs) |
| Headless smoke | `apps/mscal_gui/main.cpp` | `--smoke-exit-*` flags run loaders headlessly and exit **before** the render loop; never open dialogs |
| Build profiles | `CMakePresets.json`, `scripts/build_and_test.sh` | `desktop-dev` (GUI ON, vcpkg), `headless-ci` (GUI OFF, -Werror), `no-aprilgrid`, `system-deps` (degraded, no vcpkg) |
| Optional deps pattern | `MSCAL_WITH_*` CMake options, vcpkg manifest features, `CapabilityRegistry` (`core/.../capability_registry.hpp`) | String capability names (`gui`, `aprilgrid_detector`, …) populated from build macros; missing capability → `ErrorCode::CapabilityMissing`; `MSCAL_WITH_NATIVE_FILE_DIALOGS` shows the disabled-with-tooltip pattern |

### 1.2 What can be reused unchanged

- The **canonical data model** (`Timestamp`, `CameraFrame`/`ImageRef`,
  `ImuSample`/`ImuDataset`) — live capture produces exactly these types at its
  output boundary.
- The **finite dataset adapter contracts and registries** — they remain the
  *only* way detector and calibration code consumes data.
- The **managed workspace + sanitizer** — live recordings are new leaves under
  the same `/tmp/mscal/<session>/` root.
- The **guided workflow state structs and session persistence** — new
  live-source fields are optional additive blocks, like `imu.guided` was.
- The **capability/optional-dependency pattern** — live backends become new
  `MSCAL_WITH_*` options + capability strings + disabled-UI-with-tooltip.
- The **headless smoke pattern** — future live-capture smoke flags follow
  `--smoke-exit-*`.
- The **CLI execution hooks** — Detect/Calibrate on a recorded live session is
  byte-for-byte the existing file-based path.

### 1.3 What assumes finite file-based datasets (and stays that way)

- `ICameraDatasetReader::read()` / `IImuDatasetReader::read()` are one-shot
  batch loads. **They are not extended with streaming methods.**
- The GUI preview panels, detector execution, selection, and calibration all
  operate on directories/files that already exist.
- The blocking-subprocess execution hooks are acceptable for bounded CLI runs
  but are explicitly **not** a pattern live acquisition may follow (§10).

### 1.4 The central design decision: record-then-calibrate

Live sources never stream into the detector or the solver. A live source's
only calibration-facing output is a **finite recorded dataset** in the managed
workspace, in formats the existing `image_folder` and `csv` adapters already
read. After "Stop recording", the guided workflow proceeds exactly as if the
operator had pointed it at a folder/CSV — because they effectively have.

```mermaid
flowchart LR
  subgraph new["New in M8b+ (acquisition layer)"]
    dev[Device] --> src[Live source\nacquisition thread]
    src --> rec[Recording writer\nthread]
    src -.decimated.-> prev[GUI preview]
  end
  subgraph existing["Existing (unchanged)"]
    rec --> ds["/tmp/mscal/&lt;session&gt;/\ncamera/recording/ or imu/recording/"]
    ds --> ad[image_folder / csv adapters]
    ad --> det[detect-targets-debug]
    det --> cal[camera-calibrate / imu-calibrate]
  end
```

Consequences:

- Zero detector changes, zero calibration-math changes, zero CLI changes.
- File and live sources converge at the filesystem boundary, not at a new
  in-memory streaming interface that every consumer would have to learn.
- Replay is free: a recorded session *is* a file-based dataset.
- CLI users can calibrate a GUI-recorded session and vice versa.

---

## 2. Source architecture and responsibility boundaries

Two small, sensor-specific interfaces (conceptual names; final naming in M8b):

- `ILiveCameraSource` — one local camera producing frames.
- `ILiveImuSource` — one local six-axis IMU producing gyro+accel samples.

They are deliberately **not** unified under a generic `ILiveSource<T>`
template: two concrete sensors do not justify the abstraction, and the
contract text stays readable per sensor. Shared *vocabulary* types (lifecycle
state enum, drop counters, capability flags, clock-domain enum) live in one
small shared header.

Responsibility boundaries:

| Responsibility | Owner | Notes |
|---|---|---|
| Source configuration | GUI guided workflow state → immutable config struct passed at `configure()` | Device selector string, requested resolution/pixel format (camera), requested sample rate (IMU), sensor_id. Sensor_id is user-supplied, never invented (matches adapter rule) |
| Device discovery | Backend, behind `supports_device_discovery` capability | Returns a list of `{stable_id, human_label}`. Backends without discovery accept a user-typed device string (e.g. a path or URL) |
| Open / close | Source (`open()` / `close()`) | Acquires/releases the device handle. `close()` is idempotent |
| Start / stop | Source (`start()` / `stop()`) | Starts/stops the acquisition thread. `stop()` is idempotent and bounded by a timeout (§10) |
| Frame/sample acquisition | Acquisition thread inside the source | Never on the GUI thread |
| Timestamp assignment | Source, per envelope (§4, §5) | Device timestamp if the backend provides one; host monotonic receive time always |
| Metadata | Source fills envelope fields; backend capability flags say which are meaningful | |
| Bounded buffering | Source owns the recording queue and the preview slot (§6) | |
| Dropped-data accounting | Source-maintained monotonic counters, visible to GUI and written into the recording manifest | |
| Error propagation | Status/Expected values and a sticky per-source error state + message; **no exceptions across the boundary** (matches adapter rule) | |
| Recording | A recording writer component (own thread) consuming the recording queue; not part of the source interface itself | §7 |
| Conversion to finite dataset | Recording writer output *is* the finite dataset; a small finalize step writes the manifest and validates continuity | §7 |
| Replay | Existing `image_folder` / `csv` adapters read the recording; no new replay engine | §7.6 |

File-based sources are untouched: they already satisfy "finite dataset in,
calibration out". No file-source code is rewritten to implement the live
interfaces; the convergence point is the recorded dataset on disk.

---

## 3. Lifecycle and state machine

One deterministic state machine per live source instance:

```mermaid
stateDiagram-v2
  [*] --> Unconfigured
  Unconfigured --> Configured : configure(config) ok
  Configured --> Configured : configure(config) again
  Configured --> Opening : user Open / user Start
  Opening --> Ready : backend opened ok
  Opening --> Error : open failed
  Ready --> Capturing : start() ok
  Ready --> Stopped : close()
  Capturing --> Stopping : user Stop / app exit / fatal backend event
  Stopping --> Stopped : acquisition thread joined,\nwriter drained, manifest finalized
  Stopping --> Error : stop timeout exceeded
  Capturing --> Error : device disconnect / fatal read error
  Error --> Configured : user Reset (after close/cleanup)
  Stopped --> Configured : user Reconfigure
  Stopped --> [*]
```

### 3.1 Transition rules

| From → To | Caused by | Notes |
|---|---|---|
| Unconfigured → Configured | User completes the source form (GUI) | Pure state; no device I/O |
| Configured → Opening | User presses **Open device** (or **Start**, which implies open) | Open runs off the GUI thread; GUI shows "Opening…" |
| Opening → Ready | Backend reports the device opened with negotiated settings | Negotiated values (actual resolution, actual rate) are recorded and shown |
| Opening → Error | Backend open failure | Error message + suggested action; device handle released |
| Ready → Capturing | `start()` — begins acquisition and (if armed) recording | Preview may run in Capturing without recording ("preview-only") |
| Capturing → Stopping | User **Stop**, application exit, or fatal backend event | Stop is *requested*, then confirmed |
| Stopping → Stopped | Acquisition thread joined, recording queue drained, manifest finalized | The only path that yields a *complete* recording |
| Capturing → Error | Device disconnect, unrecoverable read error | Recording writer still drains what it has and finalizes a **partial** manifest (§7.4) |
| Error → Configured | User **Reset** | Cleanup (close + join + release) must already have run; Reset never skips cleanup |
| Stopped → Configured | User changes configuration | |

### 3.2 Rules

- **Idempotent stop and close.** Calling `stop()`/`close()` in any state is
  legal and a no-op where meaningless. Cleanup code never needs to check
  state first.
- **Cancellation.** "Cancel" during Opening requests abort; if the backend
  cannot abort an in-flight open, the open completes and is immediately
  closed. The GUI never blocks on cancel.
- **Device disconnect.** Transition to Error with a sticky message. The
  in-flight recording is drained and finalized as *partial* — never deleted.
  Reconnect is a manual user action in M8b–M8e (Reset → Open); automatic
  reconnect is a backend capability (`supports_reconnect`) that no planned
  wave before M8f implements.
- **Application exit.** Shutdown requests Stop on any Capturing source, waits
  up to the stop timeout (§10), finalizes the manifest (partial if needed),
  and exits. A hard kill leaves a recoverable-on-inspection recording (§7.4).
- **Partial recordings remain usable** when they meet the same eligibility
  rules as any dataset (§7.5). A crash mid-write loses at most the in-flight
  image/CSV tail and the final manifest rewrite.

---

## 4. Data contracts

Conceptual envelopes — documentation-level pseudocode, **not** production
headers (those land in M8b):

```text
LiveCameraFrame
  payload            owned contiguous byte buffer (moved, never shared mutably)
  width, height      int
  pixel_format       enum {Gray8, RGB8, BGR8, YUYV, MJPEG, ...}   # M8b fixes the initial set
  seq                uint64, per-capture-run, starts at 0, +1 per frame the
                     backend delivered (drops create visible gaps downstream
                     only in counters, never in seq)
  t_device           optional int64 ns   # absent when backend can't provide it
  t_host_recv        int64 ns, host CLOCK_MONOTONIC at driver hand-off
  t_sync             optional int64 ns   # reserved; only PTP-class backends (§5.5)
  exposure, gain     optional doubles    # only when backend reports them
  source_id          string  (user-supplied sensor_id, e.g. "cam0")

LiveImuSample
  gyro_x/y/z         double, rad/s        # canonical units at the envelope
  accel_x/y/z        double, m/s²         # boundary; backend converts
  seq                uint64, same semantics as camera seq
  t_device           optional int64 ns
  t_host_recv        int64 ns (CLOCK_MONOTONIC)
  t_sync             optional int64 ns    # reserved
  source_id          string ("imu0")

per-source live counters (not per envelope)
  delivered, dropped_preview, dropped_queue, backend_reported_drops : uint64
  nominal_sample_rate_hz / negotiated_frame_rate : optional double
  clock_domain of t_device : enum {None, DeviceMonotonic, DeviceEpochUnknown,
                                   HostMapped, ExternalSync}
```

Ownership, copying, lifetime, thread boundaries:

- The acquisition thread **owns** each envelope it creates and moves it into
  the recording queue; the writer thread takes exclusive ownership on pop.
  There is no shared mutable pixel buffer.
- The preview path (§6.3) receives a **copy** (camera: possibly downscaled;
  IMU: appended to a bounded ring). Preview never borrows the recording
  buffer across threads.
- IMU envelopes are tiny and always copied by value.
- Nothing hands a raw device/driver pointer across a thread boundary; the
  backend copies out of driver memory inside the acquisition thread.
- Units are canonical **at the envelope boundary** (rad/s, m/s², ns), matching
  the existing adapter rule, so downstream code never sees vendor units.
  The backend records the original device unit/range in recording metadata.

---

## 5. Timestamp and synchronization policy

### 5.1 Terminology (used consistently in code, docs, and manifests)

| Term | Meaning |
|---|---|
| **device time** (`t_device`) | Timestamp assigned by the device/driver, in the device's clock domain |
| **host receive time** (`t_host_recv`) | Host `CLOCK_MONOTONIC` captured when the acquisition thread receives the data. Always present |
| **synchronized time** (`t_sync`) | Time in an external reference domain (e.g. PTP). Reserved field; **no wave in this roadmap implements it** |
| **recorded session time** | The timestamp written into the recorded dataset (`timestamps.csv` / `imu.csv`) that downstream calibration consumes |

### 5.2 Precedence for recorded session time

```text
t_sync (if present)  >  t_device (if present and valid)  >  t_host_recv
```

The chosen domain is recorded once per recording in the manifest
(`timestamp_policy: device | host | sync`), never mixed within one recording.
If device timestamps become invalid mid-recording (§5.3), the recording
**continues in the same domain** with repaired values and a counted warning —
switching domains mid-file would corrupt rate/interval statistics.

### 5.3 Validation and failure behavior

- **Unavailable device timestamps:** policy = `host`. Perfectly valid for
  Allan-variance IMU calibration and single-camera intrinsics, which need
  good relative timing, not absolute epoch.
- **Regressing or repeating device timestamps:** the recorder validates
  monotonicity online. A regression/repeat increments a visible counter,
  logs the first few offenders, and the affected record's session time is
  repaired to `previous + nominal_interval` (with the raw device value still
  preserved, §5.4). If more than a small fraction (M8b fixes the threshold;
  proposed 1%) of records need repair, the recording is flagged
  `timestamps: suspect` in the manifest and the GUI shows a warning before
  Detect/Calibrate.
- Monotonicity of `t_host_recv` is guaranteed by `CLOCK_MONOTONIC`; it is the
  fallback and the reference for lag/interval diagnostics.

### 5.4 Original and normalized values

Recordings preserve **both**: the recorded session time (normalized, ns,
monotonic) and the original device timestamp when one existed. For the camera
this means `timestamps.csv` carries the session time (what the adapter reads)
and the manifest/extended columns carry originals; for the IMU the canonical
`imu.csv` carries session time in `timestamp_ns` and the original device
timestamp is preserved in an auxiliary column ignored by the CSV adapter
(extra columns are tolerated by the existing parser) — auditable without any
schema change.

### 5.5 Future external synchronization (documented, not designed)

A PTP-synchronized or hardware-triggered source is representable later as:
`clock_domain = ExternalSync`, `t_sync` populated, `timestamp_policy: sync`.
Nothing else in this architecture changes shape. Cross-sensor time alignment
(Camera–IMU temporal calibration) is explicitly out of scope for M8a–M8h.

### 5.6 Units and precision

All timestamps are int64 nanoseconds (`mscal::Timestamp`), the existing
canonical form. Epoch is arbitrary-but-fixed per recording, matching the
documented `Timestamp` contract; the manifest records which clock the epoch
belongs to.

---

## 6. Buffering and backpressure

Three independent consumer paths with **different loss rules**:

| Path | Loss policy | Rationale |
|---|---|---|
| **Recording** (calibration data) | Bounded queue; when full, **drop newest** (reject the incoming item), count it, warn | Calibration must not silently lose data; when it must lose data, it does so *visibly* and keeps the already-queued contiguous history intact |
| **Preview** (GUI) | Latest-value slot; overwrite freely, count overwrites | Preview only needs recency; losing preview data is normal and harmless |
| **Advisory** (future capture-time quality checks) | Independent latest-value slot; overwrite freely, count overwrites | Lightweight decimated hints during capture. Camera advisory may later run live target/coverage checks; IMU advisory may later run raw/timestamp/sample-quality checks. Advisory output is **never** a calibration artifact and never touches the recording path |

The Camera and IMU recordings remain the **formal finite datasets**: every
final calibration artifact is a deterministic post-capture result computed
from the recording by the existing Detect/Calibrate paths. Advisory checks
are operator hints only — M8b implements just the delivery seam (no target
detection, no M7b preflight execution, no Allan analysis during capture).
Provisional Camera calibration during capture is deferred to a later
bounded wave outside M8b–M8h.

Rules:

- **No silent loss anywhere.** Every drop increments a named counter
  (`dropped_queue`, `dropped_preview`, `backend_reported_drops`) shown live in
  the GUI (§8) and persisted in the recording manifest (§7).
- **Producer never blocks on a full queue.** Blocking the acquisition thread
  would push loss into the driver where it becomes invisible. Reject-newest
  keeps drop accounting in our code. (Oldest-drop is rejected: it silently
  shifts the recording's start and breaks "already queued = already safe".)
- **Queue capacities** are fixed at configure time. Proposed defaults for M8c/
  M8d validation: camera 64 frames (≈ 2 s at 30 fps) with an additional
  byte-budget cap (proposed 512 MB) since frame size varies; IMU 16384 samples
  (≈ 80 s at 200 Hz; IMU should effectively never drop).
- **Recording writer lag** (queue depth, bytes in flight) is a live metric; a
  sustained-high watermark raises an overload warning in the GUI *before*
  drops start.
- **Preview decimation:** camera preview renders at most the GUI frame rate
  from the latest-value slot (decimation is implicit — intermediate frames are
  overwritten); IMU preview appends to a fixed ring (proposed 30 s at
  nominal rate) drawn per GUI frame.
- **Memory limits:** the queue bounds above are the memory policy; there is no
  unbounded growth path. A recording that would exceed disk headroom is a
  writer error (Error state), not a bigger buffer.

---

## 7. Session recording

### 7.1 Workspace layout (additive to the existing managed workspace)

```text
/tmp/mscal/<sanitized-session-name>/
  generated/                     # existing (M7c)
  camera/
    detect/ selected/ calibration/   # existing (M7c)
    recording/                   # NEW — live camera recording
      images/
        frame_0000000000_<t_ns>.png
        frame_0000000001_<t_ns>.png
        ...
      timestamps.csv             # sidecar: filename,timestamp_ns
      source_manifest.yaml       # provenance + counters (additive schema)
  imu/
    guided_input.csv calibration/    # existing (M7d)
    recording/                   # NEW — live IMU recording
      imu.csv                    # canonical: timestamp_ns,wx,wy,wz,ax,ay,az[,device_timestamp_ns]
      source_manifest.yaml
  reports/                       # existing
```

Compatibility is by construction:

- `camera/recording/images/` + `timestamps.csv` is read by the **existing
  image_folder adapter** with its **existing sidecar parser**
  (`filename` + `timestamp_ns` header → nanosecond inference; verified against
  `camera_timestamp_sidecar.cpp`).
- `imu/recording/imu.csv` uses the canonical header the **existing imu_csv
  adapter** recognizes (`timestamp_ns` → ns; `wx..az` aliases). The optional
  `device_timestamp_ns` column is ignored by the parser (extra columns are
  tolerated) and exists only for audit (§5.4).
- `source_manifest.yaml` is a **new, additive** file no existing reader looks
  at. Proposed schema id `mscal.live_source_manifest.v1`. It does not modify
  `mscal.gui_session.v1`, artifact schemas, or any CLI contract.

### 7.2 File naming and sequence continuity

Image names are `frame_<seq10>_<session_time_ns>.png`: the zero-padded
sequence prefix guarantees lexicographic order equals capture order even if
timestamps were repaired, and makes gaps *visible by filename*. `seq` values
that were dropped before writing appear as missing indices; the manifest's
drop summary must equal the gap count (finalize-time check).

### 7.3 Recording start/stop and manifest writing

- **Start:** create `recording/` (fail if it already contains a finalized
  recording — never overwrite; the GUI offers a new session name instead),
  write a `source_manifest.yaml` skeleton with `status: recording`.
- **During:** images/CSV rows are appended by the writer thread; the CSV is
  flushed at a bounded interval so a crash loses a bounded tail.
- **Stop:** drain the queue, close files, then write the final manifest via
  the atomic pattern (write `source_manifest.yaml.tmp`, fsync, rename) with
  `status: complete`, counts, drop summary, timing summary, and timestamp
  policy.
- A manifest with `status: recording` after process death marks a
  **recoverable partial recording**.

### 7.4 Partial recordings

A recording interrupted by disconnect, error, or exit is finalized (or, after
a crash, recognized) as partial: `status: partial`, plus whatever data reached
disk. Inspection (§7.5) decides usability. Partial recordings are never
auto-deleted.

### 7.5 Eligibility for Detect / Calibrate

A recording becomes eligible when it passes the same kind of checks the guided
workflows already run on file datasets, evaluated by the existing preflight/
inspection paths after conversion-free loading through the adapters:

- camera: ≥ minimum frame count, readable images, monotonic sidecar
  timestamps;
- IMU: ≥ minimum sample count (existing guided rule: 32), strictly monotonic
  timestamps, plausible rate — *plus* a manifest gate: `status` ∈
  {complete, partial} and drop fraction below a threshold (M8e fixes it;
  proposed: warn > 0, block > 5% for IMU).

From that point the guided workflow continues exactly as today
(detect → select → calibrate for camera; imu-calibrate for IMU), because the
recording *is* an image-folder/CSV dataset.

### 7.6 Replay

"Replay" of a recorded session means loading it through the existing adapters
— in the GUI (source type Image folder / CSV pointed at the recording, or a
one-click "Use this recording" that fills those paths) and in the CLI
(`--images .../camera/recording/images --timestamp-file .../timestamps.csv`,
`imu-calibrate .../imu/recording/imu.csv`). No new replay engine, no
real-time re-simulation.

---

## 8. Guided GUI integration

### 8.1 Source choices (future state)

- Camera step 1 source type: **Image folder** (existing), **EuRoC dataset**
  (existing), **Live camera** (new).
- IMU step 1 source type: **CSV file** (existing), **Live IMU** (new).

Until a real backend capability is present in the build, the Live options are
**visible but disabled**, with the established disabled-control-plus-tooltip
pattern (see `MSCAL_WITH_NATIVE_FILE_DIALOGS` Browse… behavior): the tooltip
names the missing capability ("Live capture requires a camera backend; not
included in this build"). **At no point does a Live control pretend to
operate hardware** — M8b–M8d ship fake backends for tests only, and the GUI
enables Live controls no earlier than M8e, wired to whatever backends the
build actually has.

### 8.2 Normal operator flow (Live camera; Live IMU is the same shape)

1. Select source type **Live camera**.
2. Select a device (discovery list when `supports_device_discovery`,
   otherwise a typed device string with validation).
3. Configure (resolution / pixel format / rate as capabilities allow) and
   **Open** — GUI shows negotiated actual values.
4. **Preview** — live image (decimated) / live six-axis strip chart, plus
   delivered/dropped counters and rate estimate.
5. **Start recording** — status shows duration, frame/sample count, drop
   counters, writer lag, disk usage.
6. **Stop recording** — finalize; readiness summary appears (counts, rate,
   drops, timestamp policy, eligibility verdict from §7.5).
7. **Continue** — the recording is handed to the existing guided flow
   (dataset preview → detect → … or CSV inspect → calibrate), unchanged.

### 8.3 States, errors, reconnect, Advanced

- Panel state mirrors the source lifecycle (§3); every state shows *why*
  (e.g. Stopping: "waiting for writer to drain, 12 frames queued").
- Error states are sticky with a plain-language message and one primary
  recovery action (**Reset**). Disconnect during recording surfaces
  "recording kept as partial" explicitly.
- Reconnect is manual (Reset → Open) until a backend advertises
  `supports_reconnect`.
- **Advanced** (collapsed, consistent with M7c/M7d): queue sizes, preview
  rate, manifest inspection, raw counter readout. Guided defaults win unless
  the operator explicitly overrides — the M7d precedence rule.
- Session persistence: live-source settings (source type, device string,
  configured options) become an optional additive block in the existing
  guided state blocks of `mscal.gui_session.v1`. Legacy sessions load
  unchanged. Runtime state (lifecycle, counters) is never serialized.
- Headless smoke: fake-backend flags (e.g. `--smoke-exit-after-live-record`,
  M8e) follow the existing pre-render-loop smoke pattern.

---

## 9. Backend boundary and capability model

Each backend reports a small static capability set at open time:

```text
LiveSourceCapabilities
  has_device_timestamps       bool
  has_synchronized_timestamps bool   # PTP-class; none planned
  has_exposure_control        bool   # camera
  has_gain_control            bool   # camera
  has_sample_rate_config      bool   # imu
  has_device_discovery        bool
  has_recording_metadata      bool   # exposure/gain per frame etc.
  has_reconnect               bool
```

The GUI derives control availability from capabilities (absent capability →
hidden or disabled-with-tooltip control); the recorder derives the timestamp
policy (§5.2) and metadata columns from them. Build-level presence of any
backend at all is a `CapabilityRegistry` string (proposed:
`live_camera_backend`, `live_imu_backend`, plus `live_source_fakes` for test
builds), following the existing `MSCAL_WITH_*` + capability pattern.

Likely future backend categories (documented for shape only; **no vendor SDK
commitment in M8a**, selection happens in M8f/M8g):

| Category | Example | Notes |
|---|---|---|
| Generic video backend | V4L2 / OpenCV VideoCapture | Broad device coverage, weak timestamps (host-time policy) |
| Camera vendor SDK | industrial camera SDKs | Device timestamps, exposure/gain control; heavier dependency — must stay optional (vcpkg feature / `MSCAL_WITH_*`) |
| Serial IMU | CSV/binary-over-serial | Host-receive timestamps unless the protocol carries device time |
| UDP IMU | vendor UDP packet streams | Same timestamp caveats; packet seq → drop accounting |
| IMU vendor SDK | vendor libraries | Same optional-dependency rule |

All categories implement the same source interface + capability report; the
architecture stays backend-neutral.

---

## 10. Threading and shutdown

- **Acquisition thread:** owned by the live source; created in `start()`,
  joined in `stop()`/`close()`. It is the only thread touching the device
  read API.
- **Recording writer thread:** owned by the recorder; consumes the recording
  queue, performs all file I/O. Encoding PNG at 30 fps is the known heavy
  cost — writer lag metrics (§6) exist precisely for it.
- **GUI thread:** never calls a blocking device or file API for live capture.
  It reads snapshots (latest preview slot, counter values, lifecycle state)
  via cheap synchronized reads, and sends commands (open/start/stop/reset) as
  non-blocking requests. The existing *synchronous CLI execution hooks*
  remain as they are for Detect/Calibrate; they are bounded user-initiated
  runs and already documented as blocking prototypes — live acquisition must
  never be added to that pattern.
- **Message passing:** commands GUI→source, events source→GUI (state changes,
  errors, warnings) through queues owned by the workbench; events are drained
  once per render frame.
- **Error reporting:** acquisition/writer errors set the sticky source error
  state and emit an event; no thread throws across a boundary.
- **Stop timeout:** `stop()` waits a bounded time (proposed 5 s) for the
  acquisition thread to exit a blocking read (backends must support an
  unblocking close or read timeouts — an M8f/M8g backend selection
  criterion). Timeout ⇒ Error state with diagnostics; the writer still drains
  and finalizes partial.
- **Application shutdown:** workbench shutdown = request stop on all sources
  → join with timeout → drain writers → finalize manifests → destroy sources
  → exit. Destruction order (sources before queues before workbench state)
  prevents use-after-free; the acquisition thread is always joined before the
  objects it references are destroyed.

---

## 11. Testing strategy

Deterministic fakes are the primary seam: `FakeLiveCameraSource` /
`FakeLiveImuSource` (M8b) generate scripted envelopes (fixed pattern images /
synthetic IMU traces) with scriptable faults, and implement the full
interface + capability report.

| Scenario | Seam | Level |
|---|---|---|
| Lifecycle transitions incl. illegal-call idempotence | fake sources | unit |
| Timestamp regression / repeat repair + counters + `suspect` flag | fake with scripted bad timestamps | unit |
| Device disconnect mid-capture → Error + partial finalize | fake fault injection | unit / integration |
| Queue overflow → newest-drop + exact counter accounting | fake producing faster than a throttled consumer | unit |
| Recording writer slowdown → lag metric, warning, then counted drops | throttled fake writer sink | integration |
| Dropped-data accounting = filename seq gaps = manifest summary | fake + real writer to tmp dir | integration |
| Partial recording recognized and inspectable | kill/interrupt scripted stop | integration |
| Replay compatibility: recording loads via existing image_folder/csv adapters and passes preflight | fake capture → real adapters | **E2E (the keystone test)** |
| Recorded session → detect → calibrate produces valid artifacts | fake capture → existing CLI | E2E |
| Headless smoke (`--smoke-exit-after-live-*`) | fakes in GUI binary | E2E, CI-safe |
| Shutdown while capturing (join, drain, finalize, no leak/UAF) | fakes + TSan/ASan builds | integration |
| Real device open/capture/timestamps/disconnect | actual hardware | **manual hardware validation** (M8f/M8g run docs) |

CI constraint: all unit/integration/E2E tests above run with fakes only —
no test may require hardware, a display (beyond existing desktop-dev GUI test
patterns), or network.

---

## 12. Implementation roadmap

Each wave is bounded, lands on green desktop-dev + system-deps suites, and
stops rather than expands scope.

| Wave | Scope | Prerequisites | Expected production files | Validation | Stop conditions |
|---|---|---|---|---|---|
| **M8b** | **Done** — shared live-source contracts (envelopes, lifecycle, capabilities, counters, timestamp selection, bounded delivery, manifest model) + deterministic fake Camera/IMU sources; see §15 | M8a merged design | `sources/live_common/` + `sources/live_fakes/` libraries; **no GUI, no recording** | unit tests for lifecycle/envelopes/fakes; suites green | any need to touch adapters/common contracts |
| **M8c** | **Done** — live Camera recording pipeline: writer thread, images/ + timestamps.csv + atomically finalized manifest, keystone image-folder replay E2E; see §16 | M8b | `sources/live_recording/` camera recording session | integration + keystone replay E2E (recording loads via image_folder adapter) | any artifact/session schema change; any GUI wiring |
| **M8d** | **Done** — live IMU recording pipeline: writer thread, canonical imu.csv + atomically finalized manifest, keystone imu_csv replay E2E; see §17 | M8b (parallel to M8c) | imu recorder component in `sources/live_recording/` | integration + keystone replay E2E (recording loads via imu_csv adapter) | any artifact/session schema change; any GUI wiring |
| **M8e** | **Done** — guided GUI capture integration: Live source options gated on the fake capability, lifecycle panel, preview, record/stop, readiness handoff, session fields, headless + Xvfb smoke flags; see §18 | M8c + M8d | guided workflow + panels + session loader/writer additions | GUI unit/E2E with fakes; Xvfb visual pass; suites green | controls that would appear functional without a backend |
| **M8f** | **Done** — first real Camera backend: OpenCV `cv::VideoCapture`, a generic smoke-test backend; see §19 | M8e | `sources/live_opencv/` + GUI wiring | manual hardware validation run doc + all fake-based suites | SDK licensing/packaging conflicts; unbounded read APIs (no stop timeout support) |
| **M8g** | **Done** — first real IMU backend: POSIX serial (UART), selected by repository/hardware transport audit; see §20 | M8e (parallel to M8f) | `sources/live_serial_imu/` + GUI wiring | manual hardware validation run doc (no hardware attached) + all fake-based suites | UDP/vendor-SDK evidence found; ROS2 runtime dependency needed |
| **M8h** | **Done** — Basler pylon production Camera backend (`CInstantCamera`), the industrial/PTP-capable backend §9 reserves; validated against pylon's camera emulator (no hardware attached); see §21 | M8f | `sources/live_basler_pylon/` + GUI wiring | emulator-backed unit/e2e + manual hardware validation run doc (no hardware) + all fake/OpenCV suites | installed pylon API/hardware evidence insufficient to implement without inventing behavior |
| **M8i** | Live-source hardware-validation & release prep: end-to-end hardware calibrations, device-timestamp/PTP timing validation, docs, operator guide, defaults tuning (queue sizes, thresholds) | M8f + M8g + M8h | docs, thresholds, polish only | full manual validation campaign on real hardware; suites green | any discovered need for schema or math changes (new design wave instead) |

The M8c/M8d split (camera vs IMU recording) mirrors the M6h/M6i precedent of
separate camera and IMU tracks and keeps each diff reviewable; repository
evidence (fully separate camera/IMU adapter and GUI paths) supports it.

---

## 13. Risk register

| Risk | Impact | Mitigation |
|---|---|---|
| PNG encoding can't sustain camera rate | recording drops | writer lag metric + overload warning before drops; drop accounting visible; resolution/rate guidance in GUI; format alternatives are an M8h tuning question, not a schema change |
| Backend read APIs that can't be unblocked | stop timeout → Error | make unblockable reads a hard backend selection criterion (M8f/M8g) |
| Vendor SDK dependency creep | build fragility | optional `MSCAL_WITH_*` + vcpkg feature + capability string; generic backend category as fallback |
| Device timestamps worse than host time | misleading data | timestamp policy is explicit, validated, and recorded; `suspect` flag + GUI warning |
| Scope creep toward streaming calibration | broad rewrite | record-then-calibrate is a hard boundary; adapters remain the only consumer contract |
| GUI thread blocking regressions | frozen UI | §10 rules; TSan-enabled integration tests; capture-time code never reuses the synchronous CLI-hook pattern |
| Partial recordings mistaken for complete | bad calibrations | manifest `status` + eligibility gate + explicit GUI verdict |
| `/tmp` disk exhaustion during recording | failed session | disk headroom check at start + writer error path; documented operator guidance |

---

## 14. Non-goals (M8a)

- No production live Camera or IMU backend, no hardware SDK dependency, no
  device discovery implementation.
- No acquisition threads, recording implementation, or live-capture GUI
  controls in production code in this wave.
- No GUI controls pretending to operate live hardware in any wave.
- No PTP implementation, no Camera–IMU synchronization, no Camera–IMU
  extrinsic or temporal calibration.
- No stereo, camera-pair, rig, or multi-camera support.
- No calibration-math changes, no detector changes, no CLI incompatibility,
  no artifact-schema migration, no broad refactor.

---

## 15. Implementation status — M8b (implemented)

M8b implemented the foundational layer of this design. Validation record:
[`../manual_validation/runs/m8b_live_source_contracts_and_fake_backends.md`](../manual_validation/runs/m8b_live_source_contracts_and_fake_backends.md).

### 15.1 What exists in code now

| Design element | Implementation |
|---|---|
| Lifecycle state machine (§3) | `sources/live_common/.../live_source_state.hpp` — `LiveSourceState` + `is_legal_live_source_transition()`; enforced per operation by sources with structured `Status` errors for illegal requests |
| Timestamp terminology + selection (§5) | `live_timestamp.hpp` — `LiveClockDomain`, `LiveTimestampSource`, `LiveTimestampSelector` with sync > device > host precedence, repeat/regression detection, monotonic repair (previous + nominal interval), int64 overflow clamping, and per-run anomaly counters. Originals are never overwritten; the repaired value, original value, repair flag, anomaly kind, and reason are all retained |
| Bounded delivery (§6, recording path) | `live_delivery.hpp` — `BoundedDeliveryQueue<T>`: fixed capacity, reject-newest when full, non-blocking producer, deterministic FIFO, counted overflow/closed rejections, close() drains remaining items |
| Preview/advisory seam (§6, lossy paths) | `live_delivery.hpp` — `LatestValueSlot<T>`: never blocks, replacement counted; each source exposes an independent preview slot and advisory slot so neither can backpressure or corrupt recording |
| Camera contract + envelope (§2, §4) | `live_camera_source.hpp` — `ILiveCameraSource`, `LiveCameraFrame` (immutable shared payload, seq, device/host/sync + selected timestamps, status flags, clock domain, optional exposure/gain, backend-loss field), `LiveCameraSourceConfig`, `LiveCameraCapabilities` |
| IMU contract + envelope (§2, §4) | `live_imu_source.hpp` — `ILiveImuSource`, `LiveImuSample` (canonical rad/s and m/s² at the envelope boundary, same timestamp fields), `LiveImuSourceConfig`, `LiveImuCapabilities` |
| Loss accounting (§6) | `live_source_stats.hpp` — `LiveSourceStats` with separate counters: received, recording accepted / rejected-overflow / rejected-invalid / rejected-closed, preview and advisory published/replaced, sequence gaps, timestamp repeated/regressed/repaired/overflow, backend-reported drops. No single ambiguous "dropped" count exists |
| Source manifest (§7) | `live_source_manifest.hpp/.cpp` — `mscal.live_source_manifest.v1` model, byte-deterministic serializer, parser/loader with schema and enumeration validation. Additive: no existing schema changed. Atomic on-disk finalization ships with the recording writers (M8c/M8d) |
| Fake backends (§11) | `sources/live_fakes/` — `FakeLiveCameraSource` / `FakeLiveImuSource`: permit-stepped deterministic production (scripted clocks, no wall time), injected sequence gaps, timestamp repeats/regressions, backend-reported drops, invalid payloads/samples, disconnects, open/start failures, queue-overflow scenarios, stop-while-capturing, leak-free destruction |
| Tests | `tests/unit/test_live_*` — six suites covering the full M8b threading/shutdown matrix (lifecycle, illegal transitions, idempotent stop/close, disconnect + reset recovery, overflow, gap/drop attribution, precedence and repair, no delivery after shutdown, recording/preview independence, manifest round-trip) |

### 15.2 Behavior notes fixed by M8b

- **Delivery is queue/slot based, not callback based.** "No callback after
  shutdown" is realized as: stop() joins the acquisition thread, so no
  push/publish can occur after stop() returns; close() additionally closes
  the recording queue (late pushes would be counted, not silent).
- **stop() and close() are idempotent from every state**; a source in Error
  stays in Error until an explicit reset() (Error → Configured), which
  requires a retained configuration and starts a fresh accounting run.
- **Reject-newest confirmed** as the recording overflow policy: tests pin
  that the oldest contiguous history is preserved and every rejection is
  counted.
- **Fakes live in `sources/live_fakes/`** (a small always-built library)
  rather than under `tests/`, so M8e can later gate dev-build GUI capture on
  the fake backends without moving code. Only unit tests link them today.

### 15.3 Still provisional / not implemented

- Queue capacities (camera 64 frames, IMU 16384 samples), the repair
  interval defaults, and the 5 s stop timeout remain **provisional policy
  defaults** — no hardware validation has occurred, and the stop timeout is
  not yet exercised because fakes stop deterministically.
- No recording writers, no on-disk dataset layout, no atomic manifest
  finalization (M8c/M8d), no GUI integration or capture smoke flags (M8e),
  no real backends or device discovery (M8f/M8g), no capability-registry
  build flags for live backends (added when a real backend exists).
- The advisory seam delivers envelopes only: no target detection, no M7b
  preflight execution, no provisional calibration, no Allan analysis runs
  during capture anywhere in M8b–M8h.

---

## 16. Implementation status — M8c (implemented)

The live Camera recording pipeline exists. Validation record:
[`../manual_validation/runs/m8c_live_camera_recording_pipeline.md`](../manual_validation/runs/m8c_live_camera_recording_pipeline.md).

### 16.1 Recording flow

`CameraRecordingSession` (`sources/live_recording/`) consumes the
loss-sensitive recording queue of an `ILiveCameraSource` on a dedicated
writer thread and materializes exactly the §7 layout:

```text
<recording_dir>/                    # by convention …/camera/recording
  images/frame_<seq10>_<selected_ns>.png
  timestamps.csv                    # header: filename,timestamp_ns
  source_manifest.yaml              # mscal.live_source_manifest.v1
```

- Filenames are seq-prefixed (zero-padded to 10) so lexicographic order ==
  capture order for the image_folder adapter, with the selected timestamp
  as an audit suffix.
- The sidecar uses the exact `filename` + `timestamp_ns` header the
  existing sidecar parser consumes; rows are appended (and flushed) only
  AFTER the image file exists, so no row ever references a missing image.
  Values are the selected/normalized timestamps (monotonic; repairs are
  visible in the manifest counters). Original device/host/sync values stay
  on the envelopes and are summarized in the manifest.
- Encodable formats: Gray8, Bgr8, Rgb8 (RGB→BGR converted for PNG via the
  existing OpenCV imgcodecs dependency, private to the recorder). Any
  other format is a structured writer failure — never silent
  reinterpretation.
- Acquisition/recording lifecycles stay separate: the session never
  configures, opens, or owns the source; the writer owns no backend and
  runs no detector, preflight, or calibration logic.

### 16.2 Manifest lifecycle and the partial-recording guarantee

- `start()` refuses a directory that already contains recording data (an
  existing — even partial — recording is never deleted or overwritten) and
  writes a `status: recording` manifest atomically before capture.
- `stop_and_finalize()` (idempotent): stop source → close queue → writer
  drains at most queue-capacity items → join → validate dataset (image
  files == sidecar rows == writer-written count) → atomically (tmp +
  rename) write the final manifest with full counters, the writer block
  (`writer_consumed`, `items_written`, `invalid_payloads`,
  `encode_failures`, `sidecar_failures`), and the recording window.
- Final states: `complete` (clean stop, validation passed), `partial`
  (source ended in Error — e.g. disconnect — or validation mismatch),
  `failed` (writer aborted on an encode/sidecar failure; the manifest
  schema gained the additive `failed` status for this). **Guarantee:** a
  crash or interrupted finalization leaves `status: recording` on disk —
  never a false `complete` — and partial image data plus matching sidecar
  rows remain inspectable. On a sidecar row failure the orphan image is
  removed so images and rows agree even on failure paths.

### 16.3 Replay compatibility (keystone, tested)

`FakeLiveCameraSource → CameraRecordingSession → image_folder adapter
(timestamp_source=sidecar_csv) → build_camera_diagnostics` runs as a unit
E2E (`unit_live_camera_recording_replay`): frame count, capture order,
nanosecond timestamps, dimensions, and exact pixel bytes all survive the
round trip, monotonicity holds after M8b repairs, and no replay-only
adapter exists. Failure-matrix coverage (`unit_live_camera_recording`):
zero-frame stop, queued-frame drain, directory collision, disconnect →
partial, overflow attribution, writer-side invalid payloads, unencodable
formats, image/sidecar write failures, interrupted finalization, repeated
finalize, and destruction while recording.

### 16.4 Still provisional / next boundaries

- Stop is bounded by draining a bounded queue; the provisional M8a 5 s
  acquisition stop timeout concerns real device reads and remains
  unimplemented/unvalidated until M8f. Queue capacities remain provisional
  policy defaults.
- Session-name sanitization and choosing `/tmp/mscal/<session>/camera/
  recording` stay with the GUI layer (M8e); the recorder takes an explicit
  directory.
- M8d: IMU recording pipeline (canonical `imu.csv` + manifest, imu_csv
  replay E2E). M8e: guided GUI capture integration and headless capture
  smoke flags. No GUI, IMU-recording, or real-backend work happened in
  M8c.

---

## 17. Implementation status — M8d (implemented)

The live IMU recording pipeline exists. Validation record:
[`../manual_validation/runs/m8d_live_imu_recording_pipeline.md`](../manual_validation/runs/m8d_live_imu_recording_pipeline.md).

### 17.1 Recording flow

`ImuRecordingSession` (`sources/live_recording/`) consumes the
loss-sensitive recording queue of an `ILiveImuSource` on a dedicated writer
thread and materializes exactly the §7 layout:

```text
<recording_dir>/                    # by convention …/imu/recording
  imu.csv                           # timestamp_ns,wx,wy,wz,ax,ay,az,
                                     # device_timestamp_ns
  source_manifest.yaml              # mscal.live_source_manifest.v1
```

- The CSV header is written up front so even a zero-sample recording is
  well-formed; rows are appended (and flushed) directly from the writer
  thread as samples are consumed — there is no separate sidecar file the
  way Camera has images + `timestamps.csv`, since one IMU sample already
  is one self-contained row.
- `timestamp_ns` is the M8b-selected/repaired session time (rad/s and m/s²
  units are never reinterpreted); values are formatted with `%.17g`, which
  round-trips an IEEE-754 double exactly, so a replayed sample is
  bit-identical to the recorded one. `device_timestamp_ns` is an additive
  audit column carrying the original `t_device_ns` (blank when the backend
  provided none) — the existing imu_csv adapter already tolerates and
  ignores unrecognized columns, so this per-sample audit trail needed no
  adapter or schema change (§5.4).
- Acquisition/recording lifecycles stay separate: the session never
  configures, opens, or owns the source; the writer owns no backend and
  runs no Allan analysis, calibration, or noise-model logic.

### 17.2 Manifest lifecycle and the partial-recording guarantee

- `start()` refuses a directory that already contains `imu.csv` or
  `source_manifest.yaml` (an existing — even partial — recording is never
  deleted or overwritten) and writes a `status: recording` manifest
  atomically before capture.
- `stop_and_finalize()` (idempotent): stop source → close queue → writer
  drains at most queue-capacity items → join → validate dataset (csv data
  rows == writer-written count) → atomically (tmp + rename) write the final
  manifest with full counters, the writer block (`writer_consumed`,
  `items_written`, `invalid_payloads`, `encode_failures`,
  `sidecar_failures`), and the recording window. The writer block is
  reused byte-for-byte from M8c: IMU maps a non-finite writer-side
  rejection onto `invalid_payloads` and a CSV write/flush failure onto
  `sidecar_failures`; `encode_failures` stays 0 (there is no
  unencodable-format concept for six doubles).
- Final states: `complete` (clean stop, validation passed), `partial`
  (source ended in Error — e.g. disconnect — or validation mismatch),
  `failed` (writer aborted on a CSV write failure). **Guarantee:** a crash
  or interrupted finalization leaves `status: recording` on disk — never a
  false `complete` — and partial CSV rows remain inspectable and loadable
  by the existing imu_csv adapter, since the header row is always flushed
  before the manifest is written.

### 17.3 Replay compatibility (keystone, tested)

`FakeLiveImuSource → ImuRecordingSession → imu_csv adapter
(load_imu_dataset) → canonical ImuDataset` runs as a unit E2E
(`unit_live_imu_recording_replay`): sample count, capture order,
nanosecond timestamps, exact deterministic gyro/accel values, canonical
unit inference (`ns`), and monotonicity after an M8b timestamp repair all
survive the round trip; a host-only timestamp policy (no device
timestamps at all) round-trips as well, and no replay-only adapter exists.
Failure-matrix coverage (`unit_live_imu_recording`): zero-sample stop,
queued-sample drain, directory collision, disconnect → partial, overflow
attribution, writer-side non-finite sample, CSV write failure, interrupted
finalization, repeated finalize, and destruction while recording.

A manual (uncommitted, non-automated) check additionally confirmed that a
recording produced by this pipeline is a fully valid `imu-calibrate` input:
the unmodified CLI produced `passed_with_warnings` Allan artifacts from a
recorded, seeded-noise dataset under the `relaxed` quality profile — see
the validation record for detail and for why this was not made an
automated test (`FakeLiveImuSource`'s deterministic ramp is not
statistically meaningful Allan input, and fabricating a noise model for
test coverage is out of scope, mirroring the M8c precedent of not
fabricating detectable calibration targets).

### 17.4 Still provisional / next boundaries

- Stop is bounded by draining a bounded queue; the provisional M8a 5 s
  acquisition stop timeout concerns real device reads and remains
  unimplemented/unvalidated until M8g. Queue capacity (16384 samples)
  remains a provisional policy default.
- Session-name sanitization and choosing `/tmp/mscal/<session>/imu/
  recording` stay with the GUI layer (M8e); the recorder takes an explicit
  directory, mirroring the Camera-side M8c boundary.
- M8e: guided GUI capture integration and headless capture smoke flags for
  both Camera and IMU. No GUI or real-backend work happened in M8d.

---

## 18. Implementation status — M8e (implemented)

The guided GUI live-capture integration exists. Validation record:
[`../manual_validation/runs/m8e_guided_gui_live_capture_integration.md`](../manual_validation/runs/m8e_guided_gui_live_capture_integration.md).

### 18.1 Capability gating

`core/.../capability_registry.hpp` gained `kLiveCameraFakes`/`kLiveImuFakes`,
enabled by `CapabilityRegistry::from_build()` whenever `MSCAL_WITH_GUI` is on
(the fake libraries are dependency-free and already always linked into the
GUI target; no new `MSCAL_WITH_*` option was introduced). `gui/workbench/
camera_live_capture.cpp` / `imu_live_capture.cpp` expose
`camera_live_capture_available()` / `imu_live_capture_available()`; the
Guided source-type combo uses the existing `draw_action_button`
disabled+tooltip idiom (the same one `native_file_dialog` uses) when the
capability is absent. Every fake-backed control is labeled "(fake)" /
"fake/test source" in the UI — no control anywhere claims to operate real
hardware, per §8.1's hard rule. `kLiveCameraFakes`/`kLiveImuFakes` are
deliberately separate from the `live_camera_backend`/`live_imu_backend`
capability names §9 reserves for a real backend (M8f/M8g).

### 18.2 Guided source-type integration

Camera Guided mode gained a third `data_source_type` value, `"live_camera"`
(`camera_data_source_panel.cpp`'s Source-type combo); IMU Guided mode
gained a `data_source_type` field it did not have before (`"csv"` |
`"live_imu"`, `imu_raw_preview.cpp`). Selecting the Live option swaps the
file/CSV controls for `draw_camera_live_capture_section()` /
`draw_imu_live_capture_section()` — Configure, Open, Start Recording, Stop
Recording, Reset, the full M8b lifecycle state, `{Camera,Imu}
RecordingState`, duration, and the complete M8b/c/d counter set (received,
accepted, overflow/invalid rejected, written, sequence gaps, backend loss,
timestamp anomalies/repairs, preview published/replaced). Preview is
metadata-only — latest frame dimensions/format/seq for Camera, latest
gyro/accel values for IMU — polled from `preview_slot()` once per frame; no
new texture-upload pipeline, no target detection, no Allan calculation, no
provisional calibration.

`ManagedCameraWorkspace`/`ManagedImuWorkspace` each gained a `.recording`
field (`…/camera/recording`, `…/imu/recording`), reusing the existing
managed-workspace + `sanitize_session_component()` convention exactly —
no parallel workspace model.

### 18.3 Non-blocking design

`camera_live_capture.cpp`/`imu_live_capture.cpp` own a
`FakeLive{Camera,Imu}Source` + `{Camera,Imu}RecordingSession` behind
non-blocking commands. Every per-frame GUI read is a cheap synchronized
snapshot (`state()`, `stats()`, `preview_slot().take()`); `Configure`/
`Open`/`Start Recording` never block. `Stop Recording` calls
`stop_and_finalize()` — a bounded, user-initiated drain+join (queue-capacity
bounded, not real-time bounded), exactly like the M8c/M8d writer threads it
joins; it is not invoked from the per-frame render path. This deliberately
does **not** follow the existing synchronous CLI-execution-hook pattern
(`camera_detector_execution.cpp` et al.), which freezes the whole app for
the duration of a subprocess — live capture is user-controlled and
open-ended, so it cannot use that pattern.

Three deterministic, wall-clock-free fake profiles exercise the full
lifecycle: **normal** (clean finalize), **disconnect** (backend `Error`
mid-capture → `Partial`), **overflow** (recording queue overflow before the
writer attaches — frames still reach preview independently, but the writer
only sees whatever remained in the bounded queue). The Overflow profile's
"produce fully, then attach the writer" sequencing needs one bounded,
finite `wait_for_production_end()` call before attaching — a wait on a
fully scripted, wall-clock-free fake (never a real device or disk I/O), the
same technique `sources/live_recording`'s own unit tests already use
instead of an arbitrary sleep.

### 18.4 Finalization handoff

On a **complete** Camera recording, the panel calls the existing
`scan_camera_dataset()` (extended with an optional sidecar-timestamp
overload — default arguments preserve its prior behavior exactly for every
existing call site) pointed at the recording's `images/` +
`timestamps.csv`, then flips `data_source_type` back to `"image_folder"`;
the operator continues through the unmodified Detect → M7b Preflight →
Calibrate → M7a Results flow. On a **complete** IMU recording, the panel
calls the existing `preload_imu_data_source()` on the recording's
canonical `imu.csv` (already adapter-recognized column names, no
normalization needed) and flips `data_source_type` back to `"csv"`;
Calibrate → Allan/Noise Results is unchanged. Neither auto-runs
calibration. **Partial**/**Failed** recordings show their status and last
error, are never hand off, and are never overwritten (the underlying
`start()` collision refusal from M8c/M8d is unchanged).

### 18.5 Session persistence

`GuidedCameraWorkflowState`/`GuidedImuWorkflowState` each gained one
additive optional-with-default string field —
`live_camera_fake_profile`/`live_imu_fake_profile` (`"normal"` default) —
plus IMU's new `data_source_type`. `session_file_loader.cpp`/
`session_file_writer.cpp` read/write them with the same
default-when-absent pattern every other guided field already uses, so
legacy session files without these keys still load unchanged. Only
configuration is persisted; the live controller (the `FakeLive*Source` +
`*RecordingSession` objects and their threads) is a separate,
non-serialized runtime singleton, so a reloaded session — regardless of
its saved `data_source_type` — always starts torn down (Unconfigured, no
thread, no open handle). This satisfies the architecture's rule that
Capturing state is never serialized (§8.3) by construction, not by a
reload special-case.

### 18.6 Headless and Xvfb validation

`apps/mscal_gui/main.cpp` gained `--smoke-exit-after-live-camera-record` /
`--smoke-exit-after-live-imu-record` (`--live-capture-output-dir`,
`--live-capture-fake-profile`) — an in-process fake capture + manifest
check before any GLFW call, following the existing
`--smoke-exit-after-imu-calibrate` shape exactly. `--guided-camera-source-
type` / `--guided-imu-source-type` preset the Guided source-type combo for
interactive/screenshot runs; `--live-capture-autorun` additionally drives
Configure → Open → Start Recording → (bounded wait) → Stop Recording
against the same shared panel state before the first frame renders, so
Xvfb screenshots can show a post-finalize handoff state deterministically,
with no manual timing and no GUI interaction.

### 18.7 Still provisional / next boundaries

- Real hardware backends remain unimplemented (M8f Camera, M8g IMU); the
  `kLiveCameraFakes`/`kLiveImuFakes` capability split leaves room for
  `live_camera_backend`/`live_imu_backend` to be introduced independently.
- The managed workspace ties 1:1 to session name, so re-running a Live
  capture at the same session name after a prior finalized recording
  correctly refuses to overwrite (M8c/M8d behavior, unchanged); operators
  choose a new session name to record again, exactly as the file-based
  workflow already requires.
- No live raw-preview pixel rendering, no capture-time target detection, no
  online Allan calculation, no provisional calibration — all explicitly
  deferred, matching the M8b–M8e roadmap.

---

## 19. Implementation status — M8f (implemented)

The first real live Camera backend exists: OpenCV `cv::VideoCapture`.
Validation record:
[`../manual_validation/runs/m8f_opencv_camera_backend.md`](../manual_validation/runs/m8f_opencv_camera_backend.md).

### 19.1 Scope and capability

`OpenCvLiveCameraSource` (`sources/live_opencv/`) is the §9 "generic video
backend" category: broad device coverage via `cv::VideoCapture`, weak
(host-only) timestamps. It is explicitly **not** the industrial
Basler/pylon backend §9 also names — no device discovery, no PTP, no
hardware trigger, no exposure/gain control. `kLiveCameraOpenCv`
(`"live_camera_opencv"`) is a new capability, gated by a new
`MSCAL_WITH_OPENCV_CAMERA_BACKEND` CMake option (default **on**, since
OpenCV `videoio` is already present in every build profile this repo
supports — no new vcpkg feature was needed for the module itself).
Deliberately independent of `MSCAL_WITH_GUI` (unlike `kLiveCameraFakes`),
so the backend and its tests build and run in `system-deps` too; the GUI
exposes the option only when both `kLiveCameraOpenCv` and `kGui` are
present.

### 19.2 Backend implementation

Satisfies the exact M8b `ILiveCameraSource` contract and lifecycle state
machine, so the existing GUI lifecycle-button logic and
`CameraRecordingSession` work unchanged. Device selector convention
(`LiveCameraSourceConfig::device`): an all-digit string opens a camera
index; any other string is a path, including an OpenCV image-sequence
pattern (`frame_%d.png`) opened through the imgcodecs-backed `CAP_IMAGES`
reader — no ffmpeg/gstreamer dependency, and the deterministic path
automated tests use instead of requiring physical hardware. Frames are
validated as `Bgr8` (`CV_8UC3`) or `Gray8` (`CV_8UC1`); anything else is a
counted rejection, never a silent reinterpretation. The public header has
no OpenCV types (PIMPL), matching `backends/opencv_intrinsics` and
`backends/opencv_detectors`.

Timestamps are always host `CLOCK_MONOTONIC` receive time —
`t_device_ns` is always absent and `device_clock_domain` is always `None`;
this backend never claims a device or synchronized timestamp it cannot
actually provide (§5.2's `host` fallback policy, honestly applied). A
video file's end-of-stream and a camera read failure are indistinguishable
through `cv::VideoCapture`'s portable API, so both simply end production —
mirroring `FakeLiveCameraSource`'s finite-script completion rather than
fabricating a disconnect this backend cannot detect: the lifecycle stays
Capturing until the caller calls `stop()`, which then finalizes a
**complete** recording. No exception ever escapes the acquisition thread
(`cv::Exception` is caught around both `open()` and `read()`).

### 19.3 Threading, shutdown, and the one open stop-timeout gap

A dedicated acquisition thread owns the (potentially blocking)
`cv::VideoCapture::read()` call; `stop()`/`close()` are idempotent from
every state, joining that thread. For a real camera, `stop()` is bounded
in practice by at most one in-flight `read()` call (roughly one frame
period for a free-running device) rather than by the provisional M8a 5 s
stop timeout, which **remains unimplemented** — the same gap M8c/M8d
already flagged as deferred to this wave's backend selection. This was
judged not to trigger the roadmap's "unbounded read APIs" stop condition
because a standard UVC webcam's `read()` reliably returns within one frame
period (bounded, not unbounded); it remains an unvalidated assumption
pending real hardware access.

### 19.4 GUI integration and handoff

`gui/workbench/camera_opencv_live_capture.{hpp,cpp}` is a sibling of the
M8e fake panel, not a modification of it. The Camera source combo gained
a fourth entry, "OpenCV Live Camera"; disabled+tooltip when
`kLiveCameraOpenCv` is absent, otherwise a free-text device field plus the
same Configure/Open/Start Recording/Stop Recording/Reset lifecycle and
monitoring counters as the fake panel, plus explicit capability-limitation
text (host timestamps only, no PTP, no hardware trigger, no exposure/gain
control). Finalization handoff reuses the exact same
`scan_camera_dataset("sidecar_csv", ...)` path the fake panel already
uses. `camera_opencv_live_capture.cpp` always compiles into the GUI target
(matching the `native_file_dialog.cpp` pattern): its own top-level `#if
MSCAL_WITH_OPENCV_CAMERA_BACKEND` guards the real implementation, with a
safe stub when the flag is off, so the GUI build never depends on the
backend library existing. `GuidedCameraWorkflowState` gained one additive
session field, `opencv_live_camera_device` (default `"0"`), following the
`live_camera_fake_profile` pattern exactly. `--smoke-exit-after-opencv-
camera-record` and `--guided-camera-source-type live_camera_opencv` +
`--live-capture-autorun` follow the M8e headless/Xvfb hook shapes exactly.

### 19.5 Still provisional / next boundaries

- The bounded-by-one-frame-period `stop()` behavior is implemented but
  unvalidated against real hardware (no physical camera was available for
  this wave); §19.3's stop-timeout gap remains open.
- Resolution negotiation (`CAP_PROP_FRAME_WIDTH`/`HEIGHT`) is best-effort
  and unvalidated against a real device.
- M8g: first real IMU backend (same rules), `live_imu_backend`-style
  capability. No IMU backend, device discovery, PTP/Camera-IMU
  synchronization, provisional Camera calibration, online Allan
  calculation, or broad GUI redesign happened in M8f.

---

## 20. Implementation status — M8g (implemented)

The first real live IMU backend exists: a POSIX serial (UART) reader.
Validation record:
[`../manual_validation/runs/m8g_first_real_imu_backend.md`](../manual_validation/runs/m8g_first_real_imu_backend.md).

### 20.1 Transport selection and evidence

Before choosing a transport, the wave audited the repository and this host
rather than assuming a protocol. Findings: **zero** existing serial/UART
code (no `termios`, no `/dev/tty*` handling, no `libserialport`, no
`boost::asio`) and **zero** UDP/socket code anywhere in the tree; the only
concrete IMU format asset was the `imu_csv` adapter's plain-text CSV
grammar (a file parser, not a hardware transport); this document's own §9
roadmap table names "Serial IMU (CSV/binary-over-serial)" and "UDP IMU" as
unbuilt future categories with no vendor commitment; no ROS/ROS2 code exists
(only doc mentions of keeping ROS adapters out of core); `vcpkg.json` has no
serial or networking library (POSIX `termios`/sockets need no new
dependency either way); and this host has no `/dev/ttyUSB*`/`/dev/ttyACM*`
device, no `pyserial`, and no USB-serial hardware on `lsusb`.

**Decision**: a Serial (UART) backend that reuses the *existing* CSV row
grammar (§7's canonical `imu.csv` columns, and the exact header aliases
`adapters/imu_csv` already recognizes) as its wire format, rather than
inventing a new binary protocol with zero repository evidence. This is the
§9 "Serial IMU" category, made concrete: one header row, then one
newline-terminated CSV row per sample. `adapters/imu_csv` itself is
unmodified; the new backend owns its own equivalent line parser to keep the
change scoped to one module.

### 20.2 Backend implementation

`SerialLiveImuSource` (`sources/live_serial_imu/`) satisfies the exact M8b
`ILiveImuSource` contract and lifecycle state machine, so the existing GUI
lifecycle-button logic and `ImuRecordingSession` work unchanged. Device
selector convention (`LiveImuSourceConfig::device`): `"<path>[@<baud>]"` —
a POSIX character device (`S_ISCHR`) opens a real serial port in raw 8N1
mode at the given baud (default 115200) with `VMIN=0, VTIME=5` (a bounded
0.5 s per-read timeout); a regular file (`S_ISREG`) is read as a
deterministic newline-delimited CSV fixture — the hardware-free path
automated tests use, mirroring `live_opencv`'s `CAP_IMAGES` image-sequence
fixture. A malformed data row is a counted, skipped rejection (never
fatal); a malformed header is a structured `Error` (matching the CSV
adapter's fail-fast behavior). The public header has no POSIX-specific
types (PIMPL), matching `sources/live_opencv`.

Timestamps: the parsed line timestamp is treated as `t_device_ns` with
`device_clock_domain = DeviceEpochUnknown` (the firmware clock's epoch is
not knowable from this backend alone); host `CLOCK_MONOTONIC` receive time
is always also recorded, and selection follows the shared M8b
`LiveTimestampSelector` unchanged. `has_device_timestamps` is honestly
reported `true` because the wire grammar structurally carries a timestamp
column — not because real firmware was validated (none was available).

### 20.3 Threading, shutdown, and an improvement over the M8f stop-timeout gap

A dedicated acquisition thread owns the read call. For a real serial
device, every `read()` is individually bounded by `VTIME=5` (0.5 s), so
`stop()` notices a stop request promptly even on an idle line — tighter
than M8f's OpenCV Camera backend, which is bounded only by one in-flight
frame-period read. A negative `read()` distinguishable as a real device
error (not `EAGAIN`/`EWOULDBLOCK`/`EINTR`) transitions `Capturing ->
Error`, matching §3 — something the OpenCV backend's `cv::VideoCapture`
API cannot do since it can't distinguish a real failure from EOF. The
provisional M8a full 5 s stop-timeout *policy value* is still not
literally implemented, and none of this is validated against real
hardware; it remains a documented, unvalidated assumption pending device
access (see the validation record's "Manual hardware validation" section).

### 20.4 GUI integration and handoff

`gui/workbench/imu_serial_live_capture.{hpp,cpp}` is a sibling of the M8e
fake panel and the M8f OpenCV Camera panel, not a modification of either.
The IMU source combo gained a third entry, "Serial Live IMU"; disabled+
tooltip when `kLiveImuSerial` is absent, otherwise a free-text device field
plus the same Configure/Open/Start Recording/Stop Recording/Reset lifecycle
and monitoring counters as the fake panel, plus explicit
capability-limitation text. Finalization handoff reuses the exact same
`preload_imu_data_source(...)` path the fake panel already uses.
`GuidedImuWorkflowState` gained one additive session field,
`serial_live_imu_device` (default `"/dev/ttyACM0"`), following the
`opencv_live_camera_device` pattern exactly.
`--smoke-exit-after-serial-imu-record` and `--guided-imu-source-type
serial_imu` + `--live-capture-autorun` follow the M8f headless/Xvfb hook
shapes exactly.

### 20.5 Still provisional / next boundaries

- The 0.5 s per-read bound is implemented but unvalidated against real
  hardware; whether firmware-supplied timestamps are plausible enough for
  `has_device_timestamps = true` to be a good default in practice is
  unknown until a real device is available.
- Baud-rate mapping covers 9600-921600; an unlisted rate is a structured
  failure, unvalidated against real hardware.
- No UDP IMU backend, no vendor SDK, no device discovery, no
  Camera-IMU synchronization, no PTP, no provisional calibration, no online
  Allan calculation, and no broad GUI redesign happened in M8g.
- M8h: Basler pylon production Camera backend (§21). M8i: live-source
  hardware-validation and release prep once Camera and/or IMU hardware
  becomes available.

---

## 21. Implementation status — M8h (implemented)

The Basler pylon production live Camera backend exists: the industrial,
PTP-capable single-Camera backend §9 reserves, distinct from the M8f generic
OpenCV smoke-test backend. Validation record:
[`../manual_validation/runs/m8h_basler_pylon_camera_backend.md`](../manual_validation/runs/m8h_basler_pylon_camera_backend.md).

### 21.1 SDK dependency and capability

`PylonLiveCameraSource` (`sources/live_basler_pylon/`) drives one Basler
device through the pylon SDK's `CInstantCamera` grab loop and feeds the
unchanged M8c `CameraRecordingSession` -> image_folder -> guided Camera
calibration path. `kLiveCameraBaslerPylon` (`"live_camera_basler_pylon"`) is
gated by `MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND`, **default OFF** — pylon is
a proprietary, installer-only SDK discovered as a SYSTEM dependency
(`cmake/Modules/FindPylonSdk.cmake`, honoring `$PYLON_ROOT`/`/opt/pylon`),
NOT a vcpkg port. `cmake/Capabilities.cmake` auto-disables the flag with a
warning when the SDK is absent, so the repository still configures and builds
on a host without pylon (the resolved flag feeds both the C++ capability
macro and the build gating, so the capability can never claim a backend that
was not built). Independent of `MSCAL_WITH_GUI`. This wave was implemented and
tested against pylon 12.2.1; every pylon API call was verified against the
installed headers, and the grab pipeline was exercised against pylon's camera
EMULATOR (`PYLON_CAMEMU`) since no physical Basler camera was available.

### 21.2 Backend implementation

Satisfies the exact M8b `ILiveCameraSource` contract and lifecycle state
machine (PIMPL header, no pylon types leaked, matching `sources/live_opencv`),
so the existing GUI lifecycle logic and `CameraRecordingSession` work
unchanged. A dedicated acquisition thread calls `RetrieveResult` with a
bounded 500 ms timeout (so `stop()` is prompt); a grab exception (e.g. device
disconnect) transitions `Capturing -> Error` — something the M8f OpenCV
backend could not do, since `cv::VideoCapture` cannot distinguish a real
failure from EOF. Device selector: `""` (first device), a decimal index, a
serial number, or `camemu://N` (emulator). Pixel formats: Mono8->Gray8,
BGR8packed->Bgr8, RGB8packed->Rgb8 (direct), Bayer8 -> explicit
`CImageFormatConverter` to BGR8->Bgr8 (documented), else counted rejection.
Best-effort exposure/gain/frame-rate/resolution node handling reports
observed values + capability flags (no generic GenICam node editor).

### 21.3 Timestamps and PTP (evidence-based, hardware-unvalidated)

Host `CLOCK_MONOTONIC` receive time is always recorded and selected by
default. The genuine pylon device timestamp (`GetTimeStamp()`) is preserved
as `t_device_ns` only when nonzero, with `device_clock_domain =
DeviceEpochUnknown`; **no tick-frequency normalization to nanoseconds and no
PTP-domain or PTP-accuracy claim** are made in this wave. The emulator
reports `GetTimeStamp()==0` and no PTP node, so the tested/validated path is
the host fallback; the device-timestamp and PTP-status paths are implemented
defensively and remain hardware-unvalidated. `GetNumberOfSkippedImages()`
maps to `backend_reported_drops`. Detailed device-timestamp/PTP timing
validation belongs to the M8i hardware-validation wave; no Camera-IMU
synchronization exists.

### 21.4 GUI integration and handoff

`gui/workbench/camera_basler_pylon_live_capture.{hpp,cpp}` is a sibling of
the M8f OpenCV panel (fake and OpenCV panels untouched). The Camera source
combo gained a 5th entry "Basler/pylon Live Camera"; disabled+tooltip when
the capability is absent, otherwise the same Configure/Open/Start/Stop/Reset
lifecycle + monitoring (model/serial/connection/size/format/exposure/gain/
FPS/timestamp-source/PTP-status/frame+drop counters) and the exact
`scan_camera_dataset("sidecar_csv", ...)` handoff the OpenCV panel uses.
`GuidedCameraWorkflowState` gained one additive session field
`basler_live_camera_device`. `--smoke-exit-after-basler-camera-record`,
`--basler-camera-device`, and `--guided-camera-source-type
live_camera_basler_pylon` + `--live-capture-autorun` follow the M8f
headless/Xvfb hook shapes. A static-destruction-order crash (pylon logging
called during process-exit teardown of the panel's static source) was fixed
by tearing the Basler source down explicitly at the end of `main()`.

### 21.5 Still provisional / next boundaries

- Device-timestamp passthrough, PTP detection, the 500 ms stop bound, and
  best-effort exposure/gain/frame-rate/resolution node handling are validated
  only against the pylon emulator; real-hardware behavior is unvalidated.
- No multi-camera/stereo, no Camera-IMU sync/extrinsics, no PTP accuracy
  validation, no online/provisional calibration, no live target-detection,
  no IMU backend change, and no GenICam configuration UI happened in M8h.
- M8i: live-source hardware-validation and release prep on real Camera/IMU
  hardware (end-to-end calibrations, device-timestamp/PTP timing validation,
  defaults tuning, operator guide).
