# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Added native coverage for normal-mode capture during a later conversion
  and staged forced measurements with delayed writes, zero callback budgets,
  cancellation, clock rollover and stuck sensors.

### Changed

- PlatformIO now applies build timestamps and commit IDs to project sources
  through the `post:` version script, avoiding unnecessary framework rebuilds.
  A configuration without that step retains the previous behavior and warns.
- Unified author, copyright and contact metadata for THYMOS Solution s.r.o.
  and Jan Havelka (info@thymos.cz).
- The Arduino quick start now requests and prints a sample. Updated the
  timing, cache lifetime, ESP-IDF and shared-bus guidance and tied hardware
  evidence to the revisions that were tested.

### Fixed

- A dropped request could leave `lastMeasurementStatus()` at `IN_PROGRESS`
  indefinitely, report `OK` without a sample or show `RESYNC_REQUIRED` after
  a successful apply. It now ends with `CANCELLED` (detail 0). For requests
  dropped by an apply job or uncertain device state, this replaces
  `RESYNC_REQUIRED`. If resync is needed, the next admitted measurement
  start on an initialized driver still returns `RESYNC_REQUIRED`.
  `CANCELLED` persists through `recover()`, `end()` and `begin()`. This also
  applies when the owner cancels a forced job.
- Normal-mode requests now capture a coherent sample after the freshness
  wait even when the next conversion is already running.
- Staged forced measurements now start the conversion wait on the first
  poll after the trigger write, keeping bus latency out of the readiness
  grace period. Poll again promptly to minimize added latency.

### Removed

- Removed duplicate register checks and reset logic, unused native test
  state and redundant Arduino stress-test initialization. The 2.x API and
  compatibility aliases remain available.
- Removed the completed measurement timing prompt and resolved audit report.

## [2.2.0] - 2026-09-12

### Added

- Recorded positive ESP32-S3 HIL on TunnelMonitor HW2.1 at address `0x76` for
  clean source `0c83e03`: the exhaustive gate, 29-minute bounded mixed soak,
  destructive configuration-resync check, and wrong-address recovery passed.
  Environmental accuracy and electrical fault injection remain unqualified.
- Added regressions for ignored sleep requests, timing calls hidden by literal
  comment markers, and all 45 IDF handlers removed independently of help text;
  strengthened the existing config-write failure test to prove no mode restore.
- Pinned ESP-IDF component-name derivation rules with independent CMake token
  expectations and synthetic missing-token/hard-coded-name rejection tests.
- Extended checker self-tests to the IDF example, release metadata, and HIL
  contract guards; clarified the manifest-rewrite reproduction's evidence limits.
- Added independent checker-rule expectations and synthetic rejection tests for
  core timing, CLI commands, and required package paths, enforced in CI.
- Expanded package regressions to twelve forbidden paths and all seven common
  headers; archive fixtures no longer derive from the checker's required list.
- Added a native regression for Arduino bus/clock setup failures and retry;
  repaired the NVM timeout test so its status read crosses the clock wrap.
- Added deterministic settings-validation reason codes and post-apply register
  verification, including a distinct staged verification phase and mismatch
  evidence in `Status::detail`.
- Added `docs/MIGRATION_3X.md` recording the deliberate 3.x breaking changes
  and the coordinated edits each one needs.
- Documented the packed `RESYNC_REQUIRED` readback detail
  (`0x00RREEAA`: register, expected bits, actual bits) on `Err::RESYNC_REQUIRED`,
  `Status::detail`, `JobPhase::APPLY_VERIFY` and in the README, so a caller can
  decode a settings-verification mismatch.
- Documented per-setter register write plans, the staged apply's whole-tuple
  behaviour and its IIR-history consequence, and that `getStandbyTimeMs()`
  reports nominal standby while the freshness budget reserves the worst case.
- Added mutation-verified coverage for the staged quiesce timeout bounds, the
  synchronous `ctrl_hum` write-failure path, all eight standby tolerance
  values, and control-register re-application after a soft reset; the native
  fake sensor now models the power-on-reset (191 -> 197 tests).

### Changed

- Removed nine ignored `Status` message arguments from the examples while
  preserving the 2.x overloads; clarified README and enum health/readiness wording.
- Consolidated settings writes behind one selective sleep/apply/verify/cache
  sequence, preserving unrelated register groups and IIR history.
- Made the native sensor and Wire stubs match BME280 address/value write pairs
  and the pinned Arduino-ESP32 I2C buffer boundary.
- Hardened HIL completion, recovery, and callback-budget evidence around parsed
  structured state instead of truncated display output.
- Replaced the duplicate embedded HIL parser self-test with the maintained
  parser unit suite as the single verification path.
- Aligned the Arduino and ESP-IDF diagnostic CLIs on self-test accounting,
  stress progress, command length, and operator-facing health state color.
- Clarified configuration, IIR-memory, calibration-range, state-health, and
  retained-evidence contracts in the maintained documentation.

### Fixed

- Prevented overflow in Arduino and ESP-IDF diagnostic health-rate calculations
  when the two saturating 32-bit success/failure counters are added.
- Removed unnecessary scanner console flushes. The native USB flush API can
  discard queued text on a transient disconnected observation; ordinary queued
  writes retain ordering.
- ESP32 example Wire callbacks now apply each supplied timeout to the selected
  bus instead of silently retaining the startup timeout. Values wider than
  Wire's 16-bit timeout are clamped without wrapping. Native regressions cover
  read/write calls, changing budgets, and an independently supplied bus.
- ESP32 example startup supplies the desired frequency directly to `Wire.begin`.
  This avoids Arduino-ESP32 3.3.11's false `setClock` failure on a newly opened
  bus with no device handles, which previously stopped initialization before
  any sensor transfer. Native coverage verifies the initialization frequency.
- Example startup bus clear now releases SDA/SCL with open-drain outputs,
  bounds all SCL-release waits with one timeout, and rejects either held-low
  line before Wire initialization. Native GPIO regressions reproduce the old
  active-HIGH drive and verify held lines, transient stretch, and clock wrap.
- Verify actual SLEEP mode as well as idle status before calibration or settings
  access, using one status/mode burst without increasing staged callback caps.
- Prevent string comment markers from hiding timing calls in the core guard,
  and prevent help text from masking missing IDF command handlers.
- Color IDF driver-health output from `DriverState`, including UNINIT/OFFLINE.
- Replaced literal backspaces with regex word boundaries in the IDF checker's
  hard-coded component-name guard so it rejects `REQUIRES BME280`.
- Ignore disposable `.orig` backups; documented the pinned pioarduino manifest
  rewrite and added post-build manifest checks to the local validation gate.
- Propagated failed `Wire.begin()` and `Wire.setClock()` results from the
  example bus helper, with the README checking initialization success.
- Preserved original tar member names for package metadata lookup so valid
  `./`-prefixed archives do not crash after path normalization.
- Accepted legitimate enabled-channel ADC values that equal Bosch's skipped
  sentinel encodings while continuing to invalidate configured-off channels.
- Encoded multi-register BME280 writes as repeated address/value pairs instead
  of relying on unsupported register auto-increment.
- Allowed configuration to request sleep before waiting for an in-progress
  conversion, and ensured humidity changes are latched by `ctrl_meas`.
- Quiesced initialization and non-reset resynchronization before NVM readiness
  and calibration reads, preventing normal-mode image-copy races while keeping
  staged callback caps unchanged.
- Corrected HIL typed-setter callback profiles and made mixed-stress capture
  wait for the final health evidence rather than stopping at restore status.
- Made timestamped HIL artifact directory allocation retry atomically when
  concurrent runners claim the same name.
- Included Bosch's +25% normal-mode standby tolerance in the private sample
  freshness budget.
- Removed the ESP-IDF example's dependency on the repository checkout
  directory name and tightened package/example configuration contracts. The
  example's `main` component now derives the root component's name from the
  resolved repository path, so the ESP-IDF build works from a clone or an
  extracted release archive under any directory name.
- Restored a passing Doxygen run by keeping only one input file named
  `README.md`, which older Doxygen otherwise rejects as a duplicate
  `\mainpage` under `WARN_AS_ERROR`.

### Removed

- Removed the completed internal code-audit dossier after moving its durable
  contracts to maintained API, integration, validation, and migration docs.
- Removed an accidentally tracked generated top-level CMake `build/` tree and
  now ignore that reproducible output.
- Removed the redundant in-runner parser self-test and its command-line flag;
  parser/classifier coverage remains in `tools/test_run_i2c_hil_parser.py`.

## [2.1.0] - 2026-08-05

### Added

- Matching Arduino and native ESP-IDF CLI coverage for complete typed settings:
  accepted-value discovery, pure tuple validation, zero-I2C staged start, and
  bounded whole-settings apply, plus named values for every individual chip
  setting.
- CLI lifecycle/sample/register gaps: zero-I2C `end` and device-state
  invalidation, cache-only freshness/provenance output, and bounded contiguous
  register dumps.
- Example-only saturating transport callback counters and reset/show/assert
  commands, with HIL profiles for lifecycle, register blocks, individual
  setters, and whole-settings apply.

### Changed

- Updated the GitHub Actions checkout, cache, and Python setup actions to their
  current Node 24 generations, removing the Node 20 deprecation warnings from
  release CI.
- Reduced the native Arduino/Wire adapter stubs to the API surface exercised by
  the transport contract tests; production library code is unchanged.
- Clarified that the ASan/UBSan environment is a Linux/CI gate because common
  Windows MinGW installations do not include the required sanitizer runtimes.
- Updated the exact-pinned Arduino example platform from pioarduino
  `platform-espressif32` `54.03.20` to `55.03.311` (Arduino-ESP32 `3.3.11`,
  ESP-IDF `5.5.5`), migrated the ESP32-S2 upload reset value to esptool 5
  syntax, and removed obsolete or incorrect PSRAM flags from the no-PSRAM
  ESP32-S3 board profile.
- Consolidated the HIL runbook, target template, validation matrix, and legacy
  ESP32-S2 summary into one `docs/HARDWARE_VALIDATION.md` procedure and ledger.
  Only formal qualification results require an available complete evidence
  package; explicitly bounded functional results may retain a raw transcript
  and concise ledger entry.
- Hardened HIL evidence generation with firmware/host version and commit
  comparison for PlatformIO and ESP-IDF, dirty/change review gates, exhaustive
  config-enum readback, safe-state duration grouping, bounded best-effort final
  cleanup with explicit safe-state evidence, and UNKNOWN failure analysis.
- Made Doxygen generation strict for the documented public API and completed
  parameter/return documentation for enum helpers, status/result factories,
  state accessors, and generated version metadata.
- Clarified destructive re-initialization behavior, configuration bounds,
  health-counter semantics, and the limits of automated HIL verdicts in the
  public documentation.
- Folded durable owner/deadline/validity/hotplug integration conclusions into
  the generic shared-bus guide.
- Updated the documentation map, contribution gate, and security support and
  callback-boundary guidance for the current `2.1.x` release.
- Defined a curated PlatformIO package surface containing the runtime library,
  examples, and maintained documentation while excluding development-only
  repository internals.
- Centralized Bosch calibration-byte decoding shared by synchronous and staged
  initialization paths without changing their distinct I2C sequencing.
- Recorded the retained ESP32-S2/Arduino COM10 functional HIL campaign against
  clean source commit `dc5df8e`, including its zero-failure stress totals,
  reset recovery result, final safe state, and explicit untested boundaries.
- Recorded the flashed expanded-CLI dirty-tree snapshot campaign on
  ESP32-S2/COM10: 3,642.719 seconds of uninterrupted active soak, 7,115
  classified rows with zero
  `FAIL`/`TIMEOUT`, exhaustive setter/readback and strict-input coverage,
  60,700 zero-error forced samples, 84,910 zero-failure mixed operations, 61
  recovered reset-BUSY rows, and verified final sleep/clean/healthy state. The
  dirty firmware provenance keeps the result at operator review rather than an
  immutable-release qualification claim.
- Rebuilt and reflashed after the final help/contract-only audit corrections;
  the post-correction flashed Arduino snapshot passed a 271-row comprehensive
  follow-up with zero `FAIL`/`TIMEOUT`, exact strict-usage/help evidence,
  matching manifest/runner hashes, and all final-cleanup rows passing.
- Refined HIL retention so selected raw transcripts and concise ledger results
  remain durable while reproducible runner summaries stay disposable; formal
  qualification still requires the complete manifest-backed evidence package.
  Retained serial captures are byte-preserved and identified by SHA-256.

### Fixed

- Replaced permissive Arduino `String::toInt()` setting parsing with strict,
  full-token named/numeric parsing and made native ESP-IDF setters reject
  trailing arguments, preventing arbitrary text from silently selecting enum
  value zero.
- Made all native ESP-IDF no-argument commands reject trailing input, bounded
  both CLI stress counters to 100000, and guaranteed at least one FreeRTOS tick
  between synchronous staged-job polls.
- Made malformed Arduino commands return their exact usage contract and made
  native ESP-IDF drain and discard an entire overlong line instead of executing
  a valid-looking buffered prefix. Standby help now spells every accepted
  `ms`-suffixed alias exactly, and contract/HIL checks independently pin setter
  arity and trailing-token usage responses.
- Propagated pending-measurement cancellation and mode-restoration failures in
  both CLIs instead of silently clearing their example scheduler state.
- Made asynchronous terminal measurement errors complete and report a pending
  CLI read or stress iteration instead of leaving example bookkeeping stuck.
- Made direct CLI recovery cancel pending measurement/job ownership first, and
  made mixed stress and self-test restore and verify the caller's complete
  sensor settings with deterministic failure output.
- Brought native ESP-IDF query, mixed-stress, and self-test behavior to parity
  with Arduino, including live chip-versus-cache settings evidence and the same
  seven mixed operations.
- Kept example measurement/stress bookkeeping synchronized across valid direct
  setting changes and accepted nonblocking job/settings starts so driver-side
  sample invalidation cannot strand the CLI scheduler.
- Raised the bounded synchronous CLI job poll cap from 512 to 1024 because the
  documented worst-case apply path can require 516 one-callback polls.
- Reserved a full configured conversion window when reconciling ambiguous
  forced measurements and the worst normal-mode phase (two conversions plus
  standby) when promising a sample fresh relative to a request. The shared
  readiness bound now also drives wrap-safe timeout validation.
- Made dirty configuration transitions revoke pending/unread measurement
  readiness without discarding the last stale `SampleEnvelope`, and prevented
  `getMeasurement()` from returning non-fresh cached data as success.
- Made terminal status-read, raw-read, and compensation failures end the
  compatibility measurement request so subsequent `tick()` calls perform no
  I2C until an explicit new request.
- Fixed duration-soak and fixed-plan hard-stop orchestration so the HIL runner
  always attempts `normal off`, `recover`, `cfg`, `status`, and `drv` in order;
  cleanup failures preserve the root cause and also prevent a PASS when the
  final safe state cannot be proven.
- Preserved partial duration-soak evidence across serial exceptions and added
  bounded in-place reconnects with matching reported firmware/library identity,
  safe-group replay, explicit review evidence, and active-duration compensation.
- Hardened HIL argument/custom-plan handling, exact callback/readback matrices,
  short-duration failure reporting, partial-output failure preservation, and
  clean configuration errors for missing, unreadable, or invalid-UTF-8 plans.
- Preserved initial serial-open retry evidence and timing, bounded baud input,
  required verified mixed-stress restoration, stopped after partial output had
  already proven a device failure, corrected replay time accounting, and made
  final safe-state cleanup unconditional for every live plan.
- Prevented a positive duration soak from passing when it executed only a
  partial set of safe groups and completed zero full cycles.

### Removed

- Four superseded/interrupted development HIL transcripts. The retained set is
  limited to the clean-source campaign, the expanded long campaign, and its
  final post-correction flashed gate.
- Unused example helpers, logging branches, test stubs, copied
  TunnelMonitor-only version-generator logic, redundant build filters, and the
  false PSRAM declaration for the selected no-PSRAM ESP32-S3 board.
- Stale product-specific integration planning and unreviewable local/historical
  HIL summaries whose complete evidence packages are absent. Real transcripts
  selected for functional evidence remain protected by the maintained ignore
  policy; formal packages and manifests must be promoted explicitly.
- Completed industry-hardening and TunnelMonitor audit reports whose durable
  conclusions are already represented by the v2 code, API contracts, and
  release notes. Git history remains the archive.
- Redundant generated datasheet text/summary extracts; the Bosch PDF and the
  maintained register reference remain the device sources in the repository.
- Generated PlatformIO, Doxygen, Python-cache, IDE, and derived HIL output left
  by completed local work. The Bosch datasheet and raw hardware transcript were
  retained.

## [2.0.0] - 2026-07-22

### Added

- Zero-I2C cancellation, nonzero job identity, public `JobPhase`, conversion
  ambiguity, chip-phase deadline, callback-usage, and exactly-once terminal
  result diagnostics for the fixed-memory staged runner.
- Separate non-reset `startResyncJob()` and explicit
  `startSoftResetJob()` operations; legacy `startRecoveryJob()` is a non-reset
  compatibility alias.
- `ConfigSyncState`, `CalibrationState`, configuration generations,
  `SampleEnvelope`, sample sequences, and zero-I2C device/calibration
  invalidation for safe hotplug/replacement handling.
- Terminal-only `TransportResult` / `TransportErr` with exact write/read byte
  counts and `Err::I2C_SHORT_TRANSFER`.
- Compact `SensorSettings`, zero-I2C `validateSettings()`, cooperative
  `startApplySettingsJob()`, exact Bosch microsecond timing, rounded scheduler
  timing, checked fixed-unit conversion, chip-ID, and exhaustive public enum
  string helpers.
- Typed `BusyReason` details for every `BUSY` result.
- Native tests for each settings-write stage, transport error/count mapping,
  cancellation/timing boundaries, cache provenance, partial and ambiguous
  effects, fixed-layout contracts, and helper boundaries.
- Matching Arduino/ESP-IDF CLI start, poll, cancel, resync, and reset commands,
  plus opt-in HIL parser coverage for zero-budget exactly-once cancellation
  retrieval.
- Exact PlatformIO Core/platform pins and a configured ASan/UBSan native CI
  lane.

### Changed

- **Breaking:** injected I2C callbacks return `TransportResult` instead of
  driver `Status`. A callback is one terminal physical attempt, must not retry
  or recover the bus, and a write-read must be one combined repeated-start
  transaction without an intermediate STOP.
- **Breaking:** `Status::msg` is always library-owned canonical text derived
  from `Err`; custom message pointers passed through the legacy constructor are
  ignored. Typed code and numeric detail are the persistent diagnostic
  contract.
- A running/waiting staged job now exclusively owns hardware-facing access.
  Conflicting calls return typed `BUSY` without I2C, while `tick()` performs no
  I2C.
- `OFFLINE` is observational rather than an admission gate. Retry, recovery,
  reset, and retirement policy remain with the application I2C owner.
- `end()` is an idempotent zero-I2C unbind. Putting the sensor to sleep remains
  an explicit fallible operation.
- `conversionReadyTimeoutMs` is distinct from the per-transfer timeout, and
  cooperative health timing uses the explicit `pollJob()` / `tick()` time.
- Whole-settings apply reuses the existing apply phases. Pre-write failure or
  cancellation restores prior settings; any possible write effect retains the
  desired settings with `RESYNC_REQUIRED`.
- ESP32-S3/S2 Arduino and native ESP-IDF example adapters implement the exact
  terminal transport contract without adapter retries or recovery.

### Fixed

- Raw data, compensated data, `t_fine`, timestamp, sequence, and configuration
  generation now commit atomically only after complete validation; a failed
  refresh preserves the last-good sample byte-for-byte.
- Old-generation samples remain explicitly stale after configuration apply or
  resync and cannot become fresh under new settings.
- Partial configuration writes, diagnostic control-register writes, and
  uncertain reset/config effects preserve the original error and require a
  full verified resync.
- Forced-trigger timeouts/cancellation expose an unknown conversion state; the
  next forced job reconciles `status.measuring` before issuing another trigger.
- Synchronized steady forced sampling no longer rewrites unchanged
  `ctrl_hum`; humidity remains latched through the configuration
  `ctrl_meas` write.
- Cached calibration can be invalidated independently and is committed only
  after complete reads and validation, including erased humidity-block checks
  when humidity is enabled.
- Synchronous and staged recovery keep replacement calibration private until
  configuration also succeeds. A definite identity/calibration change that
  cannot be fully resynchronized leaves calibration invalid and blocks further
  measurement instead of restoring stale operational state.
- Accepted configuration jobs cancel older compatibility measurement tracking,
  and `tick()` performs no I2C while configuration or calibration truth is
  unresolved, preventing old-settings data from receiving a new generation.
- A successful `ctrl_hum` write followed by any failed `ctrl_meas` latch write
  now records partial hardware state even when the second failure is a definite
  address NACK.
- Conversion-grace validation reserves the maximum mutable measurement plus
  standby interval so every composed millisecond deadline remains within the
  signed wrap-safe half range.
- Pressure and humidity compensation replace negative signed shifts and
  unchecked extreme-trim intermediates with checked 64-bit operations;
  overflow returns `COMPENSATION_ERROR` without changing the last-good sample.
- Health timestamps expose validity, and persistent status snapshots cannot
  retain borrowed adapter text.
- The sanitizer regression now verifies canonical status-message content
  without assuming that compilers merge identical string literals across
  translation units.

### Removed

- **Breaking:** duplicate `CalibrationRaw::h1`. Register `0xA1` is already
  available as `CalibrationRaw::tp[25]`; raw calibration now uses exactly two
  bursts rather than a redundant third transaction.
- The inert internal platform-time shim; framework-neutral time is now explicit
  through the injected or caller-provided time context.

## [1.7.0] - 2026-06-23

### Added
- `Config::nvmReadyTimeoutMs` and `SettingsSnapshot::nvmReadyTimeoutMs` for explicit NVM-ready deadline visibility.
- Chunked job APIs for integration owners that need bounded transfer budgets:
  `startInitJob()`, `startForcedMeasurementJob()`, `startApplyConfigJob()`,
  `startRecoveryJob()`, and `pollJob(nowMs, maxInstructions)`.
- `SampleFreshness`, `sampleFreshness()`, `sampleFresh(nowMs, maxAgeMs)`, and
  `SettingsSnapshot::sampleFreshness` so applications can distinguish fresh
  cached samples from stale-but-readable samples after errors or dirty hardware
  config.
- Arduino and native ESP-IDF diagnostic CLI `job` commands for staged init,
  forced measurement, config apply, recovery, single-poll, and status checks.
- HIL runner `--include-job-api`, staged-job parser validators, and
  release-gating exit flags `--require-pass` and `--fail-on-review`.
- TunnelMonitor fit report with synchronous API classification and optional ENV absence-vs-fault mapping notes.
- Native coverage for staged init/apply/forced/recovery jobs, forced-job status
  lifecycle, sample freshness, NVM-ready single-read `BUSY`/wrap-safe timeout
  behavior, chip-ID transport error preservation, calibration-invalid begin
  failures, and I2C timeout propagation.

### Changed
- Synchronous NVM readiness checks now perform one raw status read per call and return visible `BUSY`, `TIMEOUT`, or detailed transport errors instead of hiding a tight polling loop.
- `begin()`, `probe()`, and staged init preserve chip-ID transport faults; only address NACK maps to `DEVICE_NOT_FOUND`.
- Core time fallback is routed through private `PlatformTime` and remains inert; production timestamps and deadlines should come from `Config::nowMs`.
- Staged recovery now verifies chip ID after reset, can complete from `OFFLINE`
  without exposing an intermediate `READY` latch, and reasserts `OFFLINE` on
  failed recovery that started offline.
- Staged recovery now preserves the last cached raw/compensated sample after a
  failed resync and invalidates it only after successful full recovery.
- Staged forced-measurement jobs now expose the same observable
  `lastMeasurementStatus()` lifecycle as `requestMeasurement()`.

## [1.6.0] - 2026-06-02

This is the direct public successor to `v1.5.0`. It is the single release entry
for all changes accumulated since `v1.5.0`.

**Migration Notes**

- Users upgrading from `v1.5.0` must check `temperatureValid`,
  `pressureValid`, and `humidityValid` before using measurement fields.
  Skipped or invalid channels leave numeric fields at zero.
- `Measurement`, `RawSample`, `CompensatedSample`, and `SettingsSnapshot` have
  changed public layout since `v1.5.0`; rebuild dependent firmware and avoid
  assuming binary compatibility across versions.
- `BME280::BME280` instances are intentionally non-copyable and non-movable.
  Keep a single owned instance and pass references or pointers.
- Use typed setters for normal configuration. `writeRegister()` and
  `writeRegisters()` are diagnostic raw access; writes to reset/control/config
  registers mark dirty state and require `recover()`, `begin()`, or a
  successful `softReset()` to resync.
- After successful `recover()` or any `softReset()` attempt, request a fresh
  measurement before using cached sample data.
- Named Bosch skipped-sentinel constants describe skipped raw channels; callers
  should use the validity flags rather than treating all-zero numeric outputs as
  valid readings.
- PlatformIO Arduino builds do not imply local pure ESP-IDF `idf.py` validation.
  Record exact `idf.py` command results before claiming local pure ESP-IDF
  builds.

### Added

- Formal pre-HIL evidence reporting for the default runner sequence, captured
  command arguments, firmware/library/git/worktree metadata, and operator
  sign-off fields.
- Native tests pinning diagnostic raw-write dirty-state behavior, health-session
  counter reset semantics, no-clock NVM polling fallback, and sample-cache
  invalidation after recovery/reset.
- Production shared-bus integration guide covering application-owned I2C,
  locking, timeout, scheduling, recovery, and HIL evidence expectations.
- Focused HIL runner parser tests for complete, delayed, and truncated
  calibration/settings evidence.
- Dirty hardware-configuration diagnostics with `hardwareConfigDirty()`,
  `hardwareConfigDirtyError()`, and matching `SettingsSnapshot` fields.
- `lastMeasurementStatus()` for checking scheduler/capture failures after
  `tick()`.
- `tools/check_package_contents.py` for validating generated PlatformIO
  archives.
- `tools/run_i2c_hil.py`, `tools/check_hil_contract.py`, an HIL runbook, and a
  target evidence template for future serial hardware validation.
- Hardware validation matrix and maintained hardening summary documentation.
- ESP-IDF component metadata for building the framework-neutral core with
  `idf_component_register`.
- ESP-IDF basic example with an application-owned `i2c_master` bus/device and
  transport callbacks.
- Native ESP-IDF CLI preserving Arduino command coverage without Arduino
  compatibility facades.
- ESP-IDF example contract check covering native IDF glue, forbidden Arduino
  compatibility tokens, component metadata, and required command coverage.
- Consolidated ESP-IDF port documentation in `docs/IDF_PORT.md`, including
  component/example structure, adapter contract, validation commands, and
  remaining hardware checks.
- Per-channel validity flags on `Measurement`, `RawSample`, and
  `CompensatedSample`, plus named Bosch skipped-sentinel constants.
- Native golden-vector coverage for calibration parsing, H4/H5 nibble packing,
  raw burst reconstruction, fixed-point compensation, humidity clamps, skipped
  sentinels, and pressure denominator guarding.

### Changed

- Default HIL guidance now records forced-mode sleep-return evidence with
  post-`force` `reg 0xF4`, `status`, and `read` commands before any
  normal-mode sequence.
- Tightened Doxygen and release documentation so the managed synchronous
  lifecycle, release steps, validation commands, and hardware-validation
  boundary use the same language across README, AGENTS, and maintained docs.
- CI now runs the HIL contract checker alongside the CLI and ESP-IDF example
  contract checks without requiring physical hardware.
- Package validation now requires the ESP-IDF example transport files used by
  the packaged native IDF example.
- Package validation now checks the archive matching `library.json` and verifies
  packaged `library.json`, `idf_component.yml`, and `Version.h` agree on the
  release version.
- Diagnostic raw writes to BME280 control/config/reset registers now mark
  `hardwareConfigDirty()` and document `recover()`, `begin()`, or a successful
  `softReset()` as the resync path.
- Health counter documentation now describes counters as current health-session
  totals since the most recent `begin()`, matching existing reset behavior.
- NVM polling documentation now clarifies that the millisecond deadline requires
  an advancing `Config::nowMs`; the framework-neutral fallback is bounded by
  poll count.
- Successful `recover()` now invalidates cached samples after a complete resync
  so pre-recovery data cannot be reused accidentally.
- Doxygen inputs now include the production shared-bus guide while excluding
  local/generated artifacts and source-extraction directories.
- Release documentation now removes prompt-scoped audit, phase, and merge-gate
  reports from tracked docs; durable conclusions remain in the maintained docs
  and release notes.
- HIL runner `cfg` and cached `calib` evidence now waits for final command
  completion tokens with bounded command windows so long multi-line serial
  output is not split across command boundaries.
- HIL serial reads no longer rely only on `in_waiting`; the runner performs a
  bounded fallback read before draining available bytes.
- Core timing guard now rejects Arduino and ESP-IDF framework headers in
  core/public headers and `src/`.
- README and ESP-IDF port documentation now describe the native-IDF
  component/example flow and full Arduino/ESP-IDF CLI parity.
- `library.json` now advertises both Arduino and ESP-IDF framework support.
- Native ESP-IDF example timing now uses an explicitly named `currentMs()`
  helper instead of an Arduino-style `millis()` shim; the IDF example contract
  rejects future `millis()` / `delay()` timing regressions.
- Successful typed configuration changes now invalidate cached samples so old
  values are not reused under a new measurement configuration.
- Diagnostic CLIs now include address selection, chip-ID/register checks,
  reset/recover/selftest/stress commands, and clearer health output for HIL
  evidence.
- Public documentation was consolidated around maintained user-facing docs;
  temporary phase and prompt reports were removed from published Doxygen inputs
  or superseded by maintained docs.
- Old prompt and split ESP-IDF implementation notes were removed after their
  useful content was folded into the maintained README, IDF port note, hardening
  summary, and HIL docs.
- Generated HIL logs and Doxygen HTML output are ignored by git.
- Supporting documentation now has a maintained `docs/README.md` map, clearer
  hardware-evidence policy, and updated wording for the merged hardening work.

### Removed

- Removed the stale ESP-IDF Arduino compatibility shim and documentation that
  described compiling Arduino CLI source into IDF examples.
- Removed superseded industry-readiness intermediate reports after their useful
  content was folded into the hardening summary, README, changelog, HIL
  runbook, and hardware matrix.

**Validation Boundary**

- Software checks, metadata synchronization, package validation, and HIL
  contract checks were run for this release. No physical BME280 HIL,
  environmental accuracy validation, bench fault validation, or long-soak
  hardware validation is claimed by this release.

## [1.5.0] - 2026-05-14

### Added
- `SettingsSnapshot` struct for reading cached configuration and runtime state without I2C.
- `getSettings(SettingsSnapshot&)` method to populate a settings snapshot.
- `Status::is(Err)` method for type-safe error code comparison.
- `Status::operator bool()` explicit conversion for concise success checks.
- Native tests for forced-mode on-demand behavior, normal-mode fresh-cycle gating, invalid oversampling combinations, and chip-ID mismatch recovery health.
- Native coverage proving latched `OFFLINE` blocks normal I2C operations without touching the bus while `recover()` remains the explicit recovery path.

### Changed
- Doxyfile project metadata now matches `library.json`, and archived prompt
  metadata no longer contains placeholder ownership values.
- Explicit recovery/reset bypass internals now use the shared `ScopedOfflineI2cAllowance` / `_reassertOfflineLatch()` procedure so failed recovery attempts that begin from `OFFLINE` keep the latch asserted.
- Forced mode is now treated as an on-demand policy: `begin()` and `setMode(FORCED)` leave the hardware in sleep until `requestMeasurement()` triggers a conversion.
- Normal-mode `requestMeasurement()` now waits one estimated normal cycle before `tick()` reads data registers, avoiding stale immediate samples.
- README API docs now include measurement, configuration, calibration, status, and oversampling constraints.
- Renamed vendor PDFs and separated chip notes from full PDF extractions.
  The generated extractions were later removed.
- Health behavior is now standardized on latched `OFFLINE`: normal public I2C operations return `BUSY` with `Driver is offline; call recover()` and do not touch I2C until `recover()` succeeds.

### Fixed
- Bring-up CLI stress runs now clear stale pending measurement state before
  restarting, and `stress_mix` no longer counts expected sleep-mode measurement
  attempts as failures.
- Stress progress output now leaves the progress percentage uncolored and only
  colorizes the ok/fail counters.
- Invalid oversampling combinations are rejected in `begin()` and typed setters before I2C, instead of failing later during compensation inside `tick()`.
- `recover()` now records a chip-ID mismatch as a health failure instead of leaving the driver marked healthy after a failed recovery.
- Example diagnostic error strings now include granular `I2C_*` status codes.

## [1.4.0] - 2026-04-05

### Added
- Public lifecycle/config introspection helpers: `isInitialized()` and `getConfig()`.
- Public tracked raw-register helpers: `readRegisters()`, `writeRegisters()`, `readRegister()`, and `writeRegister()`.
- `Err::CONVERSION_NOT_READY` alias for cross-library uniformity.

### Changed
- Health tracking now treats `IN_PROGRESS` as non-failure activity and keeps pre-`begin()` validation errors from forcing state transitions.
- Bringup CLI now exposes `reg` / `wreg` register diagnostics for tracked low-level access.

## [1.3.0] - 2026-04-03

Includes earlier development work that had no separate published release.

### Added

- Granular I2C transport error codes: `I2C_NACK_ADDR`, `I2C_NACK_DATA`, `I2C_TIMEOUT`, and `I2C_BUS`.
- Native tests covering the `millis()` fallback and example transport error mapping.

**Earlier development work**

- `inProgress()` convenience method on `Status` struct.
- `CommandHandler.h` example helper for serial command parsing (`cmd::readLine`, `cmd::match`, `cmd::parseInt`).
- `HealthDiag.h` example helper with verbose health diagnostics, color-coded output, snapshots, diffs, and `HealthMonitor` class for continuous monitoring.

### Changed

- `examples/common/I2cTransport.h` now uses `TwoWire*` from `Config::i2cUser` and treats per-call `timeoutMs` as advisory.
- README quick start, transport notes, and documentation section now match the example adapter and shipped datasheet/register notes.

**Earlier development work**

- `I2cScanner.h` upgraded: advanced table-format scan, bus recovery via `recoverBus()`, timeout support, yield() calls, common address hints, `LOG_SERIAL` macro usage.
- `I2cTransport.h` upgraded: `TwoWire*` via user pointer (no global Wire), null pointer checks, 128-byte buffer validation, detailed per-error-code mapping, `ARDUINO_ARCH_ESP32` guards.
- `BusDiag.h` updated to use `i2c_scanner::scan(Wire)` and include `<Wire.h>`.
- `Log.h`: added `LOGV` runtime-verbose macro, ESP32-S3 USB CDC delay in `log_begin()`, fixed include path.
- `BoardConfig.h`: fixed include path for `I2cTransport.h`.
- `main.cpp` example updated to use `bus_diag::scan()`, set `cfg.i2cUser = &Wire`, corrected include paths.

### Fixed

- `BME280::_nowMs()` now falls back to `millis()` when `Config::nowMs` is not injected, matching the documented behavior.

## [1.2.1] - 2026-03-01

### Changed
- Quick start and bringup example now set `Config.nowMs` explicitly for portable timing/health timestamps.
- `docs/IDF_PORT.md` and timing-guard policy now reflect zero direct Arduino timing calls in library core.

### Fixed
- Restored injected time source in core driver (`_nowMs()`); removed direct `millis()` usage from library internals.
- Forced-mode `requestMeasurement()` now tracks an already-running conversion as `IN_PROGRESS` instead of returning `BUSY`, preventing avoidable measurement-cycle timeouts.
- `getRawSample()` and `getCompensatedSample()` now return the latest cached sample even after `getMeasurement()` consumes the ready flag.

## [1.2.0] - 2026-03-01

### Changed
- Updated `docs/IDF_PORT.md` to reflect the actual timing abstraction and portability flow.

### Fixed
- Core timing guard compliance updates in `src/BME280.cpp`.

### Removed
- Stale auxiliary documentation templates not used by the current release flow.

## [1.1.1] - 2026-02-28

### Added
- Unified bringup helper layer under `examples/common/*` (`BusDiag`, `CliShell`, `HealthView`, `TransportAdapter`).
- `docs/IDF_PORT.md` and `docs/UNIFICATION_STANDARD.md` as baseline portability/unification references. `docs/UNIFICATION_STANDARD.md` was later superseded by the maintained README, AGENTS, and IDF/HIL docs.
- CLI/timing contract validation scripts in `tools/`.

### Changed
- `examples/01_basic_bringup_cli` aligned to the shared I2C CLI command/help/reporting scheme.
- CI and native test layout standardized (`test/test_basic.cpp`, workflow/profile normalization).

## [1.1.0] - 2026-02-22

### Added
- `getStandbyTimeMs()` - returns configured standby interval in milliseconds (rounded up)
- `estimateNormalCycleMs()` - returns full normal-mode cycle time (measurement + standby)

### Fixed
- **`tick()` used `millis()` directly** - broke determinism; now uses only the caller-supplied `nowMs` parameter
- **`softReset()` polling used tracked reads** - during POR (~2 ms) the BME280 may NACK, which inflated health-failure counters and could abort reset prematurely; now uses raw reads and tolerates transient I2C errors
- **`setFilter()`/`setStandby()` masked original error** - if config-register write failed and restore-to-original-mode also failed, the restore error was returned instead of the root cause; restore is now best-effort
- **`end()` didn't put device to sleep** - device continued measuring in normal mode after shutdown; now sends best-effort sleep command via raw I2C before clearing state
- **`_compensate()` didn't handle skipped channels** - running compensation on sentinel ADC values when `osrsT/P/H == SKIP` produced garbage; now guards each channel and returns `COMPENSATION_ERROR` if temperature is skipped while P/H are enabled
- **`recover()` didn't re-apply configuration** - after a power glitch, device registers revert to defaults; `recover()` now calls `_applyConfig()` after successful probe

## [1.0.0] - 2026-01-20

Includes earlier development work that had no separate published release.

### Added

- **First stable release**
- Complete BME280 driver with Bosch compensation formulas (32-bit/64-bit)
- Injected I2C transport architecture (no Wire dependency in library)
- Health monitoring with automatic state tracking (READY/DEGRADED/OFFLINE)
- Configurable oversampling (SKIP, X1, X2, X4, X8, X16) for T/P/H
- Configurable IIR filter coefficient (OFF, X2, X4, X8, X16)
- Configurable standby time for normal mode (0.5ms to 1000ms)
- Support for all measurement modes: Sleep, Forced, Normal
- Non-blocking tick-based architecture for async operations
- Soft reset with proper timeout handling
- Calibration data validation
- Raw and compensated sample access
- Measurement time estimation
- Register-level read/write access for diagnostics
- Basic CLI example (`01_basic_bringup_cli`)
- Comprehensive Doxygen documentation in public headers
- MIT License

**Earlier development work**

- Initial development version
- Production BME280 driver with injected I2C transport
- Health monitoring and tracked transport wrappers
- Basic CLI example (`01_basic_bringup_cli`)
- Doxygen-style documentation in public headers

[Unreleased]: https://github.com/janhavelka/BME280/compare/v2.2.0...HEAD
[2.2.0]: https://github.com/janhavelka/BME280/compare/v2.1.0...v2.2.0
[2.1.0]: https://github.com/janhavelka/BME280/compare/v2.0.0...v2.1.0
[2.0.0]: https://github.com/janhavelka/BME280/compare/v1.7.0...v2.0.0
[1.7.0]: https://github.com/janhavelka/BME280/compare/v1.6.0...v1.7.0
[1.6.0]: https://github.com/janhavelka/BME280/compare/v1.5.0...v1.6.0
[1.5.0]: https://github.com/janhavelka/BME280/compare/v1.4.0...v1.5.0
[1.4.0]: https://github.com/janhavelka/BME280/compare/v1.3.0...v1.4.0
[1.3.0]: https://github.com/janhavelka/BME280/compare/v1.2.1...v1.3.0
[1.2.1]: https://github.com/janhavelka/BME280/compare/v1.2.0...v1.2.1
[1.2.0]: https://github.com/janhavelka/BME280/compare/v1.1.1...v1.2.0
[1.1.1]: https://github.com/janhavelka/BME280/compare/v1.1.0...v1.1.1
[1.1.0]: https://github.com/janhavelka/BME280/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/janhavelka/BME280/releases/tag/v1.0.0
