# BME280 Driver Library

C++17 I2C driver for the Bosch BME280 on ESP32-S2 and ESP32-S3. The same
core works with Arduino/PlatformIO and native ESP-IDF. The application
supplies the bus, transport callbacks and timebase.

**This README describes the development branch.** The latest release is
[v2.2.0](https://github.com/janhavelka/BME280/releases/tag/v2.2.0).
The [unreleased changes](CHANGELOG.md#unreleased) include two timing fixes.
Normal mode can now capture a completed sample during the next conversion.
For staged forced measurements, poll promptly after the trigger write to
start the conversion wait.

CI runs host tests, sanitizers, contract and package checks, and Arduino
and ESP-IDF builds for both targets. The [hardware validation record](docs/HARDWARE_VALIDATION.md)
covers earlier Arduino revisions. Those runs predate the timing fixes.

## Choosing an API

- Use `begin()` for synchronous initialization and `requestMeasurement()`
  with `tick()` for one sample. Provide `Config::nowMs` for this path.
- Use staged jobs to limit transport callbacks per poll. Initialization,
  forced capture, settings changes, resynchronization and reset all support
  `pollJob(nowMs, budget)`. Staged jobs work without a clock hook.

Use one monotonic millisecond clock for the hook, ticks and polls. The core
uses no heap allocation in steady state. Each I2C callback is synchronous
and must enforce its own timeout.

## Installation

### PlatformIO (recommended)

Add to `platformio.ini`:

```ini
lib_deps =
  https://github.com/janhavelka/BME280.git#v2.2.0
```

This example installs the released driver. To use the timing fixes before
the next release, replace `v2.2.0` with the full commit ID you have tested.

### Manual

Compile `src/BME280.cpp` as C++17 and add `include/` to the compiler's
include path. Keep the `BME280/` directory under it.

### ESP-IDF Component

The repository root can be used as an ESP-IDF component. Add it to an IDF
project through `EXTRA_COMPONENT_DIRS` or your component manager workflow and
provide application-owned I2C callbacks through `BME280::Config`.

The core component does not configure pins, create I2C buses, log, or include
Arduino or ESP-IDF framework headers. Supply `Config::nowMs` for
`requestMeasurement()` and timestamped synchronous diagnostics. During `pollJob(nowMs,
...)` and `tick(nowMs)`, the supplied argument is the authoritative time for
that call, including health updates made by its transport callbacks.

See `examples/idf/basic` for a native ESP-IDF `i2c_master` adapter and
`app_main` CLI. The ESP-IDF example preserves the Arduino CLI command contract
without including Arduino source or compatibility facades.

## Quick Start

This Arduino example reads one sample in the default forced mode. Copy
`examples/common/I2cTransport.h` into the sketch directory. Adjust SDA, SCL
and the address for your board. The sensor must have completed power-on
reset before `device.begin()`.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <BME280/BME280.h>
#include "I2cTransport.h"

BME280::BME280 device;
bool pending = false;

uint32_t appNowMs(void*) {
  return millis();
}

void setup() {
  Serial.begin(115200);
  if (!transport::initWire(8, 9, 400000, 50)) {
    Serial.println("I2C initialization failed");
    return;
  }

  BME280::Config cfg;
  cfg.i2cWrite = transport::wireWrite;
  cfg.i2cWriteRead = transport::wireWriteRead;
  cfg.i2cUser = &Wire;
  cfg.nowMs = appNowMs;
  cfg.i2cAddress = 0x76;

  auto status = device.begin(cfg);
  if (status.ok()) {
    status = device.requestMeasurement();
    pending = status.inProgress();
  }
  if (!pending) {
    Serial.println(status.msg);
  }
}

void loop() {
  if (!pending) return;
  device.tick(millis());
  auto status = device.lastMeasurementStatus();
  if (status.inProgress()) return;

  pending = false;
  BME280::Measurement sample{};
  if (status.ok()) status = device.getMeasurement(sample);
  if (!status.ok()) {
    Serial.println(status.msg);
    return;
  }
  if (sample.temperatureValid) Serial.printf("%.2f C\n", sample.temperatureC);
  if (sample.pressureValid) Serial.printf("%.0f Pa\n", sample.pressurePa);
  if (sample.humidityValid) Serial.printf("%.2f %%RH\n", sample.humidityPct);
}
```

`begin()` checks idle and NVM readiness once each. If it returns `BUSY`, the application
can schedule a later initialization attempt or use `startInitJob()`.
For another sample, call `requestMeasurement()` again after consuming the
result. `tick()` alone never starts a measurement.

### Transport callbacks

Return a terminal `TransportResult` with exact transfer counts. Use a
combined pointer write and repeated START for register reads. Each
callback may attempt the transfer once. Keep retries and bus recovery in
the application. The driver reports a typed status and retains the numeric
adapter detail.

On ESP32 the example applies the supplied timeout to the selected `TwoWire`
instance, clamped to 65,535 ms. A short `requestFrom()` result maps to
`I2C_SHORT_TRANSFER` because the byte count cannot identify the cause.
A shared-bus adapter must fit lock acquisition and transfer into one
`i2cTimeoutMs` budget. The separate `conversionReadyTimeoutMs` gives the
chip additional time to finish a forced conversion or become idle.

Only a definite `TransportErr::NACK_ADDRESS` can become
`DEVICE_NOT_FOUND`. This mapping applies during synchronous `begin()`,
`probe()` and the chip-ID read of staged initialization. Other transfers
report `I2C_NACK_ADDR`. Preserve ambiguous NACKs, data NACKs, bus errors,
timeouts and short transfers as transport faults when probing optional slots.

## Hardware Integration Notes

- I2C address is selected by SDO: `0x76` when SDO is tied to GND, `0x77` when SDO is tied to VDDIO. Do not leave SDO floating.
- For I2C operation, tie CSB high to VDDIO before power-on reset. Driving CSB low can select SPI mode and interfere with I2C until POR.
- BME280 has separate VDD and VDDIO rails. Do not drive SDA, SCL, SDO, or CSB high while VDDIO is off.
- Use external SDA/SCL pullups to VDDIO for production hardware. Example internal pullups are bring-up aids, not a production signal-integrity design.
- Place local decoupling close to the sensor VDD/VDDIO/GND pins and keep humidity exposure away from condensation, contamination, and board heat sources.

### Shared Bus Guidance

The library does not own I2C. A production shared-bus application should own
the bus handle, pins, clock, pullups, timeout policy, reset/recovery procedure,
and lock/mutex outside the driver. Serialize all access to a shared driver instance, including cached
reads. Keep driver calls out of ISRs and call `tick()` from a task or
scheduler that is not blocked by console input. Transport callbacks must
complete synchronously and must not recursively call into the same
`BME280::BME280` instance.

See the [shared-bus guide](docs/PRODUCTION_SHARED_BUS_GUIDE.md) for a production integration pattern
covering an application-owned bus manager, driver-instance serialization,
finite transfer timeouts, scheduled measurement polling, shared-bus recovery,
and HIL evidence expectations.

### Humidity Handling

Humidity readings are for non-condensing environments. Soldering/reflow, contamination, condensation, or storage outside the operating range can temporarily shift humidity output. Treat the broad example self-test humidity range as a smoke check only; use application-specific plausibility limits and follow Bosch handling/reconditioning guidance for production calibration work.

## Health Monitoring

The driver tracks communication and device-resynchronization health:

```cpp
// Check state
if (device.state() == BME280::DriverState::OFFLINE) {
  Serial.println("Failure threshold reached");
  // OFFLINE is observational. The application still chooses whether and when
  // to probe, retry, resynchronize, reset, or stop using the device.
  BME280::Status st = device.recover();  // Non-reset synchronous resync
  if (!st.ok()) {
    Serial.println(st.msg);
  }
}

// Get current health-session statistics
Serial.printf("Failures: %u consecutive, %lu session total\n",
              static_cast<unsigned>(device.consecutiveFailures()),
              static_cast<unsigned long>(device.totalFailures()));
```

An admitted `begin()` or `startInitJob()` resets the health counters.
Tracking starts after successful initialization. Each successful tracked
transfer increments `totalSuccess()`. Transport
failures, plus semantic chip-ID/calibration/NVM/config-readiness failures found
during recovery, reset, or staged resynchronization, increment
`totalFailures()` and may move the driver to `DEGRADED` or `OFFLINE`.
`totalSuccess()` and `totalFailures()` saturate at `UINT32_MAX`;
`consecutiveFailures()` saturates at `UINT8_MAX` and resets to zero on the next
tracked transfer success. The counters do not wrap.

### Driver States

| State | Description |
|-------|-------------|
| `UNINIT` | No successful current session: never initialized, ended, or an admitted `begin()` / init job failed |
| `READY` | Initialized session with zero consecutive tracked failures; does not imply measurement readiness |
| `DEGRADED` | 1+ failures, below offline threshold |
| `OFFLINE` | Failure threshold reached; diagnostic only and does not block an explicit owner-directed operation |

These states describe tracked communication and semantic failures. A successful
tracked transfer can return health to `READY` while configuration remains dirty
or calibration remains invalid. Check the operation's returned `Status`;
`isOnline()` does not guarantee that a measurement can be requested.

## API Reference

### Lifecycle

- `Status begin(const Config& config)` - Reset local runtime state, initialize the driver, verify chip ID `0x60`, request sleep and confirm idle, check NVM readiness once, read calibration, apply config, and start a new health session
- `void tick(uint32_t nowMs)` - Process pending compatibility measurement operations; the supplied time is authoritative for this call and must share the application's monotonic timebase
- `void end()` - Zero-I2C, idempotent unbind that clears callbacks and cached runtime state; it does not put the sensor to sleep
- `bool isInitialized()` - True only while the current initialization session remains valid; an admitted failed `begin()` or init job clears it
- `const Config& getConfig()` - Reference to the driver's current configuration. Copy it before reinitializing the instance.
- `SensorSettings sensorSettings()` - Compact zero-I2C snapshot of typed chip settings, separate from transport/time/health policy

### Diagnostics

- `Status probe()` - Check device presence and chip ID through raw I2C without health tracking
- `Status recover()` - Synchronous non-reset resync; verifies identity, requests sleep and confirms idle before checking NVM readiness, reloads calibration, reapplies cached config, and invalidates cached samples on success
- `Status invalidateDeviceState()` - Zero-I2C owner boundary for removal, hotplug, or possible device replacement; measurements remain blocked until full initialization/resync reloads identity, calibration, and configuration
- `Status getSettings(SettingsSnapshot& out)` - Copy the current cached settings, diagnostics and sample without I2C, even before initialization
- `Status lastMeasurementStatus()` - Latest status recorded by the request, tick or staged forced measurement path

### Staged I2C Jobs

- `Status startInitJob(const Config& config)` - Reset local runtime state, validate/cache configuration, and start chunked initialization without I2C
- `Status startForcedMeasurementJob()` - Start a chunked forced-mode sample without I2C
- `Status startApplyConfigJob()` - Start a cached-config apply without I2C
- `Status startApplySettingsJob(const SensorSettings& settings)` - Validate and stage a whole typed settings update without I2C, then reuse the bounded apply job
- `Status startResyncJob()` - Start identity verification, bounded sleep/idle and NVM readiness, calibration reload, and config re-apply without resetting the sensor
- `Status startRecoveryJob()` - Compatibility alias for `startResyncJob()`; reports `JobKind::RESYNC` and does not reset
- `Status startSoftResetJob()` - Start an explicit `0xE0 = 0xB6` reset followed by full resynchronization
- `Status cancelJob(CancelReason reason)` - Cancel the active job without I2C; use `OWNER_REQUEST` or `DEADLINE_EXPIRED`
- `JobPollResult pollJob(uint32_t nowMs, uint8_t maxInstructions = 1)` - Advance the active job by at most the supplied callback budget

Every accepted start receives a nonzero `jobId`. `JobPollResult` reports that
identity, `JobKind`, public `JobPhase`, `JobState`, `Status`,
`ConversionState`, optional chip-phase deadline, and `callbacksUsed`
(`instructionsUsed` is a compatibility alias). A natural `DONE` or `FAILED`
result is returned by the single poll that reaches it; the next poll is idle and
a new start may be accepted immediately. A cancellation result is retained for
exactly one `pollJob()` retrieval. Until that retrieval, new jobs and fallible
hardware-facing synchronous APIs return `BUSY` with
`BusyReason::TERMINAL_RESULT_PENDING` and perform no I2C; `tick()` also performs
no I2C, cached reads remain available, and `end()` remains available for
zero-I2C teardown.

Start, cancel, and `end()` perform no transport callback. While a job is
`RUNNING` or `WAITING`, it exclusively owns hardware access: another job start
or a fallible synchronous hardware-facing API returns `BUSY` with
`BusyReason::STAGED_JOB_ACTIVE`; `tick()` performs no I2C. Cached snapshots and
zero-I2C `end()` remain available. The
application must retain its own end-to-end deadline, including queue time; an
expired owner deadline is represented by
`cancelJob(CancelReason::DEADLINE_EXPIRED)`. `phaseDeadlineMs` is only the
driver's current chip-phase deadline and must not replace or renew the owner
deadline.

After a successful forced trigger, `pollJob()` returns `WAITING` in
`FORCE_WAIT_TIME` even if it has callback budget left. The trigger poll's
timestamp precedes the write, so `phaseDeadlineActive` is false and
`phaseDeadlineMs` is zero. **Poll again promptly** with a current timestamp.
This call starts the full conversion wait without I2C, even with zero budget.
A delayed call adds latency. The grace period follows the scheduled end of
that wait, even if the first status check is late. Always check the active
flag because a valid deadline can wrap to zero.

`begin()` and `startInitJob()` are initialization boundaries, not transactional
reconfiguration calls. Once admitted, each clears the previous local runtime
state before validating the new configuration or touching I2C. If validation,
identity, calibration, or configuration then fails, the instance remains
`UNINIT`; the previous initialized session and cached sample are not restored.
To reuse the current settings, copy them first with `auto cfg = device.getConfig()`.
Passing the driver's own reference directly to either initialization call
would clear that configuration before validation. Use typed setters or
`startApplySettingsJob()` for runtime settings changes.

### Measurement

- `Status requestMeasurement()` - Start a forced measurement or schedule a fresh normal-mode cycle; returns `IN_PROGRESS` when accepted
- `bool measurementReady()` - True when `tick()` or a staged forced job has captured a fresh unread sample
- `Status getMeasurement(Measurement& out)` - Consume a fresh unread floating-point measurement; stale cached data is never returned as success
- `Status getRawSample(RawSample& out)` - Get the latest raw ADC sample plus per-channel validity flags after at least one capture
- `Status getCompensatedSample(CompensatedSample& out)` - Get fixed-point compensated values plus per-channel validity flags after at least one capture
- `Status getSampleEnvelope(SampleEnvelope& out)` - Get the atomically committed raw/fixed-point sample, timestamp, sequence, and config generation
- `SampleFreshness sampleFreshness()` - Classify the cached sample as `NONE`, `FRESH`, `STALE_AFTER_ERROR`, `STALE_AFTER_CONFIG_DIRTY`, or `STALE_AFTER_CONFIG_CHANGE`
- `bool sampleFresh(uint32_t nowMs, uint32_t maxAgeMs)` - True only when a cached sample is fresh and within the caller's age budget
- `Status getCalibration(Calibration& out)` - Return cached calibration coefficients
- `Status readCalibrationRaw(CalibrationRaw& out)` - Read the complete calibration image in exactly two bursts; `tp[25]` is register `0xA1` / `dig_H1`

In forced mode, `begin()` and `setMode(FORCED)` keep the hardware asleep
until an explicit trigger. Synchronous `requestMeasurement()` starts timing
after the write. If it detects an existing conversion, it allows one full
conversion interval plus readiness grace from detection. The first eligible
`tick()` checks status and reads data only when measuring has cleared.

In normal mode, `requestMeasurement()` schedules a wait of two estimated
conversions plus maximum standby. If the sensor keeps cycling as configured,
this allows a full conversion to start and finish after the request. The
first eligible `tick()` reads the last completed result in one eight-byte
burst without polling for idle. During a later conversion, register
shadowing keeps the burst coherent (Bosch sections 3.3.4 and 4.1).
Both modes use wrap-safe deadlines across `uint32_t` rollover.

A terminal status-read, raw-read, or compensation error ends the compatibility
request. Later `tick()` calls perform no I2C until the owner explicitly calls
`requestMeasurement()` again. If configuration becomes dirty, any pending/unread
readiness is cleared immediately while the last `SampleEnvelope` remains available
and is classified stale for diagnostics.

`ConversionState` exposes whether a forced conversion is `IDLE`, known
`IN_PROGRESS`, or `UNKNOWN_AFTER_TRIGGER_ERROR`. A trigger timeout or a
cancellation after the trigger may mean the write reached the chip; the driver
does not replay that write. The next staged forced job first reads
`status.measuring` in `FORCE_RECONCILE_STATUS`, waits if necessary, and issues a
new trigger only after the prior state is known idle. A synchronized steady
forced sample writes only `ctrl_meas`, then checks status and burst-reads data;
`ctrl_hum` is written during configuration apply, not before every sample.

After `tick()`, read `lastMeasurementStatus()` or the corresponding field
in `SettingsSnapshot`.
An accepted request sets `IN_PROGRESS`. Successful capture sets `OK` and
a failed capture records the original error. A second request while one is
pending can record `BUSY` without cancelling the first. Use
`SettingsSnapshot::measurementRequested` to check for pending work.

If the driver drops a pending request, it reports `CANCELLED` (detail 0).
Every accepted staged job cancels the request. So do `end()`,
`invalidateDeviceState()` and diagnostic writes that may reach a control,
configuration or reset register. A setter or `recover()` cancels it on
success or if failure leaves the device state uncertain.

A refused call or a failure without effect leaves the request pending.
A `softReset()` attempt cancels it even if the write fails. Once admitted,
`begin()` and `startInitJob()` cancel it even with an invalid configuration.

Only a new call to `requestMeasurement()` or `startForcedMeasurementJob()`
can replace `CANCELLED`. This also applies if you cancel a forced job.
Check the return value. `BUSY` leaves `CANCELLED` unchanged while a job runs
or its cancellation result is unread. Finish the job and read its result
before retrying. If the call returns `RESYNC_REQUIRED`, complete
`startResyncJob()` with `pollJob()` or call `recover()`. Both reload
calibration. Retry only after success.

### Sample lifetime

`getMeasurement()` consumes an unread sample once. The raw, fixed-point and
envelope getters are non-consuming and can return stale data. Check
`sampleFreshness()` and use `sampleFresh(nowMs, maxAgeMs)` when age matters.

| Event | Cached sample |
|-------|---------------|
| New measurement pending or failed | Previous data remains readable. With valid, unchanged settings, a non-OK measurement status gives `STALE_AFTER_ERROR`, including during `IN_PROGRESS`. |
| Dirty configuration or invalid calibration | Any retained sample is `STALE_AFTER_CONFIG_DIRTY`. |
| Successful staged settings apply, resync or reset | With valid calibration, a retained sample is `STALE_AFTER_CONFIG_CHANGE`. Applying settings alone cannot repair invalid calibration. |
| Successful synchronous setter or `recover()` | Cleared. A failed `recover()` preserves the envelope but can change freshness. |
| Admitted initialization, synchronous reset attempt or `end()` | Cleared, even if initialization or reset fails. |

### Configuration

- `Status validateSettings(const SensorSettings& settings)` - Pure, zero-I2C validation of enum values and channel dependencies.
  On failure the status is `INVALID_PARAM` and `Status::detail` carries a
  `SettingsValidationReason` naming the first offending field in declaration
  order (`OSRS_T`, `OSRS_P`, `OSRS_H`, `FILTER`, `STANDBY`, `MODE`,
  `SELECTION`). Initialization reports `INVALID_CONFIG` with the same detail.
- `Status setMode(Mode mode)` - Select `SLEEP`, `FORCED`, or `NORMAL`
- `Status setOversamplingT/P/H(Oversampling osrs)` - Configure temperature, pressure, or humidity oversampling
- `Status setFilter(Filter filter)` - Configure the IIR filter coefficient through a safe sleep/config/restore sequence
- `Status setStandby(Standby standby)` - Configure standby interval for normal mode through a safe sleep/config/restore sequence
- `Status softReset()` - Write `0xB6` to reset register `0xE0`, check NVM readiness once, reload calibration, reapply cached config, and invalidate cached samples
- `Status readChipId/readStatus/readCtrlHum/readCtrlMeas/readConfig(...)` - Read status/config registers
- `Status isMeasuring(bool& measuring)` - Read the measuring bit

Temperature oversampling must be enabled whenever pressure or humidity is enabled because
Bosch compensation requires `t_fine`. At least one measured channel must be enabled.
Invalid combinations are rejected in `begin()` and typed setters before touching I2C.

Configuration validation also requires address `0x76` or `0x77`; nonzero
`i2cTimeoutMs` and `nvmReadyTimeoutMs` values below `INT32_MAX`; and a nonzero
`conversionReadyTimeoutMs` small enough that adding it to two maximum
conversion estimates and maximum standby remains wrap-safe.
The driver normalizes a zero `offlineThreshold` to one in its cached configuration.

`startApplySettingsJob()` stages the desired settings in the same
`APPLY_CONFIG` state machine used by `startApplyConfigJob()`; it does not create
a second configuration engine. A failure or cancellation before any config
write succeeds or may have reached the device restores the prior cached
settings and synchronization state. Once a write has a possible hardware
effect, the desired settings remain the explicit resync target and
`ConfigSyncState::RESYNC_REQUIRED` prevents measurements until a complete
apply/resync succeeds. The last-good sample remains readable only with its
existing freshness/generation provenance.

The staged path is a whole-tuple apply: it always writes `config` (`0xF5`),
`ctrl_hum` (`0xF2`) and `ctrl_meas` (`0xF4`), so it resets the BME280 IIR filter
history even for a mode-only change. The synchronous single-field setters are
selective because they change one field: `setMode()` and `setOversamplingT/P()`
write only `ctrl_meas`, `setOversamplingH()` writes `ctrl_hum` then `ctrl_meas`,
and only `setFilter()` and `setStandby()` write `config`. To preserve IIR
history when changing mode or oversampling, use the corresponding setter.

Every typed settings change first queues `ctrl_meas` sleep, then reads
`0xF3..0xF4` in one callback to confirm both `status.measuring` is clear and
`ctrl_meas.mode` is SLEEP before writing any sleep-only register. Humidity
oversampling follows the Bosch latch rule: `setOversamplingH()` then writes
`ctrl_hum` followed by `ctrl_meas`. Filter and standby changes write `config`,
then restore normal mode when required. If the post-sleep status check remains
busy, later writes are skipped and `hardwareConfigDirty()` is set because
hardware mode may no longer match the cache. A final `0xF2..0xF5` readback must
match all driver-owned settings bits before the driver declares the hardware
synchronized. A mismatch returns `RESYNC_REQUIRED` and packs the evidence
into `Status::detail` as `0x00RREEAA` - register address in bits 16-23 (`0xF2`
ctrl_hum, `0xF4` ctrl_meas, `0xF5` config), expected driver-owned bits in 8-15,
actual driver-owned bits in 0-7. An idle device that ignored the sleep request
also returns `RESYNC_REQUIRED` before further settings or calibration access;
that mismatch compares only the `0xF4` mode bits against zero (SLEEP), using the
same packed format. Both mismatch paths mark hardware state dirty. The first
dirty-state error stays in `hardwareConfigDirtyError()` and the settings
snapshot until successful full configuration or teardown. A staged wait
can report a provisional `BUSY`. The same job's terminal failure or
cancellation replaces that provisional status.

A verified staged apply can restore configuration synchronization. If
calibration is invalid, use initialization, resync or reset to reload it
before measuring. `startRecoveryJob()` is the legacy name for non-reset
resync. Use `softReset()` or `startSoftResetJob()` for a deliberate reset.

### Probe, Begin, Recover, and Reset Diagnostics

`begin()` reads chip ID register `0xD0` once after configuration validation.
Applications should call it after the BME280 has completed POR and is reachable
on I2C. A value other than `0x60` returns `CHIP_ID_MISMATCH` with the observed
ID in `Status::detail`. A definite address NACK maps to `DEVICE_NOT_FOUND`;
timeouts, bus errors, data NACK, and generic I2C errors are preserved when the
transport reports them.

`probe()` is diagnostic-only. It uses raw I2C so it does not update health
counters or change an `OFFLINE` state. It maps only definite address NACK to
`DEVICE_NOT_FOUND`; other transport errors and chip-ID mismatch are returned
unchanged.

`begin()` and `recover()` request sleep and confirm both idle and SLEEP mode before
checking status bit `im_update`, so a normal-mode conversion cannot start a new
calibration-image copy between readiness and the calibration bursts.
`softReset()` checks the same bit after reset, when the device is already
quiescent. If a transition or NVM copy is still busy, the synchronous paths
return `BUSY` or `TIMEOUT` instead of hiding a polling loop. Transport errors
from status reads are preserved. Owners that need repeated readiness polling
without exceeding a per-poll callback budget should use `startInitJob()`,
`startResyncJob()`, or `startSoftResetJob()` and advance it with `pollJob()`.

The BME280 exposes factory calibration through read-only image registers after
the chip copies its internal NVM following POR or reset. This library exposes
no writable-NVM, trimming, or factory-programming API. Staged NVM-copy waiting
is bounded by `nvmReadyTimeoutMs` and the fixed 255-status-poll cap.

After a successful reset write, hardware config may be back at defaults. If an
NVM readiness check, calibration reload, validation, or config reapply fails,
`hardwareConfigDirty()` remains set with the root-cause status. A successful
`softReset()` or `recover()` reloads calibration, invalidates cached samples,
and clears dirty state only after the full cached configuration is reapplied.
Runtime reset/recover NVM readiness checks use health-tracked I2C, so a
status-read transport failure can move the driver to `DEGRADED` or `OFFLINE`
according to the configured failure threshold while preserving the root-cause
`Status`.

### Public I2C Transaction Shape

| API | Typical I2C transactions | Notes |
|-----|--------------------------|-------|
| `begin()` | chip ID read, sleep write, idle-status read, one NVM status read, calibration reads, full settings writes, settings readback | Quiesces first so calibration cannot race a normal-mode image copy; staged init owns repeated polling |
| `requestMeasurement()` in forced mode | One status read, then a `ctrl_meas` write only if idle | Tracks an existing conversion without retriggering |
| Eligible `tick()` in normal mode | One `0xF7..0xFE` burst read | Captures the latest complete result even during another conversion |
| Eligible `tick()` in forced mode | One status read, then one `0xF7..0xFE` burst if ready | A busy status defers capture or ends the request on timeout |
| `setMode()` / `setOversamplingT/P()` | sleep/desired `ctrl_meas` write, idle-status read, optional normal-mode restore, settings readback | Invalid settings are rejected before I2C; these setters never write `config` and therefore do not reset IIR history |
| `setOversamplingH()` | sleep/desired `ctrl_meas` write, idle-status read, `ctrl_hum` write, `ctrl_meas` latch, settings readback | `ctrl_meas` latches humidity oversampling |
| `setFilter()` / `setStandby()` | sleep write, idle-status read, `config` write, optional normal-mode restore, settings readback | Skips `config` and marks dirty if measuring persists after the sleep request |
| `recover()` | chip-ID read, sleep/idle sequence, one NVM status read, calibration reads, full settings writes and readback | Non-reset compatibility helper; OFFLINE does not block it |
| `softReset()` | reset write, one NVM status read, calibration reads, sleep/idle sequence, full settings writes and readback | Marks dirty if reset succeeds but any later step fails |
| Staged job starts / `cancelJob()` / `end()` | none | Zero-I2C state transitions |
| `pollJob(nowMs, budget)` | at most `budget` callbacks | Zero budget still permits bounded local-only phase transitions |

### Blocking Latency Bounds

All transport callbacks are synchronous and individually bounded by
`Config::i2cTimeoutMs`. The API has three operation classes:

- zero-I2C control and cached inspection, including staged starts,
  `cancelJob()`, `end()`, and snapshots;
- cooperative staged work, where each `pollJob()` call issues no more than its
  `uint8_t` callback budget;
- synchronous compatibility/diagnostic work, whose fixed transaction shapes
  are listed below.

| API | Blocking bound |
|-----|----------------|
| `begin()` | A fixed sleep-first sequence including one idle check, one NVM status read, and verified full settings apply; each transport callback receives `Config::i2cTimeoutMs` |
| `probe()` | One chip-ID register read through raw I2C, bounded by `Config::i2cTimeoutMs` |
| `requestMeasurement()` | Forced mode uses one status read and at most one mode write. Normal mode schedules work without I2C |
| `tick()` | No I2C before eligibility. Normal mode uses one burst. Forced mode uses one status read and at most one burst per eligible tick |
| Typed setters | Sleep/desired write, one idle-status read, only the needed settings writes, and one `0xF2..0xF5` readback |
| `recover()` | Chip-ID read, sleep/idle transition, one NVM status read, calibration reload, and verified full settings resync |
| `softReset()` | Reset write, one NVM status read, calibration reload, sleep/idle check and verified settings resync |

Staged readiness is bounded twice: by wrap-safe chip-phase deadlines and by
fixed counters. NVM readiness permits at most 255 status callbacks. Each
measuring/idle wait uses a 255-poll counter and can perform at most one final
status callback before reporting the poll-limit timeout. With no earlier
deadline or transport failure, the resulting worst-case callback counts are
519 for init or non-reset resync, 520 for explicit soft reset, 261 for config
apply, 258 for a forced job starting from known idle, and 514 for a forced job
that must first reconcile an ambiguous prior trigger. These are library
callback caps, not elapsed-time guarantees and not an application owner
deadline; callback duration and owner scheduling cadence remain external.

### Sample units and calibration

`Measurement` returns degrees Celsius, Pascals,
and percent RH; `CompensatedSample` returns `tempC_x100`, integer Pascals, and
`humidityPct_x1024` (Q22.10). Skipped channels have zero in the compensated
and floating-point outputs. Raw samples retain the register values.
Always check `temperatureValid`,
`pressureValid`, and `humidityValid` before using a channel. The raw Bosch
skipped sentinels are exposed as `cmd::RAW_PRESSURE_SKIPPED`,
`cmd::RAW_TEMPERATURE_SKIPPED`, and `cmd::RAW_HUMIDITY_SKIPPED`.
Raw validity follows the oversampling at capture time. An enabled channel
can produce the same numeric encoding as a skipped channel.

Calibration coefficients are read from `0x88..0xA1` and `0xE1..0xE7` during
`begin()`. `dig_T1` and `dig_P1` are unsigned 16-bit values; the other
temperature/pressure coefficients are signed 16-bit values. `dig_H4` and
`dig_H5` are signed 12-bit humidity coefficients packed across `0xE4`, `0xE5`,
and `0xE6`. Compensation follows the Bosch integer flow: temperature is computed
first to produce `t_fine`; pressure uses the 64-bit path with a divide-by-zero
guard; humidity is clamped to `0..100%RH`.

The IIR filter affects pressure and temperature only; humidity is not filtered
by the BME280 IIR path. Changing filter settings resets the hardware filter
memory, so the next sample seeds the filter again.

### Raw Register Access

- `Status readRegisters(uint8_t startReg, uint8_t* buf, size_t len)` - Read a contiguous tracked register block
- `Status writeRegisters(uint8_t startReg, const uint8_t* buf, size_t len)` - Write a contiguous tracked register block
- `Status readRegister(uint8_t reg, uint8_t& value)` - Read a single tracked register
- `Status writeRegister(uint8_t reg, uint8_t value)` - Write a single tracked register

`writeRegisters()` accepts 1 to 16 values and rejects ranges that extend
past `0xFF`. It sends register-address/value pairs because the BME280
increments its address only on reads (Bosch section 6.2).
For example, writing two values from `0xF4` sends `F4 v0 F5 v1`. The raw
API does not check register permissions or enforce sleep and latch rules.

Raw writes are diagnostic tools. Writes that overlap `ctrl_hum` (`0xF2`),
`ctrl_meas` (`0xF4`), `config` (`0xF5`), or `reset` (`0xE0`) are health-tracked
and mark `hardwareConfigDirty()` on success because they bypass the typed config
cache. Transport failures that may have partially reached those registers
preserve the original status in `hardwareConfigDirtyError()`. Call `recover()`,
`begin()`, a successful `softReset()`, or the corresponding staged resync/reset
job to restore synchronization after manual register edits.

### State

- `DriverState state()` - Current driver state
- `bool isOnline()` - True if READY or DEGRADED; does not probe reachability or guarantee synchronized settings, valid calibration, or measurement readiness

### Health

- `uint32_t lastOkMs()` - Timestamp of last success
- `bool lastOkTimeValid()` - Whether `lastOkMs()` came from an explicit or injected time source
- `uint32_t lastErrorMs()` - Timestamp of last failure
- `bool lastErrorTimeValid()` - Whether `lastErrorMs()` came from an explicit or injected time source
- `Status lastError()` - Most recent error
- `uint8_t consecutiveFailures()` - Failures since last success
- `uint32_t totalFailures()` - Tracked failure count in the current health session
- `uint32_t totalSuccess()` - Tracked success count in the current health session

Use the timestamp validity flags. Without a clock hook or an explicit
tick or poll time, the corresponding value is zero and its flag is false.
See **Health Monitoring** for counter and state transitions.

### Timing

- `uint32_t estimateMeasurementTimeUs(const SensorSettings&)` - Pure exact Bosch maximum-duration formula, without scheduling margin
- `uint32_t estimateMeasurementTimeMs(const SensorSettings&)` - Pure rounded scheduler estimate with the fixed 1 ms library margin
- `Status temperatureX100ToMilliC(...)` - Checked centi-Celsius to signed milli-Celsius conversion
- `Status humidityX1024ToMilliPercent(...)` - Checked Q22.10 percent to signed milli-percent conversion, rejecting input above 100%
- `bool isBme280ChipId(uint8_t)` - Pure identity check for chip ID `0x60`
- `uint32_t estimateMeasurementTimeUs()` - Exact Bosch maximum for current cached settings
- `uint32_t estimateMeasurementTimeMs()` - Rounded maximum plus the 1 ms scheduling margin
- `uint32_t getStandbyTimeMs()` - Nominal standby rounded up to whole milliseconds
- `uint32_t estimateNormalCycleMs()` - Full normal-mode cycle (measurement + standby)

A synchronous NVM check reads status once. If `im_update` is still set,
it returns `TIMEOUT` if the hook shows `nvmReadyTimeoutMs` has elapsed
and `BUSY` otherwise. Without the hook the synchronous check cannot
measure elapsed time. Staged polling uses the explicit poll clock.
In `NVM_POLL`, schedule a poll with callback budget before the active
deadline. Arriving exactly at the deadline returns `TIMEOUT` without a read.

Measurement timing uses the Bosch oversampling multipliers `SKIP=0`, `X1=1`,
`X2=2`, `X4=4`, `X8=8`, and `X16=16`:

```text
t_meas_us = 1250
          + (temperature enabled ? 2300 * osrs_t : 0)
          + (pressure enabled ? 2300 * osrs_p + 575 : 0)
          + (humidity enabled ? 2300 * osrs_h + 575 : 0)
estimateMeasurementTimeUs = t_meas_us
estimateMeasurementTimeMs = ceil((t_meas_us + 1000 safety margin) / 1000)
estimateNormalCycleMs = estimateMeasurementTimeMs + getStandbyTimeMs()
```

The normal-mode freshness wait uses two conversion estimates plus
`ceil(1.25 × nominal standby)`, accounting for the maximum standby tolerance
in Bosch table 1. This reserves 1250 ms for `MS_1000` and 79 ms for
`MS_62_5`. `estimateNormalCycleMs()` describes one nominal cycle.

## Examples

Both [Arduino](examples/01_basic_bringup_cli/main.cpp) and
[ESP-IDF](examples/idf/basic/main/main.cpp) provide a diagnostic CLI.
Use `help` for the full command list. Both frontends reject overlong
lines and validate complete settings commands before touching I2C.

| Task | Commands and behavior |
|------|-----------------------|
| Check a device | `addr [address]`, `probe`, `id`, `status` and `calib`. Select 0x76 or 0x77. SDO determines its physical address. |
| Read samples | `force` or `normal on` and `normal off`. |
| Inspect or change settings | `settings values` lists names, numeric codes and constraints. Use `mode`, `osrs`, `filter` or `standby` for individual settings. Queries show both chip and cached values. |
| Validate or apply all settings | `settings validate <mode> <t> <p> <h> <filter> <standby>` performs no I2C. With the same arguments, `settings start` stages the update and `settings set` runs it to completion. |
| Inspect registers | `reg <addr>` or `dump <addr> <1..32>` (alias `rregs`). Diagnostic `wreg <addr> <val>` bypasses the settings cache. Resynchronize after control or reset writes. |
| Check lifecycle and freshness | `end`, `invalidate` and `freshness [max_age_ms]` use no I2C. Use `recover` for resync or `reset` for soft reset. |
| Count transport attempts | `xfer_reset`, `xfer_stats` and `xfer_assert <read> <write> <total>` inspect or reset saturating example counters without accessing I2C. |
| Exercise the device | `stress N` and `stress_mix N` accept 1 to 100000 cycles. Mixed stress and `selftest` restore and verify the original settings. `selftest` uses loose plausibility ranges and cannot establish accuracy. |

### Example Helpers (`examples/common/`)

The Arduino example supplies these helpers outside the library API.

| File | Purpose |
|------|---------|
| `BoardConfig.h` | Pin definitions and Wire init for supported boards |
| `BuildConfig.h` | Compile-time `LOG_LEVEL` configuration |
| `Log.h` | Serial logging macros (`LOGE`/`LOGW`/`LOGI`) |
| `I2cTransport.h` | Wire-based I2C adapter with ESP32 callback timeout handling and example-only saturating counters |
| `I2cScanner.h` | I2C bus scanner with table output |
| `CliStyle.h` | Shared ANSI colors and CLI formatting helpers |
| `HealthView.h` | Compact health status display |

## Migration From v2.1.0 To v2.2.0

Version 2.2.0 retains the published transport and staged-job API while
correcting configuration, readiness, sample validity and recovery behavior.
Keep handling returned statuses and dirty/resync diagnostics; do not infer
success from an idle device alone. Review the
[2.2.0 changes](CHANGELOG.md#220---2026-09-12) and rebuild dependent firmware.
The older major-version migration follows for existing 1.x users.

## Earlier Migration From 1.x to 2.x

These are the breaking changes introduced at the `2.0.0` boundary; they still
apply when upgrading from any `1.7.x` release.

- Transport callbacks now return terminal-only `TransportResult`, not driver
  `Status`. Return exact physical write/read counts; perform one physical
  attempt; use a combined repeated-start register read; and never retry or
  recover the bus inside a callback. An `OK` result with short counts maps to
  `I2C_SHORT_TRANSFER`.
- `Status::msg` is now always derived from the canonical library
  `toString(Err)` table. Custom adapter/application message pointers passed to
  the legacy constructor are ignored; retain diagnostics in the typed code and
  numeric `detail` field.
- `CalibrationRaw::h1` was removed. Register `0xA1` is already `tp[25]`, and
  `readCalibrationRaw()` now performs two bursts instead of three callbacks.
- Use `SensorSettings` plus `startApplySettingsJob()` for cooperative whole-
  settings updates. The existing individual synchronous setters and
  `startApplyConfigJob()` remain available.
- Rebuild dependent firmware: public result/settings layouts and callback
  signatures changed, so this is a major-version migration.

## Validation

The Arduino example environments pin pioarduino
`platform-espressif32` `55.03.311`, which supplies Arduino-ESP32 `3.3.11` and
ESP-IDF `5.5.5`. The native ESP-IDF CI builds use `v5.3.2`. Consumers
choose their own platform version. Run the following commands from the
repository root. The local gate includes Python compilation and HIL plan
checks in addition to the automated CI jobs.

```text
python tools/check_core_timing_guard.py
python tools/check_cli_contract.py
python tools/check_hil_contract.py
python tools/check_idf_example_contract.py
python scripts/generate_version.py check
python tools/check_release_metadata.py
python -m py_compile tools/run_i2c_hil.py tools/check_hil_contract.py tools/check_release_metadata.py
python tools/test_run_i2c_hil_parser.py
python tools/test_check_package_contents.py
python tools/test_checker_contracts.py
python tools/run_i2c_hil.py --dry-run --out .pio/hil_dry_runs
python tools/run_i2c_hil.py --dry-run --include-job-api --out .pio/hil_dry_runs
doxygen Doxyfile
```

On Windows, all PlatformIO commands in this repository must use the checked-in
wrapper so the current user's VS Code-managed Core is selected:

```powershell
.\scripts\pio.cmd test -e native
.\scripts\pio.cmd run -e esp32s3dev
.\scripts\pio.cmd run -e esp32s2dev
.\scripts\pio.cmd pkg pack
```

On Linux, use `pio` in place of `.\scripts\pio.cmd` and run
`pio test -e native_sanitized` as in CI. The sanitizer build needs ASan and
UBSan runtimes that common Windows MinGW packages lack.

Then validate the generated archive and final diff:

```text
python tools/check_package_contents.py
python tools/check_release_metadata.py
git diff -- idf_component.yml
git diff --check
```

The pinned pioarduino component manager can back up `idf_component.yml` to
`.orig` and rewrite its YAML formatting during Arduino builds. The post-build
metadata check and manifest diff above expose this. Inspect any manifest
diff and restore only the build-generated changes before packing again; keep
any intentional edits. The backup is ignored, but the tracked manifest still
needs verification.

Remove the generated package tarball after local validation unless you are
preparing a release artifact.

The package manifest exports the library, examples, and maintained
documentation while excluding development-only CI, test, and validation tools.

Optional local ESP-IDF checks, when `idf.py` is installed:

```bash
idf.py -C examples/idf/basic set-target esp32s3
idf.py -C examples/idf/basic build
idf.py -C examples/idf/basic set-target esp32s2
idf.py -C examples/idf/basic build
```

Doxygen writes local HTML to `docs/doxygen/`. The HIL dry runs check plans
without communicating with hardware. Follow the [hardware validation procedure](docs/HARDWARE_VALIDATION.md)
for physical runs, artifact retention and qualification limits.

## Documentation

- [Documentation index](docs/README.md)
- [Register and timing reference](docs/BME280_Register_Reference.md)
- [Native ESP-IDF integration](docs/IDF_PORT.md)
- [Production shared-bus guide](docs/PRODUCTION_SHARED_BUS_GUIDE.md)
- [Changelog](CHANGELOG.md)

The examples are diagnostic CLIs. Production firmware must supply bus
locking, deadlines, scheduling and recovery policy. The source repository
also includes `CONTRIBUTING.md`, `AGENTS.md` and the `docs/MIGRATION_3X.md`
backlog for future breaking changes.

## License

MIT License. See [LICENSE](LICENSE).
