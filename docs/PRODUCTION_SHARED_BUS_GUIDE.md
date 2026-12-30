# BME280 Production Shared-Bus Guide

Use one bus manager for all devices and serialize access to each BME280
instance. The driver receives bounded callbacks through `BME280::Config`.
The code below illustrates the owner task. Supply the bus handles, mutex,
deadline, scheduling and publication helpers from your application.

## Ownership Model

Application-owned resources:

- I2C peripheral, bus/device handles, pins, clock, pull-ups, and timeout policy.
- A bus mutex used by every device on the shared bus.
- A driver-instance mutex or single owner task for each `BME280::BME280`
  instance.
- The monotonic clock used by `Config::nowMs`, `pollJob(nowMs, ...)`, and
  `tick(nowMs)`.
- End-to-end operation deadlines, including time spent queued before a library
  job starts.
- Power/reset GPIOs and any bus recovery/reset procedure.
- Retry, backoff, degraded/offline policy, and field telemetry.

Driver-owned state:

- Cached BME280 configuration and calibration.
- Measurement scheduling state.
- One fixed-memory staged job, including nonzero identity, public phase,
  chip-phase deadline, conversion state, and terminal status.
- Cached raw and compensated samples.
- Health counters and dirty-state diagnostics.

Do not call BME280 public APIs from an ISR. An ISR should notify a task, set an
atomic flag, or enqueue work that a task handles later.

## Owner task

Prefer a single BME280 owner task when the application has multiple tasks:

```text
application tasks
    |
    | enqueue requests / read latest published sample
    v
BME280 owner task
    |
    | owns BME280 instance mutex or is the only caller
    v
BME280::BME280 driver
    |
    | Config::i2cWrite / Config::i2cWriteRead
    v
application I2C bus manager
    |
    | owns shared bus mutex and finite transfer timeout
    v
I2C peripheral shared with other devices
```

This keeps driver state serialized and avoids mixing console, telemetry, and
sensor work into the same call path.

## Transport Boundary

The transport callbacks are terminal adapters for exactly one physical attempt.
They must be small, synchronous, bounded, non-recursive, and must not retry or
recover the bus:

```cpp
struct BusContext {
  I2cHandle bus;
  Mutex* busMutex;
  uint32_t maxTimeoutMs;
};

BME280::TransportResult bmeWrite(uint8_t addr,
                                 const uint8_t* data,
                                 size_t len,
                                 uint32_t timeoutMs,
                                 void* user) {
  auto* ctx = static_cast<BusContext*>(user);
  if (ctx == nullptr || ctx->busMutex == nullptr || data == nullptr || len == 0) {
    return BME280::TransportResult::Error(BME280::TransportErr::OTHER, -1);
  }

  // Deadline and remainingMs() are application helpers using one monotonic
  // clock. The callback budget includes both lock acquisition and transfer.
  const Deadline deadline =
      Deadline::afterMs(clampTimeout(timeoutMs, ctx->maxTimeoutMs));
  LockGuard lock(*ctx->busMutex, deadline.remainingMs());
  if (!lock.locked()) {
    return BME280::TransportResult::Error(BME280::TransportErr::TIMEOUT,
                                          BUS_LOCK_TIMEOUT);
  }

  // Exactly one mutating transfer; never replay this call in the adapter.
  const uint32_t transferBudgetMs = deadline.remainingMs();
  if (transferBudgetMs == 0) {
    return BME280::TransportResult::Error(BME280::TransportErr::TIMEOUT,
                                          CALLBACK_DEADLINE_EXPIRED);
  }
  I2cResult result =
      i2cTransmit(ctx->bus, addr, data, len, transferBudgetMs);
  return mapI2cResult(result, len, 0);
}

BME280::TransportResult bmeWriteRead(uint8_t addr,
                                     const uint8_t* txData,
                                     size_t txLen,
                                     uint8_t* rxData,
                                     size_t rxLen,
                                     uint32_t timeoutMs,
                                     void* user) {
  auto* ctx = static_cast<BusContext*>(user);
  if (ctx == nullptr || ctx->busMutex == nullptr || txData == nullptr ||
      rxData == nullptr || txLen == 0 || rxLen == 0) {
    return BME280::TransportResult::Error(BME280::TransportErr::OTHER, -2);
  }

  const Deadline deadline =
      Deadline::afterMs(clampTimeout(timeoutMs, ctx->maxTimeoutMs));
  LockGuard lock(*ctx->busMutex, deadline.remainingMs());
  if (!lock.locked()) {
    return BME280::TransportResult::Error(BME280::TransportErr::TIMEOUT,
                                          BUS_LOCK_TIMEOUT);
  }

  // One combined pointer-write/repeated-START/read transaction, with no STOP
  // between phases and no adapter retry.
  const uint32_t transferBudgetMs = deadline.remainingMs();
  if (transferBudgetMs == 0) {
    return BME280::TransportResult::Error(BME280::TransportErr::TIMEOUT,
                                          CALLBACK_DEADLINE_EXPIRED);
  }
  I2cResult result = i2cTransmitReceive(ctx->bus, addr, txData, txLen,
                                        rxData, rxLen, transferBudgetMs);
  return mapI2cResult(result, txLen, rxLen);
}
```

Lock acquisition and transfer share a single timeout. `clampTimeout()` takes
the smaller of the two limits. For a strict end-to-end deadline, also cap it
at the remaining owner time. A zero lock budget must return immediately.
Release the bus mutex on every return path. Serialize driver calls separately
with a driver mutex or by routing them through one owner task.

Pass the actual byte counts to `TransportResult::Complete()`. In particular,
`mapI2cResult()` must use the counts reported by the controller when available.
If either count differs from the requested length, the core maps an `OK`
result to `Err::I2C_SHORT_TRANSFER`. Preserve distinguishable transport errors.

- definite address NACK: `TransportErr::NACK_ADDRESS`;
- definite data NACK: `TransportErr::NACK_DATA`;
- transfer timeout: `TransportErr::TIMEOUT`;
- bus/arbitration fault: `TransportErr::BUS`;
- phase-ambiguous NACK or another platform failure: `TransportErr::OTHER`.

The driver retains the adapter diagnostic in `Status::detail`. A definite
address NACK maps to `DEVICE_NOT_FOUND` during synchronous `begin()`,
`probe()` or the initial chip-ID read of a staged init. Other transfers
report `I2C_NACK_ADDR` for the same transport error.

## Cooperative Driver Initialization

```cpp
static BusContext busCtx{sharedBus, &sharedBusMutex, 50};
static BME280::BME280 bme;

BME280::Config makeBme280Config() {
  BME280::Config cfg;
  cfg.i2cWrite = bmeWrite;
  cfg.i2cWriteRead = bmeWriteRead;
  cfg.i2cUser = &busCtx;
  cfg.nowMs = appMonotonicMs;
  cfg.timeUser = nullptr;
  cfg.i2cAddress = 0x76;     // 0x76 for SDO=GND, 0x77 for SDO=VDDIO
  cfg.i2cTimeoutMs = 50;     // finite transport timeout
  cfg.nvmReadyTimeoutMs = 10;
  cfg.conversionReadyTimeoutMs = 20; // chip-ready grace, not bus timeout
  cfg.mode = BME280::Mode::FORCED;
  return cfg;
}
```

For a shared-bus owner, prefer the staged API. Every start performs validation
and fixed-memory state setup but no I2C. Save the nonzero identity immediately:

```cpp
struct ActiveBmeJob {
  bool active = false;
  uint32_t jobId = 0;
  uint64_t ownerDeadlineMs = 0; // chosen and retained by the application
};

ActiveBmeJob activeBme;

BME280::Status startBme280Init(uint64_t ownerDeadlineMs) {
  if (appMonotonicMs64() >= ownerDeadlineMs) {
    return BME280::Status::Error(BME280::Err::DEADLINE_EXPIRED);
  }
  BME280::Status st = bme.startInitJob(makeBme280Config());
  if (st.inProgress()) {
    activeBme = {true, bme.jobId(), ownerDeadlineMs};
  }
  return st;
}
```

Use one monotonic clock for the application's 64-bit deadline and the
driver's 32-bit timestamp. The owner advances an active job once per
scheduling opportunity.

When a poll returns in `NVM_POLL`, give the next poll at least one
callback **before** the active deadline. The driver checks for timeout
before reading status. With a one-callback budget the idle check can
consume the entire poll and start the NVM deadline from that poll's
entry time. Allow for the transfer, bus contention and scheduling delay
when choosing `nvmReadyTimeoutMs`. A 10 ms polling period can exhaust
the default 10 ms timeout before the first NVM read.

```cpp
void pollBmeJob(uint64_t nowMs) {
  if (!activeBme.active) {
    return;
  }
  const uint32_t nowLow32 = static_cast<uint32_t>(nowMs);
  BME280::JobPollResult result;

  if (nowMs >= activeBme.ownerDeadlineMs) {
    BME280::Status cancelled =
        bme.cancelJob(BME280::CancelReason::DEADLINE_EXPIRED); // zero I2C
    if (cancelled.code != BME280::Err::DEADLINE_EXPIRED) {
      activeBme = {};
      publishBmeFault(cancelled);
      return;
    }
    result = bme.pollJob(nowLow32, 0); // retrieve retained result exactly once
  } else {
    result = bme.pollJob(nowLow32, 1); // at most one transport callback
  }

  if (result.jobId != activeBme.jobId) {
    activeBme = {};
    publishBmeIdentityFault(result.jobId);
    return;
  }

  if (result.state == BME280::JobState::RUNNING ||
      result.state == BME280::JobState::WAITING) {
    return;
  }
  const uint64_t deadline = activeBme.ownerDeadlineMs;
  activeBme = {};
  switch (result.state) {
    case BME280::JobState::DONE:
      if (appMonotonicMs64() >= deadline) {
        publishBmeFault(BME280::Status::Error(BME280::Err::DEADLINE_EXPIRED));
      } else {
        publishBmeJobSuccess(result);
      }
      break;
    case BME280::JobState::FAILED:
    case BME280::JobState::CANCELLED:
    case BME280::JobState::TIMED_OUT:
      publishBmeFault(result.status);
      break;
    default:
      publishBmeIdentityFault(result.jobId);
      return;
  }
}
```

Capture `DONE` or `FAILED` on the poll that returns it. A callback can finish
after the owner's deadline. The example reports a late `DONE` to the caller
as an owner timeout. The job still completed and its hardware effects stand.
On an unexpected job ID or rejected cancellation, stop scheduling that
request. Resolve driver ownership before accepting further work.

An accepted cancellation retains its terminal result until the next
`pollJob()`. While it is pending, new jobs and fallible synchronous hardware
operations return `BUSY`, and `tick()` performs no I2C. Zero-I2C `end()`
discards the job and any retained job result.

Use `JobPollResult::phaseDeadlineMs` only when `phaseDeadlineActive` is true.
It bounds NVM, conversion or idle readiness and must never replace, extend
or restart `ownerDeadlineMs`. The owner may log
`JobPhase`, `phaseDeadlineActive`, `phaseDeadlineMs`, `callbacksUsed`, and
`ConversionState` as bounded progress evidence.

For I2C operation, tie CSB high to VDDIO before power-on reset. Do not leave SDO
floating. Do not drive SDA, SCL, SDO, or CSB high while VDDIO is off.

## Measurement Task

After successful initialization in forced mode, call
`startForcedMeasurementJob()`, save its new job ID and owner deadline, and
advance it with `pollJob(now, 1)`. On timely success, use
`getSampleEnvelope(sample)` to read the committed sample, timestamp, sequence
and configuration generation without touching I2C.

After a successful forced trigger, the poll returns `WAITING` in
`FORCE_WAIT_TIME` with `phaseDeadlineActive == false` and
`phaseDeadlineMs == 0`. Schedule another poll promptly using a fresh
clock reading, even if the millisecond value has not changed. A budget
of zero is sufficient. This call sets the conversion deadline once, so time
spent acquiring the bus and writing the trigger cannot consume the sensor's
conversion interval. A delayed poll adds latency. Keep the original
`ownerDeadlineMs` and check it before every poll.

With temperature and pressure at X16 and humidity skipped, the estimated
wait is 77 ms. If a trigger poll starts at 1000 ms and its write completes
at 1040 ms, a poll at 1040 ms starts the wait ending at 1117 ms. With
20 ms of grace, a busy status at 1137 ms ends the job with `TIMEOUT`.
A late status check does not extend grace. If the status is already clear,
the job can read the sample within the remaining callback budget. Use the
active flag to distinguish an inactive deadline from one that wraps to zero.

### Scheduling with requestMeasurement() and tick()

For a single owner that can afford multiple transfers in one call, use
`requestMeasurement()` and `tick(nowMs)` after initialization. Call this
function on each scheduler tick. Set `due` when a sampling period starts.
The owner skips periods that arrive during an outstanding request.

```cpp
bool capturePending = false;  // Private to the owner of this instance.

void serviceCapture(bool due) {
  if (!capturePending) {
    if (due) {
      const BME280::Status request = bme.requestMeasurement();
      capturePending = request.inProgress();
      if (!capturePending) {
        publishBmeFault(request);
      }
    }
    return;
  }

  bme.tick(appMonotonicMs(nullptr));
  BME280::Status status = bme.lastMeasurementStatus();
  if (status.inProgress()) {
    return;
  }
  capturePending = false;
  BME280::Measurement sample{};
  if (status.ok()) {
    status = bme.getMeasurement(sample);
  }
  if (!status.ok()) {
    publishBmeFault(status);
    return;
  }
  if (sample.temperatureValid) publishTemperature(sample.temperatureC);
  if (sample.pressureValid) publishPressure(sample.pressurePa);
  if (sample.humidityValid) publishHumidity(sample.humidityPct);
}
```

If another operation cancels the request, the next `serviceCapture()`
clears `capturePending` and reports [`CANCELLED`](../README.md#measurement)
once. Keep `due` false until the operation finishes. Read any retained job
result before retrying. If the request returns `RESYNC_REQUIRED`, complete
`startResyncJob()` with `pollJob()` or call `recover()`. Both reload
calibration. Keep `due` false until recovery succeeds.

`requestMeasurement()` returns `INVALID_CONFIG` if no `Config::nowMs` hook is
injected. `pollJob(nowMs, ...)` and `tick(nowMs)` use their explicit argument as
the time source for chip phases and health updates during that call; the hook is
used by synchronous calls outside those scopes. All must use the same monotonic
clock. If neither an explicit call time nor the hook is available, health time
values are zero and `lastOkTimeValid()` / `lastErrorTimeValid()` are false.

In forced mode, the device returns to sleep after conversion. A timeout or
cancellation after the trigger can leave `ConversionState` as
`UNKNOWN_AFTER_TRIGGER_ERROR`; the next staged forced job reconciles
`status.measuring` before it may issue one new trigger. The driver never replays
an ambiguous trigger. Once settings are synchronized, steady forced sampling
writes only `ctrl_meas`. Configuration apply already latched `ctrl_hum`.
An ambiguous existing forced conversion receives one full configured
conversion interval plus readiness grace.

In normal mode, budget one burst and no status read on the first eligible
`tick()`. The wait covers two estimated conversions and maximum standby.
Freshness depends on continued cycling at the configured rate. Bosch
sections 3.3.4 and 4.1 describe how one `0xF7..0xFE` burst returns a
coherent result even when a subsequent conversion is underway. In forced
mode, budget one status read per eligible tick and one burst when ready.
Both modes use wrap-safe deadlines across `uint32_t` rollover.

`hasSample()` indicates that a sample is cached. Use
`sampleFreshness()` or `sampleFresh(nowMs, maxAgeMs)` before publishing data.
`STALE_AFTER_ERROR` includes a refresh still in progress.
`STALE_AFTER_CONFIG_DIRTY` indicates unsynchronized configuration or invalid
calibration. `STALE_AFTER_CONFIG_CHANGE` means the sample belongs to an older
configuration generation.
Dirty transitions clear pending/unread measurement readiness but preserve the
last `SampleEnvelope` for explicitly stale diagnostics. Terminal status-read,
raw-read, or compensation errors end the request, so later `tick()` calls perform
no I2C until the owner explicitly requests another measurement.

## Owner-Managed Integration Checklist

For an application that already owns a device queue or sensor-candidate policy,
keep one owner-private BME280 adapter and preserve these boundaries:

- advance a staged operation with `pollJob(nowMs, 1)` so one owner poll performs
  at most one transport callback;
- retain the application's original end-to-end deadline across queueing and all
  polls; a library chip-phase deadline must never replace or renew it;
- accept a sample only when every application-required channel validity flag is
  true, and use the checked fixed-point conversion helpers for integer units;
- map only definite address NACK / `DEVICE_NOT_FOUND` to optional absence;
  identity, calibration, timeout, data-NACK, bus, and compensation failures are
  faults;
- evaluate `sampleFreshness()` as well as cached values, and do not publish a
  stale last-good sample as the result of a failed current request;
- on removal or possible replacement, call zero-I2C
  `invalidateDeviceState()` and require a complete init/resync before measuring;
  an ACK alone does not prove cached calibration belongs to the current device;
- keep candidate selection, retries, aggregate health, recovery/backoff,
  application units, and publication policy in the application owner.

These are integration requirements, not hardware-validation claims. Validate
the final adapter with its actual queue, deadline, hotplug, shared-bus, and fault
policy.

## Shared Bus With Other Devices

Every device adapter on the bus should use the same bus manager and finite
timeout policy. Avoid long work while holding the bus mutex. Do not call a
BME280 public API from inside another device callback, and do not call another
driver from inside the BME280 transport callbacks.

If another device needs a bus reset, treat it as an application-level event:

1. Pause new requests and let any in-flight callback finish within its timeout.
2. Cancel active staged work and retrieve any retained cancellation result.
   Clear the owner's pending capture flag. If the sensor may have lost state,
   check the result of `invalidateDeviceState()` before proceeding.
3. Acquire the bus manager lock with a finite timeout. Perform the platform
   recovery and update any bus or device handles in the callback context.
4. Release the bus lock before polling the driver. Its callbacks must acquire
   the same lock. Report any recovery error before resuming transfers.
5. From task context, use `startResyncJob()` for an initialized instance or
   `startInitJob()` when initialization is incomplete. Keep the original
   deadline for any request still in progress.
6. After successful synchronization, request a fresh sample before publishing
   BME280 data again.

## Recovery Policy

An admitted `begin()` or `startInitJob()` resets the health counters before
validating the configuration. After initialization, consecutive tracked
transport or device-state failures yield `DEGRADED` below the failure
threshold and `OFFLINE` at or above it. A threshold of one makes the first
failure sufficient for `OFFLINE`.

`OFFLINE` is an observational failure-threshold state, not an I2C admission
gate. The owner may still perform an explicit probe, retry, resync, or reset; a
successful tracked transaction returns health to `READY`. `probe()` remains a
raw diagnostic and does not itself clear `OFFLINE`.

`startResyncJob()` is the cooperative non-reset path. The legacy
`startRecoveryJob()` is an alias and reports `JobKind::RESYNC`. Synchronous
`recover()` also performs no reset. A successful `recover()` reloads
calibration, reapplies cached configuration, clears dirty state, and invalidates
cached raw and compensated samples. A failed `recover()` leaves pre-existing
cached samples unchanged; publish them only if your application explicitly
accepts stale data and records `sampleFreshness()`.

`startSoftResetJob()` is the separate explicit reset operation. Its first
callback writes `0xB6` to `0xE0`; after identity verification it confirms the
device is idle, then performs bounded NVM-copy readiness, calibration reload,
and configuration apply. Init and non-reset resync use the same sleep-first
ordering so normal-mode `im_update` activity cannot race calibration reads. Do
not turn a transport or shared-bus recovery automatically into a BME280 reset.

For a whole runtime settings change, build a `SensorSettings` value, call the
pure `validateSettings()`, then call zero-I2C `startApplySettingsJob()`. It uses
the same fixed APPLY_CONFIG phases as cached reapply. Before a config write has
any possible effect, failure/cancellation restores the prior cached settings.
After a successful or ambiguous write, the desired settings remain the explicit
resync target and `RESYNC_REQUIRED` blocks measurement until a full apply or
resync succeeds. This makes partial hardware state visible without asking the
application to duplicate the register sequence.

Reserve raw register writes for diagnostics. A successful or ambiguous write
that overlaps `ctrl_hum`, `ctrl_meas`, `config` or `reset` marks the configuration
dirty. Use `startResyncJob()` or `recover()` to verify identity, reload
calibration and apply the cached settings before sampling again.

The driver exposes no writable-NVM, calibration-trim, or factory-programming
API. It only waits for the BME280's internal calibration NVM copy to finish
after POR/reset and reads the image registers. Cooperative NVM polling is
bounded by `Config::nvmReadyTimeoutMs` and a fixed 255-status-callback cap.

## Operation Classes and Bounds

| Class | Operations | Bound |
| --- | --- | --- |
| Pure/zero-I2C | settings validation/timing/unit helpers, staged starts, `cancelJob()`, `end()`, cached snapshots | No transport callback |
| Cooperative | `pollJob(nowMs, budget)` | At most `budget` callbacks; zero budget may advance local-only phases |
| Synchronous compatibility | `begin()`, `recover()`, `softReset()`, setters, request/tick, register diagnostics | Fixed transaction shape; each callback receives `i2cTimeoutMs` |

Each measuring/idle readiness phase uses `conversionReadyTimeoutMs` plus a
fixed 255-poll counter and can perform at most one final status callback before
the poll-limit error. With no earlier phase deadline or transport failure, the
staged cumulative callback caps are 519 for init or non-reset resync, 520 for
explicit soft reset, 261 for config apply, 258 for a forced job starting from
known idle, and 514 when a forced job first reconciles an ambiguous conversion.
These are callback-count caps only. They do not define an overall application
deadline or elapsed-time guarantee; the bus-manager timeout, owner scheduling
cadence, queue time, and application deadline remain outside the library.

`readCalibrationRaw()` uses one 26-byte burst for `0x88..0xA1` followed by
one 7-byte burst for `0xE1..0xE7`. The first burst includes the H1 byte in
`CalibrationRaw::tp[25]`.

## HIL Evidence Expectations

Before claiming production hardware readiness for a shared-bus integration,
record evidence beyond host tests:

- exact firmware commit and dirty flag;
- board, MCU target, BME280 module, address strap, CSB state, rails, pull-ups,
  pins, and bus speed;
- `chipid` or `reg 0xD0` showing `0x60`;
- forced-mode sleep-return evidence through post-`force` `reg 0xF4` and
  `status`;
- repeated normal-mode reads if the application uses normal mode;
- reset/recover dirty-state evidence;
- protected fault-injection results if fault recovery is claimed;
- environmental reference readings and tolerances if accuracy is claimed;
- shared-bus contention or coexistence test notes for the other devices on the
  bus.

Use the [hardware validation guide](HARDWARE_VALIDATION.md) for the HIL
procedure, evidence schema and result ledger.

For a shared-bus production claim, add application-level evidence:

- at least one other device active on the same bus during BME280 sampling;
- lock-timeout behavior when the bus manager is intentionally held too long;
- a bounded retry/backoff decision after BME280 address NACK or timeout;
- recovery after a fault injected by another bus client, if that claim is made;
- scheduler evidence that `pollJob()` or `tick()` runs under expected load;
- proof that no ISR directly calls BME280 public APIs.
