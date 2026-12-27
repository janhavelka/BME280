# Fix both BME280 measurement timing failures in one pass

Implement, test, review and push both fixes from the
[reviewed functional audit](../functional-audit-2026-12-25.md) on the current
branch. Work through verification and push. Leave release versions and tags
alone. The audit was checked at `3631777`. Inspect the current code first
and account for any intervening changes.

## Organize the work

1. Read [AGENTS.md](../../AGENTS.md), any applicable nested instructions,
   [CONTRIBUTING.md](../../CONTRIBUTING.md), the [CI workflow](../../.github/workflows/ci.yml)
   and the [validation gate](../../README.md#validation). Fetch, check the
   branch, upstream and local changes, and fast-forward only when safe.
   Use the existing branch and worktree. Preserve unrelated work, including
   staged hunks. Never stash, discard, force-push or bypass hooks.
2. **Spawn two subagents in parallel.** Give the first exclusive ownership
   of [the native tests](../../test/test_basic.cpp) for both findings,
   including the shared fake bus and Unity registration. Have the second
   independently trace both paths, challenge the timing assumptions, and
   check the public contracts, CLI and HIL expectations read-only. Ask for
   file references, concrete failure cases and any conflicting tests.
   You own driver and documentation edits, all Git mutations and all builds.
   Keep the shared files under one writer each. If delegation is unavailable,
   report that limitation and perform the same passes yourself.
3. Establish the native baseline. Have the test author add the two behavioral
   regressions first. Run them on the unchanged driver and record the actual
   failures before changing implementation or old timing expectations.
   Let the first regressions reach the observable failure before adding
   assertions about the revised phase or callback counts. The
   reviewed baseline had 201 passing tests. Inspect differences on the current
   branch. Never commit a deliberately failing suite.
4. Use the existing owners in [BME280.cpp](../../src/BME280.cpp). Keep
   [BME280.h](../../include/BME280/BME280.h) and
   [Config.h](../../include/BME280/Config.h) source compatible. Preserve
   enum values, public signatures, timeout defaults and the injected,
   non-owning transport. Keep the core deterministic and framework-neutral.
   No allocations, sleeps, retries, extra clock sources or background recovery.
   Limit changes to these two paths, their tests and affected documentation.

## 1. Capture the latest complete NORMAL result during conversion

Trace `requestMeasurement()`, `measurementReadinessIntervalMs()`, `tick()`,
`_readRawData()`, `_compensate()`, `_commitSample()` and
`_finishMeasurementRequest()`. Check the [Bosch datasheet](../BME280_datasheet.pdf),
revision 1.24, sections 3.3.4, 4.1 and 9.1, tables 1 and 21. A complete burst
is coherent during a later conversion. Freshness still depends on the
sensor continuing to cycle under the synchronized settings.

- Keep admission, staged-job exclusion, calibration and config checks,
  `ScopedTimeContext` and the wrap-safe NORMAL wait of two estimated
  conversions plus worst-case standby. Perform no I2C before eligibility.
- On the first eligible NORMAL tick, read exactly one eight-byte burst from
  `0xF7` through `0xFE`, even when `status.measuring` is high. Skip the
  status read entirely in this path. Keep the measuring check, grace,
  poll cap and forced conversion-state transitions in the FORCED path.
  Preserve sleep/configuration, reset, NVM and reconciliation checks.
- Share the tracked burst, compensation, commit and terminal error paths.
  Publish one complete sample with the tick timestamp. Preserve the previous
  envelope on error and expose the original status and detail. Later ticks
  must stay idle until an explicit new request.

### Prove the normal-mode behavior

Place the cases near `test_normal_mode_request_waits_for_fresh_cycle`.
Use `FakeBus`, `setBoschSyntheticCalibration()` and `setRawSample()`. Start a
request at the beginning of a 38 ms conversion with temperature X16, pressure
and humidity skipped, standby 0.5 ms and 20 ms grace. Model the cycle with
integer half-milliseconds, 76 active units followed by one standby unit.
Advance the fake ADC values on completion and derive the measuring bit from
the cycle. Use distinct values for each completed result.

- Tick every millisecond. Completions occur at 38 and 76.5 ms. The third
  conversion spans 77 to 115 ms. The driver estimate is 40 ms, so the first
  eligible tick is `2 × 40 + 1 = 81 ms`. The old driver misses the burst
  and reports `TIMEOUT` at 101 ms if polling continues.
- Count transactions relative to the request. Assert zero callbacks through
  80 ms, then one data burst, zero status reads and zero writes at 81 ms.
  Verify the second ADC result, channel validity, one sequence increment,
  sample and health timestamps, fresh state and one successful consumption.
  Check a late eligible tick while busy and a case crossing `uint32_t` wrap.
- With a previously committed sample, inject a data-read NACK with a distinct
  detail. Verify the mapped error, `lastErrorMs()`, cleared pending and
  unread flags, unchanged envelope and `STALE_AFTER_ERROR`. Confirm no
  silent retry. Keep existing FORCED stuck-measuring and error tests passing.

## 2. Give the staged FORCED job its entire conversion interval

Trace `startForcedMeasurementJob()`, `pollJob()`, `_startMeasurementTracking()`,
`_jobResult()`, `_failJob()`, `cancelJob()` and `_nowMs()`. Preserve the
[explicit poll clock contract](../PRODUCTION_SHARED_BUS_GUIDE.md#measurement-task).
The trigger poll's input predates its blocking write. Reading `_nowMs()`
inside that poll returns the same time. Do not call the clock hook directly,
add the bus timeout to the estimate, increase grace or change synchronous
`requestMeasurement()`.

Use the first subsequent poll as a conservative observation of completed
transport. Keep the existing phases and reuse the deadline-active flag.

1. After a successful `FORCE_TRIGGER` write, preserve pending measurement,
   clear unread readiness, set `_jobForcedTriggerMayHaveReached` and mark
   the conversion in progress.
   Keep `measurementStartMs` as the trigger poll timestamp for diagnostics.
   Enter `FORCE_WAIT_TIME` and return `WAITING` / `IN_PROGRESS` immediately,
   even with spare callback budget. Report the callbacks actually used,
   `phaseDeadlineActive == false` and `phaseDeadlineMs == 0`. Do not arm
   either conversion deadline from that poll's entry time.
2. In the **next invocation** of `pollJob()`, arm the conversion wait once
   from its explicit `nowMs`, including with budget zero or a repeated
   timestamp. This local step uses no callbacks. Publish the active deadline
   and derive the grace deadline from that same anchor. Use wrap-safe
   arithmetic. Zero is a valid wrapped timestamp. Subsequent polls must
   never restart either interval, including a late first status check.
3. Preserve bounded `FORCE_READ_STATUS` polling. If still measuring at
   timeout or poll exhaustion, fail with `TIMEOUT` and
   `UNKNOWN_AFTER_TRIGGER_ERROR`, without a burst. If status is already
   clear, allow capture even on a late poll. Retain exact transport errors,
   single-trigger behavior, callback accounting, job identity, cancellation,
   exclusive admission and reconciliation before a new trigger.
4. Document that the caller should poll promptly after the trigger to start
   the wait. A delayed next poll adds latency. The application keeps its
   original end-to-end deadline throughout.

### Prove the staged behavior

Extend the fake write path only for the selected forced `ctrl_meas` trigger.
Advance fake time by 40 ms **before** the write takes effect. Explicitly
set `i2cTimeoutMs = 50` because `makeConfig()` uses 10. Set grace to 20 ms,
temperature and pressure X16, humidity skipped. Use a 75 ms conversion
ready at 1115 ms. Bosch section 9.1 gives 75.425 ms maximum and the driver
waits 77 ms. Avoid the original audit's exact 76 ms duration.

| Poll time in ms | Budget | Expected result for a successful job |
|---|---|---|
| 1000 | 1 | One trigger takes effect at 1040. Return waiting with no active deadline. |
| 1040 | 0 | Arm 1117. Use zero callbacks. |
| 1077, 1097, 1115, 1116 | 1 each | Stay pending with deadline 1117. No I2C. The old code can time out at 1097. |
| 1117 | 1 | Read clear status once. Defer the burst because the budget is spent. |
| 1117 or later | 1 | Read one full burst, commit exactly once and return DONE. |

Run this sequence with and without `Config::nowMs` and across rollover.
Also exercise a trigger poll with spare budget, a zero-latency trigger
followed by a same-time arm poll, and a delayed arm poll. Check actual
callback deltas against `callbacksUsed`, `instructionsUsed` and the budget.
Preserve explicit health timestamps. No second trigger or `ctrl_hum` write.

- With measuring stuck high, expect an active grace deadline of 1137,
  waiting at 1136 and terminal timeout at 1137 with no data read. Also
  check a late clear status. With the clock fixed at the first eligible
  status time and measuring high, verify 255 waiting status reads followed
  by one final status read that times out. Preserve the documented 258
  and 514 total callback upper bounds for idle and reconciliation starts.
- Cancel between trigger and arming. Verify zero I2C, preserved sample,
  ambiguous conversion state, exactly one retained terminal result and
  status reconciliation before any new trigger. Cover reconciliation and
  the new trigger sharing a poll when budget permits.
- Update the immediate-deadline assertions in
  `test_forced_measurement_job_budget_and_raw_fixed_outputs` and
  `test_forced_job_wrap_and_conversion_timeout_are_independent`.
  Assert both the inactive and armed snapshots. Insert the
  explicit arming poll before advancing fake time in affected success,
  failure and stuck-status tests. `pollUntilTerminal()` does not advance
  time. Preserve existing error, poll-limit and callback assertions.
  Register every new case with `RUN_TEST` in the native suite.

## Integrate, audit your own work and verify

- Update public Doxygen, [README](../../README.md) measurement and staged
  scheduling guidance, both transaction and blocking-bound tables, and the
  [shared-bus guide](../PRODUCTION_SHARED_BUS_GUIDE.md). Record both fixes
  under Unreleased / Fixed in [CHANGELOG.md](../../CHANGELOG.md). Check
  example and HIL assumptions, including zero for an inactive deadline.
  Preserve CLI parity, checker strength and historical evidence.
- **Self-audit the complete diff.** Trace each timeline manually against the
  implementation. Check the pre-arm gap, wrap, busy admission, timeouts,
  lost or repeated triggers, stale samples, health counters and recovery.
  Have the independent reviewer audit the integrated diff and tests for
  missing cases or weakened assertions. Resolve each objection against code
  or a focused test, fix confirmed issues and rerun affected checks.
- Use the [canonical validation commands](../../README.md#validation).
  Run the core timing guard, native Unity suite, relevant contract checks,
  Doxygen and diff checks. On Windows use only `.\scripts\pio.cmd` for
  PlatformIO. If the managed Core is missing, stop and report it per
  AGENTS.md. Keep generated files and build artifacts out of commits.
- After checks pass, the lead stages only owned hunks, commits and pushes
  each meaningful completed chunk on the existing branch. Batch related
  verification. This changes observable scheduling behavior, so verify
  the complete CI run for the **exact final pushed SHA** through the terminal.
  Use the existing workflow triggers. Check both ESP32 targets, native and
  sanitized tests, library validation and both ESP-IDF builds. Fix failures
  at their cause, push and recheck the new SHA. Confirm upstream sync.
- Report each finding's fix, before/after evidence and test names, the
  extra poll and its latency, reviewer findings and dispositions, local and
  CI results, final SHA and sync status. Separate simulated results from
  hardware evidence. Identify any blocked or unrun checks and residual risks.
  Do not claim hardware validation from a dry run or SDK build.
