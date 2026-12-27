# BME280 functional bug audit

2026-12-25 · [`main` at `55f08ead34f7`](https://github.com/janhavelka/BME280/commit/55f08ead34f7895d5f93c5ea78b3e4497d6d579a)

**Review on 2026-12-27** · Both findings stand at medium severity. In both
cases the caller misses a sample and can detect the timeout. Neither probe
published stale data as fresh. Finding 2 corrects the conversion duration and
the proposed test in the [earlier report](https://github.com/janhavelka/BME280/blob/846eba0a1a3a33df43ac223c19b974386343acb0/docs/functional-audit-2026-12-25.md).

## Scope and evidence

The original audit covered the driver lifecycle, staged jobs, measurement
readiness, settings, calibration, compensation, transport contracts,
diagnostics, native tests and CI definitions. It reported two C++17 fake-bus
reproductions using g++ 15.1.0.

The follow-up review at `846eba0a1a3a` used the same driver, headers and tests
as `55f08ead34f7`. Separate timing probes using g++ 15.2.0 and the native
`FakeBus` reproduced both failures. The core timing guard and all 201 native
tests passed. The cited tests assume an idle sensor at the normal-mode read
or an instantaneous forced trigger, leaving both timelines below uncovered.
No SDK builds or hardware tests were run for this review.

Device references use the [Bosch BME280 datasheet](BME280_datasheet.pdf),
BST-BME280-DS001-24, revision 1.24 (February 2024). The cover and section 12
identify this revision despite the older page footers.

## 1. Normal-mode sampling can time out while the sensor is delivering valid measurements

**Retain · Medium severity.** The failure depends on the phase of the request
relative to the sensor cycle. The driver can miss every idle interval even
when the sensor completes conversions on schedule.

[Freshness interval](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L198-L209) ·
[Status check](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L680-L729) ·
[Data burst](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L2938-L2961) ·
[Existing tests](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L5030-L5126)

### Reproduction

Configure NORMAL, temperature X16, pressure and humidity skipped, 0.5 ms
standby and the default 20 ms grace. Model 38 ms conversions
and call `tick()` every millisecond. Request a sample as a conversion begins.
Bosch section 9.1 gives a 38.05 ms maximum. The [driver](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L423-L450)
adds 1 ms and rounds up to 40 ms. Allowing 1 ms for standby puts the first
eligible read at `2 × 40 + 1 = 81 ms`.

Conversions finish at 38 and 76.5 ms. The third runs from 77 to 115 ms.
All 21 status reads from 81 through 101 ms see `measuring` set. The driver
never reads the data. At 101 ms, `lastMeasurementStatus()` reports `TIMEOUT`.
The sample sequence stays unchanged and the previous sample is marked
`STALE_AFTER_ERROR`. Moving the request 20 ms later in the same cycle
allows one eight-byte burst and success 95 ms after that request.

### Recommended fix and regression test

Keep the normal-mode freshness wait. After it expires, allow a single
`0xF7..0xFE` burst even while `measuring` is set. Bosch sections 3.3.4
and 4.1 and table 21 explain why the latest completed result remains
readable. Shadowing ensures a coherent burst. Freshness still depends on
the sensor cycling as configured. Preserve forced-mode readiness checks.

Advance the fake data on each completed conversion.
Assert no early read, then one complete burst at 81 ms containing the second
result while the third conversion is running.

## 2. Staged forced conversion deadline starts before the trigger transfer completes

**Retain with corrected timing · Medium severity.** A successful but delayed
staged trigger can consume the chip-ready grace. A poll must still observe
`measuring` set at or beyond the deadline to reproduce this timeout.

[Callback contract](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L69-L83) ·
[Timeout defaults](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L324-L326) ·
[Trigger and status check](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1675-L1744) ·
[Grace deadline](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L3195-L3200) ·
[Existing test](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L6953-L6992)

### Timing correction and reproduction

For temperature and pressure X16 with humidity skipped,
Bosch section 9.1 gives a typical 65.5 ms and a maximum of
`1.25 + 2.3 × 16 + 2.3 × 16 + 0.575 = 75.425 ms`. The original 76 ms
is too long as an exact conversion duration. The failure reproduces at
both 65.5 and 75 ms.

Start a forced job from known idle with the default 50 ms I2C timeout
and 20 ms grace. In `pollJob(1000, 1)`, advance the clock 40 ms
before the trigger takes effect at 1040 ms. This fits the [shared-bus lock
and transfer budget](PRODUCTION_SHARED_BUS_GUIDE.md#transport-boundary).
Model a 75 ms conversion ending at 1115 ms.

The driver uses the poll's entry time for both deadlines. It publishes
1077 ms, then 1097 ms when polled at 1077 ms. At 1097 ms only 57 ms have
elapsed since the trigger. The job fails with `TIMEOUT` and commits no
sample. This reproduced with and without `Config::nowMs` and across
`uint32_t` rollover.

Skipping the 1097 ms poll and polling at 1115 ms instead allowed the job
to complete. Synchronous [`requestMeasurement()`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1913-L1925)
starts tracking after the write and succeeded with the same delay.

### Recommended fix and regression test

Preserve the [explicit poll clock contract](PRODUCTION_SHARED_BUS_GUIDE.md#measurement-task).
For example, start the wait from the first poll after trigger completion.
Calling [`_nowMs()`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L3229-L3236)
inside the trigger poll would still return its entry time.

Verify the job remains in progress at 1097 ms and captures one sample
once eligible and ready, within the callback budget. A 77 ms wait from
trigger completion ends at 1117 ms, so requiring capture exactly at
1115 ms would reject a valid implementation.
Cover both clock configurations, rollover and a genuinely stuck conversion.
