# BME280 functional bug audit

2026-12-25 · [`main` at `55f08ead34f7`](https://github.com/janhavelka/BME280/commit/55f08ead34f7895d5f93c5ea78b3e4497d6d579a)

**2 confirmed functional bugs.**

## Scope and evidence

Framework-independent driver lifecycle, staged jobs, normal and forced measurement readiness, settings admission and verification, calibration and compensation, transport contracts, diagnostics, native test coverage and CI definitions.

Reviewed the implementation, documented timing and callback contracts, native tests and Bosch datasheet section 4.1 (p. 23). Compiled and ran two independent C++17 fake-bus probes using g++ 15.1.0 against the unchanged source. Both confirmed the reported failures. The full native suite, SDK builds and physical hardware were not run.

[`src/BME280.cpp:198-209`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L198-L209) · [`src/BME280.cpp:605-741`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L605-L741) · [`src/BME280.cpp:1060-1363`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1060-L1363) · [`src/BME280.cpp:1364-1850`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1364-L1850) · [`src/BME280.cpp:1853-1958`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1853-L1958) · [`src/BME280.cpp:2353-2489`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L2353-L2489) · [`src/BME280.cpp:2571-2936`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L2571-L2936) · [`src/BME280.cpp:2938-3240`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L2938-L3240) · [`include/BME280/Config.h:66-108`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L66-L108) · [`include/BME280/Config.h:302-326`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L302-L326) · [`test/test_basic.cpp:5030-5126`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L5030-L5126) · [`test/test_basic.cpp:6953-6992`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L6953-L6992)

## 1. Normal-mode sampling can time out while the sensor is delivering valid measurements

**Medium severity.** A normal-mode request can fail at a valid conversion cadence. The timeout is visible to the caller, and the previous sample remains distinguishable from a new acquisition.

[`src/BME280.cpp:198-209`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L198-L209) · [`src/BME280.cpp:680-729`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L680-L729) · [`src/BME280.cpp:2938-2961`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L2938-L2961) · [`docs/BME280_Register_Reference.md:188-199`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/docs/BME280_Register_Reference.md#L188-L199) · [`test/test_basic.cpp:5030-5126`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L5030-L5126)

**Reproduction** Configure NORMAL, temperature X16, pressure and humidity skipped, standby 0.5 ms, and the default 20 ms readiness grace. In a fake sensor with normal 38 ms conversions and 0.5 ms standby, tick every millisecond after the 81 ms freshness interval. The sensor is already on its third conversion during the entire grace period.

**Observed behavior** The driver returns TIMEOUT at 101 ms and never reads the data registers although two conversions have finished and the latest complete sample is available. It incorrectly requires an idle instant after the conservative freshness interval. Bosch section 4.1 defines shadowing that guarantees coherent burst reads while normal-mode conversions are running.

**Recommended fix** After the normal-mode freshness interval, read the complete data burst without requiring measuring to clear. Retain the measuring-clear readiness gate and timeout for forced mode.

**Regression test** Run a fake normal-mode conversion timeline using the specified conversion and standby durations. Verify capture succeeds after 81 ms while measuring is set and that a single complete data burst is read.

## 2. Staged forced conversion deadline starts before the trigger transfer completes

**Medium severity.** A long but successful trigger callback can consume the whole chip-ready grace period. This concerns the staged forced job and depends on bus latency.

[`include/BME280/Config.h:66-83`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L66-L83) · [`include/BME280/Config.h:324-326`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/include/BME280/Config.h#L324-L326) · [`src/BME280.cpp:1364-1365`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1364-L1365) · [`src/BME280.cpp:1675-1744`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L1675-L1744) · [`src/BME280.cpp:3195-3200`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/src/BME280.cpp#L3195-L3200) · [`test/test_basic.cpp:6953-6992`](https://github.com/janhavelka/BME280/blob/55f08ead34f7895d5f93c5ea78b3e4497d6d579a/test/test_basic.cpp#L6953-L6992)

**Reproduction** Use FORCED, temperature and pressure X16, humidity skipped, default 50 ms I2C timeout and 20 ms readiness grace. A valid shared-bus callback waits 40 ms before completing its trigger write at t=1040 ms. The simulated sensor finishes its 76 ms conversion at t=1116 ms.

**Observed behavior** pollJob(1000, 1) publishes the first readiness deadline as 1077 ms based on the timestamp before its callback. Polling at 1097 ms returns TIMEOUT while the sensor is still legitimately measuring. The probe confirms that the chip-ready grace is consumed by a successful bounded bus transfer.

**Recommended fix** Anchor post-trigger conversion timing and grace to observed write completion when a monotonic hook is available. For explicit-time-only operation, defer deadline arming to the next poll or otherwise use a conservative completion bound.

**Regression test** Advance the injected monotonic clock by 40 ms in a successful trigger callback. Verify the previously failing poll remains in progress and the sample completes at the actual readiness time. Cover both wraparound and the no-hook staged path.
