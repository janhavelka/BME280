# BME280 ESP-IDF Port

The repository root is an ESP-IDF component. Its [manifest](../idf_component.yml)
declares ESP-IDF 5.3.0 or later for ESP32-S2 and ESP32-S3. The root
[CMakeLists.txt](../CMakeLists.txt) builds `src/BME280.cpp` with C++17 and
exports `include/`. The core has no Arduino or ESP-IDF dependency.

## Adding the component

Add the repository root to your application's `EXTRA_COMPONENT_DIRS` before
including ESP-IDF's `project.cmake`. The [native example](../examples/idf/basic/CMakeLists.txt)
uses a relative path back to the repository. Its
[main component](../examples/idf/basic/main/CMakeLists.txt) derives the
component name from the checkout directory and requires `esp_driver_i2c`,
`esp_driver_gpio`, `esp_timer` and `freertos` for the diagnostic CLI.

The application owns the bus and device handles, pins, pull-ups, speed,
locking, timeout policy, scheduling and recovery. The example creates its
own bus and enables internal pull-ups for bring-up. Check the board wiring
and configure external pull-ups for the actual bus. The example defaults
to SDA GPIO8, SCL GPIO9, 400 kHz and address `0x76`. The pin and speed
definitions are `BME280_IDF_I2C_SDA`, `BME280_IDF_I2C_SCL` and
`BME280_IDF_I2C_FREQ_HZ` in [main.cpp](../examples/idf/basic/main/main.cpp).

For a shared bus, keep one application owner and supply its transport
through `BME280::Config`. See the [shared-bus guide](PRODUCTION_SHARED_BUS_GUIDE.md)
for locking, job scheduling, recovery and end-to-end deadlines.

## Transport contract

The [native adapter](../examples/idf/basic/main/IdfI2cTransport.cpp) uses
`driver/i2c_master.h`. In `makeDefaultConfig()`, `i2cUser` points to the
adapter context. Its device handle must match the requested 7-bit address
(`0x76` or `0x77`) and remain valid throughout each callback.

- `i2cWrite` calls `i2c_master_transmit()` once.
- `i2cWriteRead` calls `i2c_master_transmit_receive()` once for a combined
  register-pointer write, repeated START and read with no intermediate STOP.
- Both callbacks complete synchronously. They must honor `i2cTimeoutMs`,
  including any lock acquisition. The example clamps the timeout before
  converting to the IDF signed argument. Keep retries, recovery and calls
  back into the same driver instance out of the callbacks.

| IDF transfer result | Adapter result | Driver status |
| --- | --- | --- |
| `ESP_OK` | `TransportResult::Complete()` with the requested byte counts | `Err::OK` |
| `ESP_ERR_TIMEOUT` | `TransportErr::TIMEOUT` | `Err::I2C_TIMEOUT` |
| `ESP_ERR_INVALID_ARG` | `TransportErr::OTHER` | `Err::I2C_ERROR` |
| `ESP_ERR_INVALID_RESPONSE` | `TransportErr::OTHER` | `Err::I2C_ERROR` |
| Other controller failures | `TransportErr::BUS` | `Err::I2C_BUS` |

The adapter preserves the IDF error number in `TransportResult::detail`.
`ESP_ERR_INVALID_RESPONSE` alone cannot distinguish address and data NACKs.
Only report `NACK_ADDRESS` or `NACK_DATA` if the transport identifies the
failed phase. The core reports `I2C_SHORT_TRANSFER` if a transport returns
`TransportErr::OK` with byte counts that differ from the requested lengths.

## Scheduling and timestamps

The example uses `esp_timer_get_time() / 1000LL` cast to `uint32_t` as its
monotonic millisecond clock. Use the same timebase for `Config::nowMs`,
`pollJob(nowMs, ...)` and `tick(nowMs)`. The explicit argument supplies the
time for the whole call, including health updates. Synchronous operations
without a clock hook record zero timestamps with the corresponding
`lastOkTimeValid()` or `lastErrorTimeValid()` flag clear.

- `requestMeasurement()` requires `Config::nowMs`. Drive `tick()` from the
  owner task and check `lastMeasurementStatus()` for terminal failures.
- Staged jobs use the poll timestamp and can run without the hook. To limit
  each poll to one transport callback, use `pollJob(nowMs, 1)`. Save the
  accepted `jobId` and capture `DONE` or `FAILED` on the poll that returns it.
- After a forced trigger returns `WAITING` in `FORCE_WAIT_TIME` with
  `phaseDeadlineActive == false`, poll again promptly with a fresh timestamp.
  A zero callback budget suffices to start the conversion wait.
- Keep an application deadline that includes queue time. On expiry, cancel
  the active job with `cancelJob(BME280::CancelReason::DEADLINE_EXPIRED)`
  and retrieve its retained result once with `pollJob(nowMs, 0)`. Pending
  cancellation blocks new jobs and synchronous hardware access.
- Convert positive pacing delays to at least one FreeRTOS tick. A 1 ms
  delay can otherwise round down to zero at tick rates below 1000 Hz.
  At 100 Hz, one full tick is already the default 10 ms NVM timeout.
  Schedule [NVM polling](PRODUCTION_SHARED_BUS_GUIDE.md#cooperative-driver-initialization)
  before that deadline or adjust the timeout for your scheduler.

See [blocking latency bounds](../README.md#blocking-latency-bounds) for
callback limits and [reset and recovery](../README.md#probe-begin-recover-and-reset-diagnostics)
for the separate NVM and conversion readiness checks.

## Diagnostic CLI and build checks

The native `app_main` processes queued input and advances the driver. Its
input task uses fixed C buffers and discards an entire overlong line with
`Command too long`. The CLI implements the Arduino command contract directly,
without Arduino sources or compatibility facades. Both frontends validate
typed settings before cancellation, report terminal measurement and
restoration failures, and verify settings restoration after mixed stress
and self-test. The `xfer_*` diagnostics count validated adapter attempts
and saturate at `UINT32_MAX`.

Run [the repository validation gate](../README.md#validation) from the root.
It lists the ESP-IDF build commands for both targets.
`tools/check_idf_example_contract.py` and `tools/check_cli_contract.py` check
the native frontend and command parity.
[CI](https://github.com/janhavelka/BME280/blob/main/.github/workflows/ci.yml)
also builds the native example with ESP-IDF v5.3.2 for both targets.

CMake captures the short Git commit and worktree state **at configuration
time**. Reconfigure after changing revisions or worktree state before
collecting evidence. Tracked changes and untracked files reported by Git
mark the build dirty. Missing Git metadata produces `unknown`. Check the
CLI's `version` output against the checkout used for the run.

The [hardware ledger](HARDWARE_VALIDATION.md) records Arduino runs only.
Use its procedure and evidence fields for any ESP-IDF hardware claim.
