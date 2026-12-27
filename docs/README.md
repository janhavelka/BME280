# BME280 documentation

Start with the [driver README](../README.md) for installation, the Arduino
quick start, API behavior and the validation commands. The
[public headers](../include/BME280/BME280.h) contain the detailed API
contracts. The [changelog](../CHANGELOG.md) distinguishes released and
unreleased behavior.

## Integration and device reference

- [ESP-IDF port](IDF_PORT.md) covers component setup, transport callbacks
  and scheduling.
- [Shared-bus guide](PRODUCTION_SHARED_BUS_GUIDE.md) covers ownership,
  locking, deadlines and recovery.
- [Hardware validation](HARDWARE_VALIDATION.md) records the hardware
  runs by revision, their limitations and the procedure for new runs.
- [Register and timing reference](BME280_Register_Reference.md) summarizes
  register fields, calibration, conversion times and coherent reads.
- The [Bosch datasheet](BME280_datasheet.pdf) is the primary reference
  for device behavior, electrical specifications and handling.

The [3.x migration backlog](https://github.com/janhavelka/BME280/blob/main/docs/MIGRATION_3X.md)
is maintained in the source repository and excluded from the library package.

## Evidence and cleanup

Keep the three tracked `hil_logs/<run>/serial_transcript.txt` files with
their entries in [the hardware ledger](HARDWARE_VALIDATION.md). They cover
the ESP32-S2 clean-source run, expanded campaign and final flashed gate.
Formal qualification also requires a complete manifest and supporting
artifacts in durable storage. Preserve the Bosch PDF and register reference.

Generated HTML in `docs/doxygen/`, PlatformIO build output, dry-run plans
in `.pio/hil_dry_runs/` and local package archives are disposable. Remove
completed prompts and review reports once the fixes, tests and durable
guidance are in place.
