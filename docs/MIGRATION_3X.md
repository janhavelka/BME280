# 3.x Compatibility Backlog

These proposals would break source or binary compatibility. Keep the existing
APIs throughout 2.x. Callers can start using the replacements below in 2.x.

## Remove compatibility aliases

The first four aliases have no in-repository callers. Their removal still
affects downstream users. Preserve the numeric values of the remaining enums.

| Symbol | Canonical form | What else must change |
|---|---|---|
| `Err::CONVERSION_NOT_READY` (`Status.h`) | `Err::MEASUREMENT_NOT_READY` | nothing |
| `JobKind::RECOVERY` (`BME280.h`) | `JobKind::RESYNC` | nothing |
| `BME280::driverState()` (`BME280.h`) | `BME280::state()` | nothing |
| `cmd::REG_DIG_H5_LSB` (`CommandTable.h`) | `cmd::REG_DIG_H5_MSB` | No caller changes. The old name mislabels the high bits `dig_H5[11:4]` at `0xE6`. The low nibble is in `0xE5[7:4]` (`REG_DIG_H4_H5`, Bosch Table 16). |
| `BME280::startRecoveryJob()` | `BME280::startResyncJob()` | Update the implementation, both CLIs, native tests and required tokens in `tools/check_cli_contract.py` and `tools/check_idf_example_contract.py`. |
| `JobPollResult::instructionsUsed` | `JobPollResult::callbacksUsed` | Update result construction, native tests and both CLIs. Keep printing `Instructions:` from `callbacksUsed` unless the IDF checker, HIL parser and parser tests change together. |
| `VERSION_INT` (`Version.h`) | `VERSION_CODE` | Update `scripts/generate_version.py`, `tools/check_release_metadata.py` and the fixture in `tools/test_checker_contracts.py`, then regenerate the header. |

## Drop the duplicated `SettingsSnapshot` sample fields

`getSettings()` copies the same data into six flat fields and the nested
`SampleEnvelope`. Migrate callers to the nested fields before removing the
flat copies.

| Current field | Replacement |
| --- | --- |
| `sampleTimestampMs` | `sample.timestampMs` |
| `tFine` | `sample.tFine` |
| `rawSample` | `sample.rawSample` |
| `compSample` | `sample.compensatedSample` |
| `sampleSequence` | `sample.sampleSequence` |
| `sampleConfigGeneration` | `sample.configGeneration` |

Keep the top-level `configGeneration`. It describes the current configuration,
which can differ from the one used to capture the sample.

## Remove ignored `Status` message parameters

`Status(Err, int32_t, const char*)` and
`Status::Error(Err, const char*, int32_t)` ignore the supplied message and use
the library-owned canonical string for the error code. Use
`Status(Err, int32_t)` or `Status::Error(Err, int32_t)`. When removing the
legacy signatures, update the native compatibility tests and keep coverage of
canonical message ownership on copy and assignment.

## Make `getSettings()` return `void`

`BME280::getSettings(SettingsSnapshot&)` always returns `Status::Ok()`, even
before initialization. Update both CLIs and native tests to read the snapshot
directly. Keep checks of `snapshot.initialized` and the actual settings.
