/// @file test_basic.cpp
/// @brief Native contract tests for BME280 lifecycle and health behavior.

#include <unity.h>
#include <cstring>
#include <type_traits>

#include "Arduino.h"
#include "Wire.h"

TwoWire Wire;

#include "BME280/BME280.h"
#define ARDUINO_ARCH_ESP32 1
#include "common/I2cTransport.h"
#undef ARDUINO_ARCH_ESP32

using namespace BME280;

namespace {

struct FakeBus {
  uint8_t reg[256] = {};
  uint8_t deviceAddress = 0x76;
  uint8_t chipId = cmd::CHIP_ID_BME280;
  uint32_t nowMs = 1000;
  uint32_t writeCalls = 0;
  uint32_t readCalls = 0;
  uint32_t statusReadCalls = 0;
  uint32_t statusReadNowAdvanceMs = 0;
  uint32_t forcedTriggerDelayMs = 0;
  uint32_t measuringStatusReadsRemaining = 0;
  uint32_t measuringOnStatusReadCall = 0;
  uint32_t imUpdateStatusReadsRemaining = 0;
  bool calibrationReadWhileImUpdate = false;
  bool calibrationReadWhileNormal = false;
  bool completePendingNormalBeforeIgnoredSleep = false;
  uint32_t softResetCount = 0;
  bool settingsReadbackOverrideEnabled = false;
  uint8_t settingsReadbackOverrideReg = cmd::REG_CTRL_HUM;
  uint8_t settingsReadbackOverrideValue = 0;

  int readErrorRemaining = 0;
  int writeErrorRemaining = 0;
  uint32_t failReadOnCall = 0;
  uint32_t failWriteOnCall = 0;
  uint32_t failWriteAfterEffectOnCall = 0;
  TransportResult readError =
      TransportResult::Error(TransportErr::OTHER, -1);
  TransportResult writeError =
      TransportResult::Error(TransportErr::OTHER, -2);
  uint8_t lastWriteReg = 0;
  uint8_t writeRegLog[64] = {};
  uint8_t writeValueLog[64] = {};
  uint8_t writeLogLen = 0;
  uint8_t readRegLog[64] = {};
  size_t readLengthLog[64] = {};
  uint8_t readLogLen = 0;
  bool failReadRegEnabled = false;
  uint8_t failReadReg = 0;
  uint32_t failReadRegRemaining = 0;
  uint8_t lastReadReg = 0;
  size_t lastReadTxLen = 0;
  size_t lastReadLen = 0;
  size_t lastWriteLen = 0;
  uint8_t lastWriteData[32] = {};
  uint32_t lastReadTimeoutMs = 0;
  uint32_t lastWriteTimeoutMs = 0;

  FakeBus() {
    loadDefaultCalibration();
  }

  void loadDefaultCalibration() {
    for (size_t i = 0; i < cmd::REG_CALIB_TP_LEN; ++i) {
      reg[static_cast<uint8_t>(cmd::REG_CALIB_TP_START + static_cast<uint8_t>(i))] =
          static_cast<uint8_t>(i + 1);
    }
    reg[cmd::REG_DIG_T1_LSB] = 0x88;
    reg[cmd::REG_DIG_T1_MSB] = 0x01;  // digT1 = 0x0188
    reg[cmd::REG_DIG_P1_LSB] = 0x34;
    reg[cmd::REG_DIG_P1_MSB] = 0x12;  // digP1 = 0x1234
    reg[cmd::REG_DIG_H1] = 0x01;
    reg[cmd::REG_DIG_H2_LSB] = 0x11;
    reg[cmd::REG_DIG_H2_MSB] = 0x22;
    reg[cmd::REG_DIG_H3] = 0x33;
    reg[cmd::REG_DIG_H4_MSB] = 0x44;
    reg[cmd::REG_DIG_H4_H5] = 0x55;
    reg[cmd::REG_DIG_H5_MSB] = 0x66;
    reg[cmd::REG_DIG_H6] = 0x77;
  }
};

TransportResult fakeWrite(uint8_t addr, const uint8_t* data, size_t len,
                          uint32_t timeoutMs, void* user) {
  FakeBus* bus = static_cast<FakeBus*>(user);
  bus->writeCalls++;
  bus->lastWriteTimeoutMs = timeoutMs;
  bus->lastWriteLen = len;
  for (size_t i = 0; i < sizeof(bus->lastWriteData); ++i) {
    bus->lastWriteData[i] = 0;
  }
  if (data != nullptr) {
    const size_t captured = len < sizeof(bus->lastWriteData)
        ? len
        : sizeof(bus->lastWriteData);
    for (size_t i = 0; i < captured; ++i) {
      bus->lastWriteData[i] = data[i];
    }
  }
  if (addr != bus->deviceAddress) {
    return TransportResult::Error(TransportErr::NACK_ADDRESS, addr);
  }
  if (data == nullptr || len == 0) {
    return TransportResult::Error(TransportErr::OTHER, -3);
  }
  if (bus->failWriteOnCall != 0 && bus->writeCalls == bus->failWriteOnCall) {
    bus->failWriteOnCall = 0;
    return bus->writeError;
  }
  if (bus->writeErrorRemaining > 0) {
    bus->writeErrorRemaining--;
    return bus->writeError;
  }
  const bool failAfterEffect =
      bus->failWriteAfterEffectOnCall != 0 &&
      bus->writeCalls == bus->failWriteAfterEffectOnCall;
  if (failAfterEffect) {
    bus->failWriteAfterEffectOnCall = 0;
  }
  if ((len & 1U) != 0) {
    return TransportResult::Error(TransportErr::OTHER, -5);
  }
  for (size_t i = 0; i < len; i += 2U) {
    const uint8_t reg = data[i];
    const uint8_t value = data[i + 1U];
    if (reg == cmd::REG_CTRL_MEAS &&
        (value & cmd::MASK_CTRL_MEAS_MODE) == static_cast<uint8_t>(Mode::FORCED)) {
      bus->nowMs += bus->forcedTriggerDelayMs;
    }
    if (reg == cmd::REG_CTRL_MEAS &&
        (value & cmd::MASK_CTRL_MEAS_MODE) == 0 &&
        bus->completePendingNormalBeforeIgnoredSleep) {
      // Bosch section 3.3.1: a pending NORMAL transition blocks this SLEEP
      // command. The running measurement then ends before the status read,
      // executing NORMAL and leaving the device in its idle standby interval.
      bus->completePendingNormalBeforeIgnoredSleep = false;
      bus->reg[reg] = static_cast<uint8_t>(
          (bus->reg[reg] & ~cmd::MASK_CTRL_MEAS_MODE) |
          static_cast<uint8_t>(Mode::NORMAL));
      bus->reg[cmd::REG_STATUS] &=
          static_cast<uint8_t>(~cmd::MASK_STATUS_MEASURING);
    } else {
      bus->reg[reg] = value;
    }
    if (reg == cmd::REG_RESET && value == cmd::RESET_VALUE) {
      // A soft reset runs the complete power-on-reset procedure, so the
      // control registers return to their reset value. Modelling this keeps
      // the reset paths honest: without it the fake is a device that never
      // actually resets.
      bus->reg[cmd::REG_CTRL_HUM] = 0x00;
      bus->reg[cmd::REG_CTRL_MEAS] = 0x00;
      bus->reg[cmd::REG_CONFIG] = 0x00;
      bus->softResetCount++;
    }
    bus->lastWriteReg = reg;
    if (bus->writeLogLen < sizeof(bus->writeRegLog)) {
      bus->writeRegLog[bus->writeLogLen] = reg;
      bus->writeValueLog[bus->writeLogLen] = value;
      bus->writeLogLen++;
    }
  }
  if (failAfterEffect) {
    return bus->writeError;
  }
  return TransportResult::Complete(len);
}

TransportResult fakeWriteRead(uint8_t addr, const uint8_t* txData, size_t txLen,
                              uint8_t* rxData, size_t rxLen,
                              uint32_t timeoutMs, void* user) {
  FakeBus* bus = static_cast<FakeBus*>(user);
  bus->readCalls++;
  bus->lastReadTimeoutMs = timeoutMs;
  bus->lastReadTxLen = txLen;
  if (addr != bus->deviceAddress) {
    return TransportResult::Error(TransportErr::NACK_ADDRESS, addr);
  }
  if (txData == nullptr || txLen == 0 || (rxLen > 0 && rxData == nullptr)) {
    return TransportResult::Error(TransportErr::OTHER, -4);
  }
  if (bus->failReadOnCall != 0 && bus->readCalls == bus->failReadOnCall) {
    bus->failReadOnCall = 0;
    return bus->readError;
  }
  if (bus->readErrorRemaining > 0) {
    bus->readErrorRemaining--;
    return bus->readError;
  }

  const uint8_t reg = txData[0];
  bus->lastReadReg = reg;
  bus->lastReadLen = rxLen;
  if (bus->readLogLen < sizeof(bus->readRegLog)) {
    bus->readRegLog[bus->readLogLen] = reg;
    bus->readLengthLog[bus->readLogLen] = rxLen;
    bus->readLogLen++;
  }
  if (bus->failReadRegEnabled && reg == bus->failReadReg) {
    bus->failReadRegEnabled = false;
    return bus->readError;
  }
  if (bus->failReadRegRemaining > 0 && reg == bus->failReadReg) {
    bus->failReadRegRemaining--;
    return bus->readError;
  }
  for (size_t i = 0; i < rxLen; ++i) {
    rxData[i] = 0;
  }

  if (reg == cmd::REG_CHIP_ID && rxLen >= 1) {
    rxData[0] = bus->chipId;
  } else if (reg == cmd::REG_CALIB_TP_START && rxLen == cmd::REG_CALIB_TP_LEN) {
    if (bus->imUpdateStatusReadsRemaining > 0 ||
        (bus->reg[cmd::REG_STATUS] & cmd::MASK_STATUS_IM_UPDATE) != 0) {
      bus->calibrationReadWhileImUpdate = true;
    }
    if ((bus->reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE) ==
        static_cast<uint8_t>(Mode::NORMAL)) {
      bus->calibrationReadWhileNormal = true;
    }
    for (size_t i = 0; i < rxLen; ++i) {
      rxData[i] = bus->reg[static_cast<uint8_t>(reg + static_cast<uint8_t>(i))];
    }
  } else if (reg == cmd::REG_CALIB_H1 && rxLen >= 1) {
    rxData[0] = bus->reg[cmd::REG_CALIB_H1];
  } else if (reg == cmd::REG_CALIB_H_START && rxLen == cmd::REG_CALIB_H_LEN) {
    if ((bus->reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE) ==
        static_cast<uint8_t>(Mode::NORMAL)) {
      bus->calibrationReadWhileNormal = true;
    }
    for (size_t i = 0; i < rxLen; ++i) {
      rxData[i] = bus->reg[static_cast<uint8_t>(reg + static_cast<uint8_t>(i))];
    }
  } else if (reg == cmd::REG_STATUS && rxLen >= 1) {
    bus->statusReadCalls++;
    uint8_t status = bus->reg[cmd::REG_STATUS];
    if (bus->measuringStatusReadsRemaining > 0) {
      status |= cmd::MASK_STATUS_MEASURING;
      bus->measuringStatusReadsRemaining--;
    }
    if (bus->measuringOnStatusReadCall != 0 &&
        bus->statusReadCalls == bus->measuringOnStatusReadCall) {
      status |= cmd::MASK_STATUS_MEASURING;
      bus->measuringOnStatusReadCall = 0;
    }
    if (bus->imUpdateStatusReadsRemaining > 0) {
      status |= cmd::MASK_STATUS_IM_UPDATE;
      bus->imUpdateStatusReadsRemaining--;
    }
    bus->nowMs += bus->statusReadNowAdvanceMs;
    rxData[0] = status;
    for (size_t i = 1; i < rxLen; ++i) {
      rxData[i] = bus->reg[static_cast<uint8_t>(reg + i)];
    }
  } else {
    for (size_t i = 0; i < rxLen; ++i) {
      rxData[i] = bus->reg[static_cast<uint8_t>(reg + static_cast<uint8_t>(i))];
    }
    if (bus->settingsReadbackOverrideEnabled &&
        reg == cmd::REG_CTRL_HUM && rxLen == 4U &&
        bus->settingsReadbackOverrideReg >= cmd::REG_CTRL_HUM &&
        bus->settingsReadbackOverrideReg <= cmd::REG_CONFIG) {
      rxData[bus->settingsReadbackOverrideReg - cmd::REG_CTRL_HUM] =
          bus->settingsReadbackOverrideValue;
    }
  }

  return TransportResult::Complete(txLen, rxLen);
}

static_assert(std::is_same<I2cWriteFn, decltype(&fakeWrite)>::value,
              "write callback must return TransportResult");
static_assert(std::is_same<I2cWriteReadFn, decltype(&fakeWriteRead)>::value,
              "write-read callback must return TransportResult");
static_assert(!std::is_constructible<TransportResult, Status>::value,
              "driver Status must not be accepted as a transport result");
static_assert(!std::is_convertible<Status, TransportResult>::value,
              "driver Status must not convert to a transport result");
static_assert(std::is_standard_layout<TransportResult>::value,
              "transport result must have a portable fixed layout");
static_assert(std::is_trivially_copyable<TransportResult>::value,
              "transport result must remain trivially copyable");
static_assert(sizeof(TransportResult) <= 32,
              "transport result grew beyond a conservative fixed-memory cap");
static_assert(std::is_standard_layout<SensorSettings>::value,
              "sensor settings must have a portable fixed layout");
static_assert(std::is_trivially_copyable<SensorSettings>::value,
              "sensor settings must remain trivially copyable");
static_assert(sizeof(SensorSettings) <= 16,
              "sensor settings must remain compact");
static_assert(std::is_standard_layout<RawSample>::value,
              "raw sample must have a portable fixed layout");
static_assert(std::is_trivially_copyable<RawSample>::value,
              "raw sample must remain trivially copyable");
static_assert(sizeof(RawSample) <= 32,
              "raw sample grew beyond a conservative fixed-memory cap");
static_assert(std::is_standard_layout<CompensatedSample>::value,
              "compensated sample must have a portable fixed layout");
static_assert(std::is_trivially_copyable<CompensatedSample>::value,
              "compensated sample must remain trivially copyable");
static_assert(sizeof(CompensatedSample) <= 32,
              "compensated sample grew beyond a conservative fixed-memory cap");
static_assert(std::is_standard_layout<SampleEnvelope>::value,
              "sample envelope must have a portable fixed layout");
static_assert(std::is_trivially_copyable<SampleEnvelope>::value,
              "sample envelope must remain trivially copyable");
static_assert(sizeof(SampleEnvelope) <= 96,
              "sample envelope grew beyond a conservative fixed-memory cap");
static_assert(std::is_standard_layout<JobPollResult>::value,
              "job result must have a portable fixed layout");
static_assert(sizeof(JobPollResult) <= 128,
              "job result grew beyond a conservative fixed-memory cap");
static_assert(static_cast<uint8_t>(JobPhase::COMPLETE) == 22,
              "existing JobPhase numeric values must remain stable");
static_assert(static_cast<uint8_t>(JobPhase::APPLY_VERIFY) == 23,
              "new job phases must be appended for compatibility");

uint32_t fakeNowMs(void* user) {
  return static_cast<FakeBus*>(user)->nowMs;
}

Config makeConfig(FakeBus& bus) {
  Config cfg;
  cfg.i2cWrite = fakeWrite;
  cfg.i2cWriteRead = fakeWriteRead;
  cfg.i2cUser = &bus;
  cfg.nowMs = fakeNowMs;
  cfg.timeUser = &bus;
  cfg.i2cTimeoutMs = 10;
  cfg.conversionReadyTimeoutMs = 20;
  cfg.offlineThreshold = 3;
  cfg.mode = Mode::FORCED;
  return cfg;
}

SensorSettings makeDesiredSettings() {
  SensorSettings settings;
  settings.osrsT = Oversampling::X2;
  settings.osrsP = Oversampling::X4;
  settings.osrsH = Oversampling::X8;
  settings.filter = Filter::X16;
  settings.standby = Standby::MS_20;
  settings.mode = Mode::NORMAL;
  return settings;
}

uint32_t totalBusCalls(const FakeBus& bus) {
  return bus.readCalls + bus.writeCalls;
}

uint32_t countWritesToRegSince(const FakeBus& bus, uint8_t reg,
                               uint8_t startIndex) {
  uint32_t count = 0;
  for (uint8_t i = startIndex; i < bus.writeLogLen; ++i) {
    if (bus.writeRegLog[i] == reg) {
      ++count;
    }
  }
  return count;
}

JobPollResult pollAtWithBudget(BME280::BME280& dev, FakeBus& bus,
                               uint32_t nowMs, uint8_t maxInstructions) {
  const uint32_t callsBefore = totalBusCalls(bus);
  JobPollResult result = dev.pollJob(nowMs, maxInstructions);
  const uint32_t callsAfter = totalBusCalls(bus);
  TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(result.instructionsUsed),
                           callsAfter - callsBefore);
  TEST_ASSERT_EQUAL_UINT8(result.instructionsUsed, result.callbacksUsed);
  TEST_ASSERT_TRUE(result.instructionsUsed <= maxInstructions);
  return result;
}

JobPollResult pollWithBudget(BME280::BME280& dev, FakeBus& bus,
                             uint8_t maxInstructions) {
  return pollAtWithBudget(dev, bus, bus.nowMs, maxInstructions);
}

JobPollResult pollUntilPhase(BME280::BME280& dev, FakeBus& bus,
                             JobPhase target, uint16_t maxPolls = 32) {
  JobPollResult result{};
  for (uint16_t i = 0; i < maxPolls; ++i) {
    if (dev.jobPhase() == target) {
      return result;
    }
    result = pollWithBudget(dev, bus, 1);
    if (result.state == JobState::FAILED || result.state == JobState::DONE ||
        result.state == JobState::CANCELLED || result.state == JobState::TIMED_OUT) {
      break;
    }
  }
  TEST_FAIL_MESSAGE("job did not reach requested phase");
  return result;
}

JobPollResult pollUntilTerminal(BME280::BME280& dev, FakeBus& bus,
                                uint8_t maxInstructions,
                                uint16_t maxPolls = 64) {
  JobPollResult result{};
  for (uint16_t i = 0; i < maxPolls; ++i) {
    result = pollWithBudget(dev, bus, maxInstructions);
    if (result.state == JobState::DONE || result.state == JobState::FAILED) {
      return result;
    }
  }
  TEST_FAIL_MESSAGE("job did not reach terminal state");
  return result;
}

void advanceJobPastCalibrationValidation(BME280::BME280& dev, FakeBus& bus,
                                         JobKind expectedKind) {
  const uint32_t readsBefore = bus.readCalls;
  const uint32_t writesBefore = bus.writeCalls;
  const uint8_t readLogStart = bus.readLogLen;
  const JobPhase expectedPhases[] = {
      JobPhase::APPLY_CTRL_MEAS_SLEEP,
      JobPhase::APPLY_WAIT_AFTER_SLEEP,
      JobPhase::NVM_POLL,
      JobPhase::CALIB_TP,
      JobPhase::CALIB_H,
      JobPhase::APPLY_CONFIG,
  };
  for (size_t i = 0; i < sizeof(expectedPhases) /
                              sizeof(expectedPhases[0]); ++i) {
    const JobPollResult result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedKind),
                            static_cast<uint8_t>(result.kind));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedPhases[i]),
                            static_cast<uint8_t>(result.phase));
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
  }

  TEST_ASSERT_EQUAL_UINT32(readsBefore + 5u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(readLogStart + 5u, bus.readLogLen);
  const uint8_t expectedRegs[] = {
      cmd::REG_CHIP_ID,
      cmd::REG_STATUS,
      cmd::REG_STATUS,
      cmd::REG_CALIB_TP_START,
      cmd::REG_CALIB_H_START,
  };
  const size_t expectedLengths[] = {
      1u,
      2u,
      1u,
      cmd::REG_CALIB_TP_LEN,
      cmd::REG_CALIB_H_LEN,
  };
  for (size_t i = 0; i < sizeof(expectedRegs) / sizeof(expectedRegs[0]); ++i) {
    TEST_ASSERT_EQUAL_HEX8(expectedRegs[i], bus.readRegLog[readLogStart + i]);
    TEST_ASSERT_EQUAL_UINT32(
        static_cast<uint32_t>(expectedLengths[i]),
        static_cast<uint32_t>(bus.readLengthLog[readLogStart + i]));
  }
}

void putLe16(FakeBus& bus, uint8_t reg, uint16_t value) {
  bus.reg[reg] = static_cast<uint8_t>(value & 0xFF);
  bus.reg[static_cast<uint8_t>(reg + 1)] = static_cast<uint8_t>(value >> 8);
}

void putS16(FakeBus& bus, uint8_t reg, int16_t value) {
  putLe16(bus, reg, static_cast<uint16_t>(value));
}

void setH4H5(FakeBus& bus, int16_t h4, int16_t h5) {
  const uint16_t h4Raw = static_cast<uint16_t>(h4) & 0x0FFF;
  const uint16_t h5Raw = static_cast<uint16_t>(h5) & 0x0FFF;
  bus.reg[cmd::REG_DIG_H4_MSB] = static_cast<uint8_t>(h4Raw >> 4);
  bus.reg[cmd::REG_DIG_H4_H5] = static_cast<uint8_t>(((h5Raw & 0x000F) << 4) |
                                                     (h4Raw & 0x000F));
  bus.reg[cmd::REG_DIG_H5_MSB] = static_cast<uint8_t>(h5Raw >> 4);
}

void setBoschSyntheticCalibration(FakeBus& bus) {
  putLe16(bus, cmd::REG_DIG_T1_LSB, 27504);
  putS16(bus, cmd::REG_DIG_T2_LSB, 26435);
  putS16(bus, cmd::REG_DIG_T3_LSB, -1000);

  putLe16(bus, cmd::REG_DIG_P1_LSB, 36477);
  putS16(bus, cmd::REG_DIG_P2_LSB, -10685);
  putS16(bus, cmd::REG_DIG_P3_LSB, 3024);
  putS16(bus, cmd::REG_DIG_P4_LSB, 2855);
  putS16(bus, cmd::REG_DIG_P5_LSB, 140);
  putS16(bus, cmd::REG_DIG_P6_LSB, -7);
  putS16(bus, cmd::REG_DIG_P7_LSB, 15500);
  putS16(bus, cmd::REG_DIG_P8_LSB, -14600);
  putS16(bus, cmd::REG_DIG_P9_LSB, 6000);

  bus.reg[cmd::REG_DIG_H1] = 75;
  putS16(bus, cmd::REG_DIG_H2_LSB, 362);
  bus.reg[cmd::REG_DIG_H3] = 0;
  setH4H5(bus, 325, 50);
  bus.reg[cmd::REG_DIG_H6] = static_cast<uint8_t>(30);
}

void setPressureDenominatorZeroCalibration(FakeBus& bus) {
  putLe16(bus, cmd::REG_DIG_T1_LSB, 32327);
  putS16(bus, cmd::REG_DIG_T2_LSB, 28683);
  putS16(bus, cmd::REG_DIG_T3_LSB, -12560);
  putLe16(bus, cmd::REG_DIG_P1_LSB, 1);
  putS16(bus, cmd::REG_DIG_P2_LSB, 31186);
  putS16(bus, cmd::REG_DIG_P3_LSB, -22662);
  putS16(bus, cmd::REG_DIG_P4_LSB, 0);
  putS16(bus, cmd::REG_DIG_P5_LSB, 0);
  putS16(bus, cmd::REG_DIG_P6_LSB, 0);
  putS16(bus, cmd::REG_DIG_P7_LSB, 0);
  putS16(bus, cmd::REG_DIG_P8_LSB, 0);
  putS16(bus, cmd::REG_DIG_P9_LSB, 0);
  bus.reg[cmd::REG_DIG_H1] = 75;
  putS16(bus, cmd::REG_DIG_H2_LSB, 362);
  bus.reg[cmd::REG_DIG_H3] = 0;
  setH4H5(bus, 325, 50);
  bus.reg[cmd::REG_DIG_H6] = static_cast<uint8_t>(30);
}

void setExtremeSignedOverflowCalibration(FakeBus& bus) {
  putLe16(bus, cmd::REG_DIG_T1_LSB, 1);
  putS16(bus, cmd::REG_DIG_T2_LSB, 32767);
  putS16(bus, cmd::REG_DIG_T3_LSB, 32767);
  putLe16(bus, cmd::REG_DIG_P1_LSB, 1);
  putS16(bus, cmd::REG_DIG_P2_LSB, 0);
  putS16(bus, cmd::REG_DIG_P3_LSB, 0);
  putS16(bus, cmd::REG_DIG_P4_LSB, 0);
  putS16(bus, cmd::REG_DIG_P5_LSB, 0);
  putS16(bus, cmd::REG_DIG_P6_LSB, 0);
  putS16(bus, cmd::REG_DIG_P7_LSB, 0);
  putS16(bus, cmd::REG_DIG_P8_LSB, 0);
  putS16(bus, cmd::REG_DIG_P9_LSB, 0);
  bus.reg[cmd::REG_DIG_H1] = 255;
  putS16(bus, cmd::REG_DIG_H2_LSB, 32767);
  bus.reg[cmd::REG_DIG_H3] = 255;
  setH4H5(bus, 2047, 2047);
  bus.reg[cmd::REG_DIG_H6] = static_cast<uint8_t>(127);
}

void setRawBurstBytes(FakeBus& bus,
                      uint8_t pMsb,
                      uint8_t pLsb,
                      uint8_t pXlsb,
                      uint8_t tMsb,
                      uint8_t tLsb,
                      uint8_t tXlsb,
                      uint8_t hMsb,
                      uint8_t hLsb) {
  bus.reg[cmd::REG_PRESS_MSB] = pMsb;
  bus.reg[cmd::REG_PRESS_LSB] = pLsb;
  bus.reg[cmd::REG_PRESS_XLSB] = pXlsb;
  bus.reg[cmd::REG_TEMP_MSB] = tMsb;
  bus.reg[cmd::REG_TEMP_LSB] = tLsb;
  bus.reg[cmd::REG_TEMP_XLSB] = tXlsb;
  bus.reg[cmd::REG_HUM_MSB] = hMsb;
  bus.reg[cmd::REG_HUM_LSB] = hLsb;
}

void setRawSample(FakeBus& bus, int32_t adcP, int32_t adcT, int32_t adcH) {
  setRawBurstBytes(bus,
                   static_cast<uint8_t>((adcP >> 12) & 0xFF),
                   static_cast<uint8_t>((adcP >> 4) & 0xFF),
                   static_cast<uint8_t>((adcP & 0x0F) << 4),
                   static_cast<uint8_t>((adcT >> 12) & 0xFF),
                   static_cast<uint8_t>((adcT >> 4) & 0xFF),
                   static_cast<uint8_t>((adcT & 0x0F) << 4),
                   static_cast<uint8_t>((adcH >> 8) & 0xFF),
                   static_cast<uint8_t>(adcH & 0xFF));
}

void captureForcedSample(BME280::BME280& dev, FakeBus& bus) {
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  bus.nowMs += dev.estimateMeasurementTimeMs();
  dev.tick(bus.nowMs);
}

void assertRawSampleEqual(const RawSample& expected, const RawSample& actual) {
  TEST_ASSERT_EQUAL_INT32(expected.adcT, actual.adcT);
  TEST_ASSERT_EQUAL_INT32(expected.adcP, actual.adcP);
  TEST_ASSERT_EQUAL_INT32(expected.adcH, actual.adcH);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.temperatureValid),
                          static_cast<uint8_t>(actual.temperatureValid));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.pressureValid),
                          static_cast<uint8_t>(actual.pressureValid));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.humidityValid),
                          static_cast<uint8_t>(actual.humidityValid));
}

void assertCompensatedSampleEqual(const CompensatedSample& expected,
                                  const CompensatedSample& actual) {
  TEST_ASSERT_EQUAL_INT32(expected.tempC_x100, actual.tempC_x100);
  TEST_ASSERT_EQUAL_UINT32(expected.pressurePa, actual.pressurePa);
  TEST_ASSERT_EQUAL_UINT32(expected.humidityPct_x1024,
                           actual.humidityPct_x1024);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.temperatureValid),
                          static_cast<uint8_t>(actual.temperatureValid));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.pressureValid),
                          static_cast<uint8_t>(actual.pressureValid));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.humidityValid),
                          static_cast<uint8_t>(actual.humidityValid));
}

void assertSampleEnvelopeEqual(const SampleEnvelope& expected,
                               const SampleEnvelope& actual) {
  assertRawSampleEqual(expected.rawSample, actual.rawSample);
  assertCompensatedSampleEqual(expected.compensatedSample,
                               actual.compensatedSample);
  TEST_ASSERT_EQUAL_INT32(expected.tFine, actual.tFine);
  TEST_ASSERT_EQUAL_UINT32(expected.timestampMs, actual.timestampMs);
  TEST_ASSERT_EQUAL_UINT32(expected.sampleSequence, actual.sampleSequence);
  TEST_ASSERT_EQUAL_UINT32(expected.configGeneration, actual.configGeneration);
}

void assertSensorSettingsEqual(const SensorSettings& expected,
                               const SensorSettings& actual) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.osrsT),
                          static_cast<uint8_t>(actual.osrsT));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.osrsP),
                          static_cast<uint8_t>(actual.osrsP));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.osrsH),
                          static_cast<uint8_t>(actual.osrsH));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.filter),
                          static_cast<uint8_t>(actual.filter));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.standby),
                          static_cast<uint8_t>(actual.standby));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expected.mode),
                          static_cast<uint8_t>(actual.mode));
}

void assertKnownEnumString(const char* actual, const char* unknown) {
  TEST_ASSERT_NOT_NULL(actual);
  TEST_ASSERT_NOT_NULL(unknown);
  TEST_ASSERT_FALSE(std::strcmp(actual, unknown) == 0);
}

void assertCalibrationEqual(const Calibration& expected,
                            const Calibration& actual) {
  TEST_ASSERT_EQUAL_UINT16(expected.digT1, actual.digT1);
  TEST_ASSERT_EQUAL_INT16(expected.digT2, actual.digT2);
  TEST_ASSERT_EQUAL_INT16(expected.digT3, actual.digT3);
  TEST_ASSERT_EQUAL_UINT16(expected.digP1, actual.digP1);
  TEST_ASSERT_EQUAL_INT16(expected.digP2, actual.digP2);
  TEST_ASSERT_EQUAL_INT16(expected.digP3, actual.digP3);
  TEST_ASSERT_EQUAL_INT16(expected.digP4, actual.digP4);
  TEST_ASSERT_EQUAL_INT16(expected.digP5, actual.digP5);
  TEST_ASSERT_EQUAL_INT16(expected.digP6, actual.digP6);
  TEST_ASSERT_EQUAL_INT16(expected.digP7, actual.digP7);
  TEST_ASSERT_EQUAL_INT16(expected.digP8, actual.digP8);
  TEST_ASSERT_EQUAL_INT16(expected.digP9, actual.digP9);
  TEST_ASSERT_EQUAL_UINT8(expected.digH1, actual.digH1);
  TEST_ASSERT_EQUAL_INT16(expected.digH2, actual.digH2);
  TEST_ASSERT_EQUAL_UINT8(expected.digH3, actual.digH3);
  TEST_ASSERT_EQUAL_INT16(expected.digH4, actual.digH4);
  TEST_ASSERT_EQUAL_INT16(expected.digH5, actual.digH5);
  TEST_ASSERT_EQUAL_INT8(expected.digH6, actual.digH6);
}

void assertMeasurementBlockedByResyncWithoutI2c(BME280::BME280& dev,
                                                FakeBus& bus) {
  const uint32_t callsBefore = totalBusCalls(bus);
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  st = dev.startForcedMeasurementJob();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  dev.tick(bus.nowMs + dev.estimateMeasurementTimeMs());
  Measurement measurement{};
  st = dev.getMeasurement(measurement);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
}

void assertBusy(const Status& status) {
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(status.code));
}

void assertBusyReason(const Status& status, BusyReason reason) {
  assertBusy(status);
  TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(reason), status.detail);
}

void assertRepresentativeHardwareApisBusy(BME280::BME280& dev, FakeBus& bus,
                                           const Config& beginConfig) {
  const uint32_t callsBefore = totalBusCalls(bus);
  uint8_t value = 0;
  assertBusy(dev.probe());
  assertBusy(dev.readStatus(value));
  assertBusy(dev.setMode(Mode::SLEEP));
  assertBusy(dev.requestMeasurement());
  assertBusy(dev.begin(beginConfig));
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
}

void assertAllHardwareApisBusy(BME280::BME280& dev, FakeBus& bus,
                               const Config& beginConfig) {
  const uint32_t callsBefore = totalBusCalls(bus);
  uint8_t value = 0;
  uint8_t readBuffer[2] = {};
  const uint8_t writeBuffer[2] = {0x12, 0x34};
  bool measuring = false;
  CalibrationRaw calibrationRaw{};

  assertBusy(dev.probe());
  assertBusy(dev.recover());
  assertBusy(dev.requestMeasurement());
  assertBusy(dev.readCalibrationRaw(calibrationRaw));
  assertBusy(dev.setMode(Mode::SLEEP));
  assertBusy(dev.setOversamplingT(Oversampling::X2));
  assertBusy(dev.setOversamplingP(Oversampling::X2));
  assertBusy(dev.setOversamplingH(Oversampling::X2));
  assertBusy(dev.setFilter(Filter::X2));
  assertBusy(dev.setStandby(Standby::MS_250));
  assertBusy(dev.softReset());
  assertBusy(dev.readChipId(value));
  assertBusy(dev.readStatus(value));
  assertBusy(dev.readCtrlHum(value));
  assertBusy(dev.readCtrlMeas(value));
  assertBusy(dev.readConfig(value));
  assertBusy(dev.isMeasuring(measuring));
  assertBusy(dev.readRegisters(cmd::REG_STATUS, readBuffer, sizeof(readBuffer)));
  assertBusy(dev.writeRegisters(cmd::REG_CONFIG, writeBuffer, sizeof(writeBuffer)));
  assertBusy(dev.readRegister(cmd::REG_CHIP_ID, value));
  assertBusy(dev.writeRegister(cmd::REG_CONFIG, 0));
  assertBusy(dev.begin(beginConfig));

  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
}

// Exercise the status-driven owner from PRODUCTION_SHARED_BUS_GUIDE.md.
struct CaptureOwner {
  BME280::BME280& bme;
  FakeBus& bus;
  bool capturePending = false;
  unsigned faults = 0;
  Status fault{};
  unsigned publications = 0;
  Measurement published{};

  uint32_t appMonotonicMs(void*) const { return bus.nowMs; }
  void publishBmeFault(Status status) {
    ++faults;
    fault = status;
  }
  void publishTemperature(float value) {
    ++publications;
    published.temperatureC = value;
  }
  void publishPressure(float value) {
    ++publications;
    published.pressurePa = value;
  }
  void publishHumidity(float value) {
    ++publications;
    published.humidityPct = value;
  }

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
};

void assertCaptureCancelled(const BME280::BME280& dev) {
  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_FALSE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);
  TEST_ASSERT_EQUAL_UINT32(0, snapshot.measurementStartMs);
  TEST_ASSERT_EQUAL_STRING("CANCELLED", snapshot.lastMeasurementStatus.msg);
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::CANCELLED));
  TEST_ASSERT_EQUAL_INT32(0, dev.lastMeasurementStatus().detail);
}

const Mode captureModes[] = {Mode::FORCED, Mode::NORMAL};

void beginPendingCapture(CaptureOwner& owner, Mode mode, bool seedSample = false) {
  setBoschSyntheticCalibration(owner.bus);
  setRawSample(owner.bus, 416000, 520000, 31000);
  Config cfg = makeConfig(owner.bus);
  cfg.mode = mode;
  TEST_ASSERT_TRUE(owner.bme.begin(cfg).ok());
  if (seedSample) {
    CaptureOwner prior{owner.bme, owner.bus};
    prior.serviceCapture(true);
    owner.bus.nowMs += 2000;
    prior.serviceCapture(false);
    TEST_ASSERT_EQUAL_UINT32(3, prior.publications);
    TEST_ASSERT_EQUAL_UINT32(1, owner.bme.sampleSequence());
  }
  owner.serviceCapture(true);
  TEST_ASSERT_TRUE(owner.capturePending);
  TEST_ASSERT_TRUE(owner.bme.lastMeasurementStatus().inProgress());
}

void assertCaptureFault(CaptureOwner& owner, Err expected) {
  BME280::BME280& dev = owner.bme;
  const uint32_t calls = totalBusCalls(owner.bus);
  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_FALSE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);
  TEST_ASSERT_TRUE(snapshot.lastMeasurementStatus.is(expected));
  owner.serviceCapture(false);
  TEST_ASSERT_FALSE(owner.capturePending);
  TEST_ASSERT_EQUAL_UINT32(1, owner.faults);
  TEST_ASSERT_TRUE(owner.fault.is(expected));
  TEST_ASSERT_EQUAL_INT32(0, owner.fault.detail);
  for (int i = 0; i < 2; ++i) {
    owner.bus.nowMs += 2000;
    dev.tick(owner.bus.nowMs);
    owner.serviceCapture(false);
    TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(owner.bus));
    TEST_ASSERT_FALSE(dev.measurementReady());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(expected));
    TEST_ASSERT_EQUAL_UINT32(1, owner.faults);
    TEST_ASSERT_EQUAL_UINT32(0, owner.publications);
  }
}

void assertCapturePublished(CaptureOwner& owner, uint32_t sequence = 1) {
  BME280::BME280& dev = owner.bme;
  const unsigned faults = owner.faults;
  setRawSample(owner.bus, 415148, 519888, 30000);
  if (!owner.capturePending) {
    owner.serviceCapture(true);
  }
  TEST_ASSERT_TRUE(owner.capturePending);
  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_TRUE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().inProgress());
  owner.bus.nowMs += 2000;
  owner.serviceCapture(false);
  TEST_ASSERT_FALSE(owner.capturePending);
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  TEST_ASSERT_EQUAL_UINT32(faults, owner.faults);
  TEST_ASSERT_EQUAL_UINT32(3, owner.publications);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.08f, owner.published.temperatureC);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 100653.0f, owner.published.pressurePa);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.72363f, owner.published.humidityPct);
  TEST_ASSERT_EQUAL_UINT32(sequence, dev.sampleSequence());
  RawSample raw{};
  TEST_ASSERT_TRUE(dev.getRawSample(raw).ok());
  TEST_ASSERT_EQUAL_INT32(415148, raw.adcP);
  TEST_ASSERT_EQUAL_INT32(519888, raw.adcT);
  TEST_ASSERT_EQUAL_INT32(30000, raw.adcH);
}

using SettingsChange = Status (*)(BME280::BME280&);
const SettingsChange settingsChanges[] = {
    [](BME280::BME280& dev) { return dev.setOversamplingT(Oversampling::X2); },
    [](BME280::BME280& dev) { return dev.setOversamplingP(Oversampling::X4); },
    [](BME280::BME280& dev) { return dev.setOversamplingH(Oversampling::X8); },
    [](BME280::BME280& dev) { return dev.setFilter(Filter::X2); },
    [](BME280::BME280& dev) { return dev.setStandby(Standby::MS_250); },
    [](BME280::BME280& dev) {
      return dev.setMode(dev.sensorSettings().mode == Mode::FORCED
          ? Mode::NORMAL : Mode::FORCED);
    },
    [](BME280::BME280& dev) { return dev.setMode(Mode::SLEEP); },
    [](BME280::BME280& dev) { return dev.recover(); },
};

using StartRecovery = Status (BME280::BME280::*)();

void checkReplacedCapture(JobKind kind, Status (*start)(BME280::BME280&)) {
  const bool init = kind == JobKind::INIT;
  const bool seedSample = init || kind == JobKind::APPLY_CONFIG;
  enum class Step { START, AFTER_CALLBACK, MEASURING, WRITE_TIMEOUT, READY_TIMEOUT,
                    ID_MISMATCH, SLEEP_NACK, NVM_WAIT };
  struct Scenario {
    JobState outcome;
    Step step;
  };
  const Scenario scenarios[] = {
      {JobState::DONE, Step::START}, {JobState::DONE, Step::AFTER_CALLBACK},
      {JobState::DONE, Step::MEASURING},
      {JobState::CANCELLED, Step::START}, {JobState::CANCELLED, Step::AFTER_CALLBACK},
      {JobState::TIMED_OUT, Step::START}, {JobState::TIMED_OUT, Step::AFTER_CALLBACK},
      {JobState::FAILED, Step::START}, {JobState::FAILED, Step::AFTER_CALLBACK},
      {JobState::FAILED, Step::WRITE_TIMEOUT}, {JobState::FAILED, Step::READY_TIMEOUT},
      {JobState::FAILED, Step::ID_MISMATCH}, {JobState::FAILED, Step::SLEEP_NACK},
      {JobState::DONE, Step::NVM_WAIT},
  };
  for (Mode mode : captureModes) {
    for (const Scenario& scenario : scenarios) {
      const Step step = scenario.step;
      if (!init && (step == Step::ID_MISMATCH || step == Step::SLEEP_NACK ||
                    step == Step::NVM_WAIT)) {
        continue;
      }
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode, seedSample);
      SampleEnvelope prior{};
      if (seedSample) {
        TEST_ASSERT_TRUE(dev.getSampleEnvelope(prior).ok());
      }
      const uint32_t calls = totalBusCalls(bus);
      const uint8_t writes = bus.writeLogLen;
      TEST_ASSERT_TRUE(start(dev).inProgress());
      TEST_ASSERT_TRUE(dev.jobKind() == kind);
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
      assertCaptureCancelled(dev);
      TEST_ASSERT_TRUE(dev.conversionState() == (!init && mode == Mode::FORCED
          ? ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR : ConversionState::IDLE));
      TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).is(Err::BUSY));
      TEST_ASSERT_TRUE(dev.startInitJob(makeConfig(bus)).is(Err::BUSY));
      assertCaptureCancelled(dev);

      // Observe the cancellation either during the job or after its result.
      const bool pollFirst = step == Step::AFTER_CALLBACK;
      if (pollFirst) {
        TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).status.inProgress());
        TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));
        owner.serviceCapture(false);
        TEST_ASSERT_FALSE(owner.capturePending);
        TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));
      }

      JobPollResult result{};
      if (scenario.outcome == JobState::DONE) {
        if (pollFirst || step == Step::MEASURING || step == Step::NVM_WAIT) {
          const int waits = pollFirst ? 3 : 1;
          if (step != Step::NVM_WAIT) {
            pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
            bus.measuringStatusReadsRemaining = waits;
          } else {
            pollUntilPhase(dev, bus, JobPhase::NVM_POLL);
            bus.imUpdateStatusReadsRemaining = 1;
          }
          for (int i = 0; i < waits; ++i) {
            TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).state == JobState::WAITING);
            assertCaptureCancelled(dev);
          }
        }
        result = pollUntilTerminal(dev, bus, 1);
        TEST_ASSERT_TRUE(result.status.ok());
        TEST_ASSERT_TRUE(dev.conversionState() == ConversionState::IDLE);
      } else if (step == Step::WRITE_TIMEOUT) {
        bus.failWriteAfterEffectOnCall = bus.writeCalls + 1;
        bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -82);
        result = pollUntilTerminal(dev, bus, 1);
        TEST_ASSERT_TRUE(result.status.is(Err::I2C_TIMEOUT));
        TEST_ASSERT_EQUAL_INT32(-82, result.status.detail);
      } else if (step == Step::READY_TIMEOUT) {
        pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
        bus.measuringStatusReadsRemaining = 2;
        TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).state == JobState::WAITING);
        bus.nowMs += 2000;
        result = pollWithBudget(dev, bus, 1);
        TEST_ASSERT_TRUE(result.status.is(Err::TIMEOUT));
      } else if (step == Step::ID_MISMATCH) {
        bus.chipId = 0x58;
        result = pollWithBudget(dev, bus, 1);
        bus.chipId = 0x60;
        TEST_ASSERT_TRUE(result.status.is(Err::CHIP_ID_MISMATCH));
        TEST_ASSERT_EQUAL_INT32(0x58, result.status.detail);
      } else if (scenario.outcome == JobState::FAILED) {
        if (pollFirst) {
          pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
        } else if (step == Step::SLEEP_NACK) {
          pollUntilPhase(dev, bus, JobPhase::APPLY_CTRL_MEAS_SLEEP);
        }
        bus.deviceAddress = 0x77;
        result = pollWithBudget(dev, bus, 1);
        bus.deviceAddress = 0x76;
        TEST_ASSERT_TRUE(result.status.is(init && step == Step::START
            ? Err::DEVICE_NOT_FOUND : Err::I2C_NACK_ADDR));
      } else {
        const bool expired = scenario.outcome == JobState::TIMED_OUT;
        const Err expected = expired ? Err::DEADLINE_EXPIRED : Err::CANCELLED;
        const CancelReason reason = expired ? CancelReason::DEADLINE_EXPIRED
                                            : CancelReason::OWNER_REQUEST;
        TEST_ASSERT_TRUE(dev.cancelJob(reason).is(expected));
        assertCaptureCancelled(dev);
        result = pollWithBudget(dev, bus, 0);
        TEST_ASSERT_TRUE(result.status.is(expected));
        TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 0).state == JobState::IDLE);
        TEST_ASSERT_EQUAL_UINT32(calls + (pollFirst ? 1u : 0u), totalBusCalls(bus));
      }
      TEST_ASSERT_TRUE(result.state == scenario.outcome);
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);

      const bool done = scenario.outcome == JobState::DONE;
      const bool needsResync = !done && bus.writeLogLen != writes;
      const bool needsBegin = init && !done;
      TEST_ASSERT_EQUAL(needsResync, dev.hardwareConfigDirty());
      TEST_ASSERT_TRUE(dev.configSyncState() == (needsResync || needsBegin
          ? ConfigSyncState::RESYNC_REQUIRED : ConfigSyncState::SYNCHRONIZED));
      TEST_ASSERT_TRUE(dev.calibrationState() == (needsBegin || (!done && bus.softResetCount)
          ? CalibrationState::INVALID : CalibrationState::VALID));
      TEST_ASSERT_EQUAL_UINT32(done ? 2 : 1, dev.configGeneration());
      if (init || !seedSample) {
        TEST_ASSERT_FALSE(dev.hasSample());
        TEST_ASSERT_EQUAL_UINT32(0, dev.sampleSequence());
      } else {
        SampleEnvelope retained{};
        TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
        assertSampleEnvelopeEqual(prior, retained);
      }
      if (needsBegin) {
        TEST_ASSERT_FALSE(dev.isInitialized());
        Config cfg = makeConfig(bus);
        cfg.mode = mode;
        TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      } else if (needsResync) {
        TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
        TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
      }
      TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
      assertCaptureCancelled(dev);
      assertCapturePublished(owner, seedSample ? 2 : 1);
    }
  }
}

}  // namespace


void test_example_bus_clear_releases_lines_and_bounds_stuck_clock() {
  const int stuckPins[] = {-1, 8, 9};
  for (int stuckPin : stuckPins) {
    Wire = TwoWire{};
    resetStubPins();
    gMicrosValue = UINT32_MAX - 1000U;
    const uint32_t startedUs = gMicrosValue;
    if (stuckPin >= 0) gStubPins[stuckPin].heldLow = true;
    TEST_ASSERT_EQUAL(stuckPin < 0, transport::initWire(8, 9, 400000, 3));
    TEST_ASSERT_EQUAL_UINT32(stuckPin < 0 ? 1U : 0U, Wire._beginCalls);
    TEST_ASSERT_EQUAL_UINT32(0, gActiveHighWrites);
    TEST_ASSERT_EQUAL_INT(OUTPUT_OPEN_DRAIN, gStubPins[8].mode);
    TEST_ASSERT_EQUAL_INT(OUTPUT_OPEN_DRAIN, gStubPins[9].mode);
    TEST_ASSERT_EQUAL_INT(HIGH, gStubPins[8].level);
    TEST_ASSERT_EQUAL_INT(HIGH, gStubPins[9].level);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(3000U, gMicrosValue - startedUs);
  }
  Wire = TwoWire{};
  resetStubPins();
  gMicrosValue = 0;
  gStubPins[9].lowReadsRemaining = 2;
  TEST_ASSERT_TRUE(transport::initWire(8, 9, 400000, 3));
  TEST_ASSERT_GREATER_OR_EQUAL_UINT32(2000U, gMicrosValue);
  TEST_ASSERT_EQUAL_UINT32(400000, Wire._beginFrequency);
  TEST_ASSERT_EQUAL_UINT32(0, Wire._clockCalls);
  TEST_ASSERT_EQUAL_UINT32(0, gActiveHighWrites);
  resetStubPins();
  Wire = TwoWire{};
}

void setUp() {
  Wire._clearBeginResult();
  Wire._clearClockResult();
  Wire._clearEndTransmissionResult();
  Wire._clearRequestFromOverride();
}

void tearDown() {}

void test_status_ok() {
  Status st = Status::Ok();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(static_cast<bool>(st));
  TEST_ASSERT_TRUE(st.is(Err::OK));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::OK), static_cast<uint8_t>(st.code));
}

void test_status_error() {
  Status st = Status::Error(Err::I2C_ERROR, "Test error", 42);
  TEST_ASSERT_FALSE(st.ok());
  TEST_ASSERT_FALSE(static_cast<bool>(st));
  TEST_ASSERT_TRUE(st.is(Err::I2C_ERROR));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(42, st.detail);
}

void test_status_in_progress() {
  Status st{Err::IN_PROGRESS, 0, "In progress"};
  TEST_ASSERT_FALSE(st.ok());
  TEST_ASSERT_FALSE(static_cast<bool>(st));
  TEST_ASSERT_TRUE(st.is(Err::IN_PROGRESS));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS), static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(st.inProgress());
}

void test_transport_result_contract_is_terminal_only() {
  const TransportResult writeDone = TransportResult::Complete(2);
  TEST_ASSERT_TRUE(writeDone.ok());
  TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(writeDone.writeCount));
  TEST_ASSERT_EQUAL_UINT32(0u, static_cast<uint32_t>(writeDone.readCount));

  const TransportResult combinedDone = TransportResult::Complete(1, 8);
  TEST_ASSERT_TRUE(combinedDone.ok());
  TEST_ASSERT_EQUAL_UINT32(1u,
                           static_cast<uint32_t>(combinedDone.writeCount));
  TEST_ASSERT_EQUAL_UINT32(8u,
                           static_cast<uint32_t>(combinedDone.readCount));

  const TransportResult timeout =
      TransportResult::Error(TransportErr::TIMEOUT, -180, 1, 3);
  TEST_ASSERT_FALSE(timeout.ok());
  TEST_ASSERT_EQUAL_STRING("TIMEOUT", toString(timeout.code));
  TEST_ASSERT_EQUAL_INT32(-180, timeout.detail);
}

void test_status_copy_assignment_and_persistent_fields_use_canonical_messages() {
  char borrowed[] = "borrowed message";
  Status source{Err::I2C_BUS, -181, borrowed};
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_BUS), source.msg);

  source.msg = borrowed;
  Status copied(source);
  Status assigned;
  assigned = source;
  borrowed[0] = 'X';
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_BUS), copied.msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_BUS), assigned.msg);
  TEST_ASSERT_EQUAL_STRING("I2C_BUS", copied.msg);
  TEST_ASSERT_EQUAL_STRING("I2C_BUS", assigned.msg);

  FakeBus configBus;
  BME280::BME280 configDev;
  TEST_ASSERT_TRUE(configDev.begin(makeConfig(configBus)).ok());
  configBus.writeError =
      TransportResult{TransportErr::OK, -182, 1, 0};
  configBus.failWriteAfterEffectOnCall = configBus.writeCalls + 1u;
  Status returned = configDev.writeRegister(cmd::REG_CONFIG, 0xA0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                          static_cast<uint8_t>(returned.code));
  char returnedBorrowed[] = "returned borrowed";
  returned.msg = returnedBorrowed;
  SettingsSnapshot configSnapshot{};
  TEST_ASSERT_TRUE(configDev.getSettings(configSnapshot).ok());
  returnedBorrowed[0] = 'X';
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_SHORT_TRANSFER),
                           configDev.lastError().msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_SHORT_TRANSFER),
                           configDev.hardwareConfigDirtyError().msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::I2C_SHORT_TRANSFER),
                           configSnapshot.hardwareConfigDirtyError.msg);

  FakeBus jobBus;
  BME280::BME280 jobDev;
  TEST_ASSERT_TRUE(jobDev.begin(makeConfig(jobBus)).ok());
  Status started = jobDev.startForcedMeasurementJob();
  TEST_ASSERT_TRUE(started.inProgress());
  char jobBorrowed[] = "job borrowed";
  started.msg = jobBorrowed;
  const JobPollResult polled = jobDev.pollJob(jobBus.nowMs, 0);
  SettingsSnapshot jobSnapshot{};
  TEST_ASSERT_TRUE(jobDev.getSettings(jobSnapshot).ok());
  jobBorrowed[0] = 'X';
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS), jobDev.jobStatus().msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS), polled.status.msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS),
                           jobDev.lastMeasurementStatus().msg);
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS),
                           jobSnapshot.lastMeasurementStatus.msg);
}

void test_successful_transport_callbacks_report_exact_counts_once() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t writesBefore = bus.writeCalls;
  Status st = dev.writeRegister(0xA0, 0x5A);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(bus.lastWriteLen));

  const uint32_t readsBefore = bus.readCalls;
  uint8_t values[2] = {};
  st = dev.readRegisters(0xA0, values, sizeof(values));
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(bus.lastReadTxLen));
  TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(bus.lastReadLen));
  TEST_ASSERT_EQUAL_HEX8(0x5A, values[0]);
}

void test_short_ok_counts_map_to_short_transfer_without_retry() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  uint32_t callsBefore = bus.writeCalls;
  bus.failWriteOnCall = callsBefore + 1u;
  bus.writeError = TransportResult{TransportErr::OK, -183, 1, 0};
  Status st = dev.writeRegister(0xA0, 0x5A);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-183, st.detail);
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, bus.writeCalls);

  uint8_t value = 0xA5;
  callsBefore = bus.readCalls;
  bus.failReadRegEnabled = true;
  bus.failReadReg = 0xA0;
  bus.readError = TransportResult{TransportErr::OK, -184, 0, 1};
  st = dev.readRegister(0xA0, value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-184, st.detail);
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_HEX8(0xA5, value);

  uint8_t values[2] = {0xA5, 0x5A};
  callsBefore = bus.readCalls;
  bus.failReadRegEnabled = true;
  bus.failReadReg = 0xA0;
  bus.readError = TransportResult{TransportErr::OK, -185, 1, 1};
  st = dev.readRegisters(0xA0, values, sizeof(values));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-185, st.detail);
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_HEX8(0xA5, values[0]);
  TEST_ASSERT_EQUAL_HEX8(0x5A, values[1]);
}

void test_every_transport_error_maps_detail_and_nack_remap_is_presence_only() {
  struct MappingCase {
    TransportErr transport;
    Err driver;
  };
  const MappingCase cases[] = {
      {TransportErr::NACK_ADDRESS, Err::I2C_NACK_ADDR},
      {TransportErr::NACK_DATA, Err::I2C_NACK_DATA},
      {TransportErr::TIMEOUT, Err::I2C_TIMEOUT},
      {TransportErr::BUS, Err::I2C_BUS},
      {TransportErr::OTHER, Err::I2C_ERROR},
  };

  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const int32_t detail = static_cast<int32_t>(-190 -
        static_cast<int32_t>(i));
    const uint32_t readsBefore = bus.readCalls;
    bus.failReadRegEnabled = true;
    bus.failReadReg = 0xA0;
    bus.readError = TransportResult::Error(cases[i].transport, detail);
    uint8_t value = 0;
    const Status st = dev.readRegister(0xA0, value);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cases[i].driver),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(detail, st.detail);
    TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  }

  FakeBus presenceBus;
  BME280::BME280 presenceDev;
  TEST_ASSERT_TRUE(presenceDev.begin(makeConfig(presenceBus)).ok());
  const uint32_t readsBefore = presenceBus.readCalls;
  presenceBus.readErrorRemaining = 1;
  presenceBus.readError =
      TransportResult::Error(TransportErr::NACK_ADDRESS, -199);
  const Status presence = presenceDev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                          static_cast<uint8_t>(presence.code));
  TEST_ASSERT_EQUAL_INT32(-199, presence.detail);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, presenceBus.readCalls);
}

void test_mutating_short_transfer_marks_dirty_or_trigger_ambiguous() {
  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const uint32_t writesBefore = bus.writeCalls;
    bus.writeError = TransportResult{TransportErr::OK, -200, 1, 0};
    bus.failWriteAfterEffectOnCall = writesBefore + 1u;
    const Status st = dev.writeRegister(cmd::REG_CONFIG, 0xA0);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(-200, st.detail);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                            static_cast<uint8_t>(
                                dev.hardwareConfigDirtyError().code));
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const uint32_t writesBefore = bus.writeCalls;
    bus.writeError = TransportResult{TransportErr::OK, -201, 1, 0};
    bus.failWriteAfterEffectOnCall = writesBefore + 1u;
    const Status st = dev.requestMeasurement();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(-201, st.detail);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
        static_cast<uint8_t>(dev.conversionState()));
  }
}

void test_partial_raw_read_preserves_committed_sample() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

  setRawSample(bus, 415148, 520000, 31000);
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_DATA_START;
  bus.readError = TransportResult{
      TransportErr::OK, -202, 1, cmd::DATA_LEN - 1u};
  const uint32_t readsBefore = bus.readCalls;
  bus.nowMs += dev.estimateMeasurementTimeMs();
  dev.tick(bus.nowMs);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 2u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER),
                          static_cast<uint8_t>(
                              dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_INT32(-202, dev.lastMeasurementStatus().detail);
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());

  SampleEnvelope after{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
  assertSampleEnvelopeEqual(before, after);
}

void test_sensor_settings_defaults_and_exhaustive_validation_are_pure() {
  const SensorSettings defaults{};
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(defaults.osrsT));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(defaults.osrsP));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(defaults.osrsH));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Filter::OFF),
                          static_cast<uint8_t>(defaults.filter));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Standby::MS_125),
                          static_cast<uint8_t>(defaults.standby));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::FORCED),
                          static_cast<uint8_t>(defaults.mode));
  TEST_ASSERT_TRUE(validateSettings(defaults).ok());

  for (uint16_t raw = 6; raw <= 0xFF; ++raw) {
    SensorSettings settings = defaults;
    settings.osrsT = static_cast<Oversampling>(raw);
    Status st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::OSRS_T), st.detail);
    settings = defaults;
    settings.osrsP = static_cast<Oversampling>(raw);
    st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::OSRS_P), st.detail);
    settings = defaults;
    settings.osrsH = static_cast<Oversampling>(raw);
    st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::OSRS_H), st.detail);
  }
  for (uint16_t raw = 5; raw <= 0xFF; ++raw) {
    SensorSettings settings = defaults;
    settings.filter = static_cast<Filter>(raw);
    const Status st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::FILTER), st.detail);
  }
  for (uint16_t raw = 8; raw <= 0xFF; ++raw) {
    SensorSettings settings = defaults;
    settings.standby = static_cast<Standby>(raw);
    const Status st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::STANDBY), st.detail);
  }
  for (uint16_t raw = 0; raw <= 0xFF; ++raw) {
    if (raw == static_cast<uint8_t>(Mode::SLEEP) ||
        raw == static_cast<uint8_t>(Mode::FORCED) ||
        raw == static_cast<uint8_t>(Mode::NORMAL)) {
      continue;
    }
    SensorSettings settings = defaults;
    settings.mode = static_cast<Mode>(raw);
    const Status st = validateSettings(settings);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(
        static_cast<int32_t>(SettingsValidationReason::MODE), st.detail);
  }

  SensorSettings settings = defaults;
  settings.osrsT = Oversampling::SKIP;
  settings.osrsP = Oversampling::X1;
  settings.osrsH = Oversampling::SKIP;
  Status st = validateSettings(settings);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::SELECTION), st.detail);
  settings.osrsP = Oversampling::SKIP;
  settings.osrsH = Oversampling::X1;
  st = validateSettings(settings);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::SELECTION), st.detail);
  settings.osrsH = Oversampling::SKIP;
  st = validateSettings(settings);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::SELECTION), st.detail);
  settings.osrsT = Oversampling::X1;
  TEST_ASSERT_TRUE(validateSettings(settings).ok());

  settings = defaults;
  settings.osrsT = static_cast<Oversampling>(0x80);
  settings.osrsP = static_cast<Oversampling>(0x80);
  settings.mode = static_cast<Mode>(0x80);
  st = validateSettings(settings);
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::OSRS_T), st.detail);
}

void test_pure_measurement_time_helpers_match_bosch_boundaries() {
  SensorSettings settings{};
  TEST_ASSERT_EQUAL_UINT32(9300u, estimateMeasurementTimeUs(settings));
  TEST_ASSERT_EQUAL_UINT32(11u, estimateMeasurementTimeMs(settings));

  settings.osrsT = Oversampling::X1;
  settings.osrsP = Oversampling::SKIP;
  settings.osrsH = Oversampling::SKIP;
  TEST_ASSERT_TRUE(validateSettings(settings).ok());
  TEST_ASSERT_EQUAL_UINT32(3550u, estimateMeasurementTimeUs(settings));
  TEST_ASSERT_EQUAL_UINT32(5u, estimateMeasurementTimeMs(settings));

  settings.osrsT = Oversampling::X16;
  settings.osrsP = Oversampling::X16;
  settings.osrsH = Oversampling::X16;
  TEST_ASSERT_EQUAL_UINT32(112800u, estimateMeasurementTimeUs(settings));
  TEST_ASSERT_EQUAL_UINT32(114u, estimateMeasurementTimeMs(settings));

  SensorSettings invalid = settings;
  invalid.osrsT = static_cast<Oversampling>(0x80);
  TEST_ASSERT_EQUAL_UINT32(0u, estimateMeasurementTimeUs(invalid));
  TEST_ASSERT_EQUAL_UINT32(0u, estimateMeasurementTimeMs(invalid));

  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = settings.osrsT;
  cfg.osrsP = settings.osrsP;
  cfg.osrsH = settings.osrsH;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  TEST_ASSERT_EQUAL_UINT32(estimateMeasurementTimeUs(settings),
                           dev.estimateMeasurementTimeUs());
  TEST_ASSERT_EQUAL_UINT32(estimateMeasurementTimeMs(settings),
                           dev.estimateMeasurementTimeMs());
}

void test_checked_fixed_point_unit_conversions_preserve_output_on_overflow() {
  int32_t output = 123456;
  TEST_ASSERT_TRUE(temperatureX100ToMilliC(0, output).ok());
  TEST_ASSERT_EQUAL_INT32(0, output);
  TEST_ASSERT_TRUE(temperatureX100ToMilliC(2534, output).ok());
  TEST_ASSERT_EQUAL_INT32(25340, output);
  TEST_ASSERT_TRUE(temperatureX100ToMilliC(-4000, output).ok());
  TEST_ASSERT_EQUAL_INT32(-40000, output);
  TEST_ASSERT_TRUE(temperatureX100ToMilliC(INT32_MAX / 10, output).ok());
  TEST_ASSERT_EQUAL_INT32((INT32_MAX / 10) * 10, output);
  output = 7654321;
  Status st = temperatureX100ToMilliC(INT32_MAX / 10 + 1, output);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::COMPENSATION_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(7654321, output);
  st = temperatureX100ToMilliC(INT32_MIN / 10 - 1, output);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::COMPENSATION_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(7654321, output);

  TEST_ASSERT_TRUE(humidityX1024ToMilliPercent(0, output).ok());
  TEST_ASSERT_EQUAL_INT32(0, output);
  TEST_ASSERT_TRUE(humidityX1024ToMilliPercent(1024, output).ok());
  TEST_ASSERT_EQUAL_INT32(1000, output);
  TEST_ASSERT_TRUE(humidityX1024ToMilliPercent(102400, output).ok());
  TEST_ASSERT_EQUAL_INT32(100000, output);
  output = 7654321;
  st = humidityX1024ToMilliPercent(102401u, output);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(7654321, output);
  st = humidityX1024ToMilliPercent(UINT32_MAX, output);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(7654321, output);
}

void test_chip_id_helper_is_exhaustive() {
  for (uint16_t value = 0; value <= 0xFF; ++value) {
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(value == cmd::CHIP_ID_BME280),
        static_cast<uint8_t>(isBme280ChipId(static_cast<uint8_t>(value))));
  }
}

void test_all_enum_to_string_overloads_cover_values_and_invalid_fallbacks() {
  for (uint8_t value = static_cast<uint8_t>(Err::OK);
       value <= static_cast<uint8_t>(Err::I2C_SHORT_TRANSFER); ++value) {
    assertKnownEnumString(toString(static_cast<Err>(value)), "UNKNOWN_ERROR");
  }
  for (uint8_t value = static_cast<uint8_t>(TransportErr::OK);
       value <= static_cast<uint8_t>(TransportErr::OTHER); ++value) {
    assertKnownEnumString(toString(static_cast<TransportErr>(value)),
                          "UNKNOWN_TRANSPORT_ERROR");
  }
  for (uint8_t value = static_cast<uint8_t>(Oversampling::SKIP);
       value <= static_cast<uint8_t>(Oversampling::X16); ++value) {
    assertKnownEnumString(toString(static_cast<Oversampling>(value)),
                          "UNKNOWN_OVERSAMPLING");
  }
  assertKnownEnumString(toString(Mode::SLEEP), "UNKNOWN_MODE");
  assertKnownEnumString(toString(Mode::FORCED), "UNKNOWN_MODE");
  assertKnownEnumString(toString(Mode::NORMAL), "UNKNOWN_MODE");
  for (uint8_t value = static_cast<uint8_t>(Filter::OFF);
       value <= static_cast<uint8_t>(Filter::X16); ++value) {
    assertKnownEnumString(toString(static_cast<Filter>(value)),
                          "UNKNOWN_FILTER");
  }
  for (uint8_t value = static_cast<uint8_t>(Standby::MS_0_5);
       value <= static_cast<uint8_t>(Standby::MS_20); ++value) {
    assertKnownEnumString(toString(static_cast<Standby>(value)),
                          "UNKNOWN_STANDBY");
  }
  for (uint8_t value = static_cast<uint8_t>(DriverState::UNINIT);
       value <= static_cast<uint8_t>(DriverState::OFFLINE); ++value) {
    assertKnownEnumString(toString(static_cast<DriverState>(value)),
                          "UNKNOWN_DRIVER_STATE");
  }
  for (uint8_t value = static_cast<uint8_t>(JobKind::NONE);
       value <= static_cast<uint8_t>(JobKind::SOFT_RESET); ++value) {
    assertKnownEnumString(toString(static_cast<JobKind>(value)),
                          "UNKNOWN_JOB_KIND");
  }
  for (uint8_t value = static_cast<uint8_t>(JobState::IDLE);
       value <= static_cast<uint8_t>(JobState::TIMED_OUT); ++value) {
    assertKnownEnumString(toString(static_cast<JobState>(value)),
                          "UNKNOWN_JOB_STATE");
  }
  for (uint8_t value = static_cast<uint8_t>(CancelReason::OWNER_REQUEST);
       value <= static_cast<uint8_t>(CancelReason::DEADLINE_EXPIRED); ++value) {
    assertKnownEnumString(toString(static_cast<CancelReason>(value)),
                          "UNKNOWN_CANCEL_REASON");
  }
  for (uint8_t value = static_cast<uint8_t>(ConversionState::IDLE);
       value <= static_cast<uint8_t>(
                    ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR); ++value) {
    assertKnownEnumString(toString(static_cast<ConversionState>(value)),
                          "UNKNOWN_CONVERSION_STATE");
  }
  for (int32_t value = static_cast<int32_t>(BusyReason::NONE);
       value <= static_cast<int32_t>(BusyReason::JOB_STATE_MACHINE_STALLED);
       ++value) {
    assertKnownEnumString(toString(static_cast<BusyReason>(value)),
                          "UNKNOWN_BUSY_REASON");
  }
  for (uint8_t value = static_cast<uint8_t>(JobPhase::NONE);
       value <= static_cast<uint8_t>(JobPhase::APPLY_VERIFY); ++value) {
    assertKnownEnumString(toString(static_cast<JobPhase>(value)),
                          "UNKNOWN_JOB_PHASE");
  }
  for (uint8_t value = static_cast<uint8_t>(SampleFreshness::NONE);
       value <= static_cast<uint8_t>(
                    SampleFreshness::STALE_AFTER_CONFIG_CHANGE); ++value) {
    assertKnownEnumString(toString(static_cast<SampleFreshness>(value)),
                          "UNKNOWN_SAMPLE_FRESHNESS");
  }
  for (uint8_t value = static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED);
       value <= static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED); ++value) {
    assertKnownEnumString(toString(static_cast<ConfigSyncState>(value)),
                          "UNKNOWN_CONFIG_SYNC_STATE");
  }
  for (uint8_t value = static_cast<uint8_t>(CalibrationState::INVALID);
       value <= static_cast<uint8_t>(CalibrationState::VALID); ++value) {
    assertKnownEnumString(toString(static_cast<CalibrationState>(value)),
                          "UNKNOWN_CALIBRATION_STATE");
  }
  for (int32_t value = static_cast<int32_t>(SettingsValidationReason::NONE);
       value <= static_cast<int32_t>(SettingsValidationReason::SELECTION);
       ++value) {
    assertKnownEnumString(
        toString(static_cast<SettingsValidationReason>(value)),
        "UNKNOWN_SETTINGS_VALIDATION_REASON");
  }

  TEST_ASSERT_EQUAL_STRING("UNKNOWN_ERROR", toString(static_cast<Err>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_TRANSPORT_ERROR",
                           toString(static_cast<TransportErr>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_OVERSAMPLING",
                           toString(static_cast<Oversampling>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_MODE", toString(static_cast<Mode>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_FILTER",
                           toString(static_cast<Filter>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_STANDBY",
                           toString(static_cast<Standby>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_DRIVER_STATE",
                           toString(static_cast<DriverState>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_JOB_KIND",
                           toString(static_cast<JobKind>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_JOB_STATE",
                           toString(static_cast<JobState>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_CANCEL_REASON",
                           toString(static_cast<CancelReason>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_CONVERSION_STATE",
                           toString(static_cast<ConversionState>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_BUSY_REASON",
                           toString(static_cast<BusyReason>(-1)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_JOB_PHASE",
                           toString(static_cast<JobPhase>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_SAMPLE_FRESHNESS",
                           toString(static_cast<SampleFreshness>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_CONFIG_SYNC_STATE",
                           toString(static_cast<ConfigSyncState>(0xFF)));
  TEST_ASSERT_EQUAL_STRING("UNKNOWN_CALIBRATION_STATE",
                           toString(static_cast<CalibrationState>(0xFF)));
  TEST_ASSERT_EQUAL_STRING(
      "UNKNOWN_SETTINGS_VALIDATION_REASON",
      toString(static_cast<SettingsValidationReason>(-1)));
}

void test_busy_statuses_use_typed_nonzero_reasons() {
  const BusyReason reasons[] = {
      BusyReason::STAGED_JOB_ACTIVE,
      BusyReason::TERMINAL_RESULT_PENDING,
      BusyReason::MEASUREMENT_ACTIVE,
      BusyReason::DEVICE_MEASURING,
      BusyReason::NVM_UPDATE,
      BusyReason::INVALID_JOB_STATE,
      BusyReason::JOB_STATE_MACHINE_STALLED,
  };
  for (size_t i = 0; i < sizeof(reasons) / sizeof(reasons[0]); ++i) {
    TEST_ASSERT_NOT_EQUAL(0, static_cast<int32_t>(reasons[i]));
    for (size_t j = i + 1; j < sizeof(reasons) / sizeof(reasons[0]); ++j) {
      TEST_ASSERT_NOT_EQUAL(static_cast<int32_t>(reasons[i]),
                            static_cast<int32_t>(reasons[j]));
    }
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    uint8_t status = 0;
    assertBusyReason(dev.readStatus(status), BusyReason::STAGED_JOB_ACTIVE);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                dev.cancelJob(CancelReason::OWNER_REQUEST).code));
    assertBusyReason(dev.startForcedMeasurementJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    assertBusyReason(dev.requestMeasurement(), BusyReason::MEASUREMENT_ACTIVE);
    assertBusyReason(dev.startForcedMeasurementJob(),
                     BusyReason::MEASUREMENT_ACTIVE);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
    assertBusyReason(dev.setFilter(Filter::X2),
                     BusyReason::DEVICE_MEASURING);
  }

  {
    FakeBus bus;
    bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
    BME280::BME280 dev;
    assertBusyReason(dev.begin(makeConfig(bus)), BusyReason::NVM_UPDATE);
  }
}

void test_config_defaults() {
  Config cfg;
  TEST_ASSERT_NULL(cfg.i2cWrite);
  TEST_ASSERT_NULL(cfg.i2cWriteRead);
  TEST_ASSERT_EQUAL_HEX8(0x76, cfg.i2cAddress);
  TEST_ASSERT_EQUAL_UINT16(50, cfg.i2cTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(10u, cfg.nvmReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(20u, cfg.conversionReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT8(5, cfg.offlineThreshold);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1), static_cast<uint8_t>(cfg.osrsT));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1), static_cast<uint8_t>(cfg.osrsP));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1), static_cast<uint8_t>(cfg.osrsH));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Filter::OFF), static_cast<uint8_t>(cfg.filter));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Standby::MS_125), static_cast<uint8_t>(cfg.standby));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::FORCED), static_cast<uint8_t>(cfg.mode));
}

void test_driver_is_not_copyable_or_movable() {
  static_assert(!std::is_copy_constructible<BME280::BME280>::value,
                "BME280 must not be copy constructible");
  static_assert(!std::is_copy_assignable<BME280::BME280>::value,
                "BME280 must not be copy assignable");
  static_assert(!std::is_move_constructible<BME280::BME280>::value,
                "BME280 must not be move constructible");
  static_assert(!std::is_move_assignable<BME280::BME280>::value,
                "BME280 must not be move assignable");
  TEST_ASSERT_TRUE(true);
}

void test_get_settings_snapshot() {
  FakeBus bus;
  bus.deviceAddress = 0x77;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.i2cAddress = 0x77;
  cfg.osrsT = Oversampling::X8;
  cfg.osrsP = Oversampling::X4;
  cfg.osrsH = Oversampling::X2;
  cfg.filter = Filter::X8;
  cfg.standby = Standby::MS_500;
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t readsBefore = bus.readCalls;
  const uint32_t writesBefore = bus.writeCalls;
  SettingsSnapshot snap;
  Status st = dev.getSettings(snap);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(readsBefore, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(writesBefore, bus.writeCalls);
  TEST_ASSERT_TRUE(snap.initialized);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(snap.state));
  TEST_ASSERT_EQUAL_HEX8(0x77, snap.i2cAddress);
  TEST_ASSERT_EQUAL_UINT32(10u, snap.i2cTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(10u, snap.nvmReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(20u, snap.conversionReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT8(3u, snap.offlineThreshold);
  TEST_ASSERT_TRUE(snap.hasNowMsHook);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::NORMAL), static_cast<uint8_t>(snap.mode));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X8),
                          static_cast<uint8_t>(snap.osrsT));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X4),
                          static_cast<uint8_t>(snap.osrsP));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X2),
                          static_cast<uint8_t>(snap.osrsH));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Filter::X8),
                          static_cast<uint8_t>(snap.filter));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Standby::MS_500),
                          static_cast<uint8_t>(snap.standby));
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConversionState::IDLE),
                          static_cast<uint8_t>(snap.conversionState));
  TEST_ASSERT_TRUE(snap.lastMeasurementStatus.ok());
  TEST_ASSERT_FALSE(snap.hasSample);
  TEST_ASSERT_FALSE(snap.hardwareConfigDirty);
  TEST_ASSERT_TRUE(snap.hardwareConfigDirtyError.ok());
  TEST_ASSERT_EQUAL_UINT32(0u, snap.measurementStartMs);
  TEST_ASSERT_EQUAL_UINT32(0u, snap.sampleTimestampMs);
  TEST_ASSERT_EQUAL_INT32(0, snap.tFine);
  TEST_ASSERT_EQUAL_INT32(0, snap.rawSample.adcT);
  TEST_ASSERT_EQUAL_UINT32(0u, snap.compSample.pressurePa);
  TEST_ASSERT_FALSE(snap.lastOkTimeValid);
  TEST_ASSERT_FALSE(snap.lastErrorTimeValid);
}

void test_begin_rejects_missing_callbacks() {
  BME280::BME280 dev;
  Config cfg;
  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_rejects_zero_nvm_timeout() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.nvmReadyTimeoutMs = 0;

  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(bus));
  TEST_ASSERT_FALSE(dev.isInitialized());
}

void test_begin_rejects_oversized_nvm_timeout_without_i2c() {
  const uint32_t invalidValues[] = {0x7FFFFFFFUL, 0x80000000UL};
  for (size_t i = 0; i < 2; ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.nvmReadyTimeoutMs = invalidValues[i];

    const Status st = dev.begin(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(bus));
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
}

void test_begin_rejects_invalid_conversion_timeout_without_i2c() {
  const uint32_t invalidValues[] = {0u, 0x7FFFFFFFUL, 0x80000000UL};
  for (size_t i = 0; i < 3; ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.conversionReadyTimeoutMs = invalidValues[i];

    const Status st = dev.begin(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(bus));
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
}

void test_conversion_ready_timeout_respects_wrap_safe_interval_boundaries() {
  SensorSettings cases[2] = {};
  cases[0] = SensorSettings{};
  cases[0].mode = Mode::FORCED;
  cases[1].osrsT = Oversampling::X16;
  cases[1].osrsP = Oversampling::X16;
  cases[1].osrsH = Oversampling::X16;
  cases[1].filter = Filter::X16;
  cases[1].standby = Standby::MS_1000;
  cases[1].mode = Mode::NORMAL;
  TEST_ASSERT_EQUAL_UINT32(11u, estimateMeasurementTimeMs(cases[0]));
  TEST_ASSERT_EQUAL_UINT32(114u, estimateMeasurementTimeMs(cases[1]));
  const uint32_t globalWorstCaseInterval =
      (2u * estimateMeasurementTimeMs(cases[1])) + 1250u;
  TEST_ASSERT_EQUAL_UINT32(1478u, globalWorstCaseInterval);

  for (size_t i = 0; i < 2; ++i) {
    const uint32_t largestAccepted =
        static_cast<uint32_t>(INT32_MAX) - globalWorstCaseInterval;
    const uint32_t firstRejected = largestAccepted + 1u;
    TEST_ASSERT_EQUAL_UINT64(
        static_cast<uint64_t>(INT32_MAX),
        static_cast<uint64_t>(largestAccepted) + globalWorstCaseInterval);
    TEST_ASSERT_EQUAL_UINT64(
        static_cast<uint64_t>(INT32_MAX) + 1u,
        static_cast<uint64_t>(firstRejected) + globalWorstCaseInterval);

    FakeBus acceptedBus;
    Config accepted = makeConfig(acceptedBus);
    accepted.osrsT = cases[i].osrsT;
    accepted.osrsP = cases[i].osrsP;
    accepted.osrsH = cases[i].osrsH;
    accepted.filter = cases[i].filter;
    accepted.standby = cases[i].standby;
    accepted.mode = cases[i].mode;
    accepted.conversionReadyTimeoutMs = largestAccepted;
    BME280::BME280 acceptedDev;
    TEST_ASSERT_TRUE(acceptedDev.begin(accepted).ok());
    TEST_ASSERT_EQUAL_UINT32(largestAccepted,
                             acceptedDev.getConfig().conversionReadyTimeoutMs);

    FakeBus rejectedBus;
    Config rejected = makeConfig(rejectedBus);
    rejected.osrsT = cases[i].osrsT;
    rejected.osrsP = cases[i].osrsP;
    rejected.osrsH = cases[i].osrsH;
    rejected.filter = cases[i].filter;
    rejected.standby = cases[i].standby;
    rejected.mode = cases[i].mode;
    rejected.conversionReadyTimeoutMs = firstRejected;
    BME280::BME280 rejectedDev;
    const Status rejectedStatus = (i == 0)
        ? rejectedDev.begin(rejected)
        : rejectedDev.startInitJob(rejected);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(rejectedStatus.code));
    TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(rejectedBus));
    TEST_ASSERT_FALSE(rejectedDev.isInitialized());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::IDLE),
                            static_cast<uint8_t>(rejectedDev.jobState()));
  }
}

void test_begin_rejects_invalid_i2c_timeout_without_i2c() {
  const uint32_t invalidValues[] = {0u, 0x7FFFFFFFUL, 0x80000000UL};
  for (size_t i = 0; i < 3; ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.i2cTimeoutMs = invalidValues[i];

    const Status st = dev.begin(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(bus));
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
}

void test_begin_rejects_invalid_oversampling_combination() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::SKIP;
  cfg.osrsP = Oversampling::X1;
  cfg.osrsH = Oversampling::SKIP;

  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::SELECTION), st.detail);
  TEST_ASSERT_EQUAL_UINT32(0u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(0u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_high_bit_enum_values_are_rejected_without_i2c() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = static_cast<Oversampling>(8);

  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::OSRS_T), st.detail);
  TEST_ASSERT_EQUAL_UINT32(0u, totalBusCalls(bus));

  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  const uint32_t callsBefore = totalBusCalls(bus);
  st = dev.setOversamplingT(static_cast<Oversampling>(8));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::OSRS_T), st.detail);
  st = dev.setFilter(static_cast<Filter>(8));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::FILTER), st.detail);
  st = dev.setStandby(static_cast<Standby>(8));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::STANDBY), st.detail);
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
}

void test_invalid_begin_after_success_resets_default_runtime() {
  FakeBus bus;
  bus.deviceAddress = 0x77;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.i2cAddress = 0x77;
  cfg.offlineThreshold = 1;
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t readsBefore = bus.readCalls;
  const uint32_t writesBefore = bus.writeCalls;
  Config bad = makeConfig(bus);
  bad.i2cAddress = 0x75;
  Status st = dev.begin(bad);

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastErrorMs());
  TEST_ASSERT_FALSE(dev.lastOkTimeValid());
  TEST_ASSERT_FALSE(dev.lastErrorTimeValid());
  TEST_ASSERT_EQUAL_UINT32(readsBefore, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(writesBefore, bus.writeCalls);

  const Config& stored = dev.getConfig();
  TEST_ASSERT_NULL(stored.i2cWrite);
  TEST_ASSERT_NULL(stored.i2cWriteRead);
  TEST_ASSERT_EQUAL_HEX8(0x76, stored.i2cAddress);
  TEST_ASSERT_EQUAL_UINT32(50u, stored.i2cTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(10u, stored.nvmReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(20u, stored.conversionReadyTimeoutMs);
  TEST_ASSERT_EQUAL_UINT8(5u, stored.offlineThreshold);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::FORCED),
                          static_cast<uint8_t>(stored.mode));

  SettingsSnapshot snap;
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.initialized);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(snap.state));
  TEST_ASSERT_EQUAL_UINT8(5u, snap.offlineThreshold);
  TEST_ASSERT_FALSE(snap.hasNowMsHook);
  TEST_ASSERT_FALSE(snap.hasSample);
  TEST_ASSERT_EQUAL_UINT16(0u, snap.calibration.digT1);
}

void test_begin_normalizes_offline_threshold_on_stored_copy() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 0;

  Status st = dev.begin(cfg);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(0u, cfg.offlineThreshold);
  TEST_ASSERT_EQUAL_UINT8(1u, dev.getConfig().offlineThreshold);

  SettingsSnapshot snap;
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_UINT8(1u, snap.offlineThreshold);
}

void test_begin_success_sets_ready_without_health_counts() {
  FakeBus bus;
  BME280::BME280 dev;
  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_TRUE(dev.isOnline());
  TEST_ASSERT_GREATER_THAN_UINT32(0u, bus.readCalls + bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());
  TEST_ASSERT_FALSE(dev.lastOkTimeValid());
  TEST_ASSERT_FALSE(dev.lastErrorTimeValid());
}

void test_begin_passes_configured_i2c_timeout_to_transport() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.i2cTimeoutMs = 20;

  Status st = dev.begin(cfg);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(20u, bus.lastReadTimeoutMs);
  TEST_ASSERT_EQUAL_UINT32(20u, bus.lastWriteTimeoutMs);
}

void test_begin_starts_new_health_session_and_resets_counters() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.nowMs = 1234;
  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -70);
  uint8_t status = 0;
  Status st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(1u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(1u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT32(1234u, dev.lastErrorMs());
  TEST_ASSERT_TRUE(dev.lastErrorTimeValid());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));

  bus.nowMs = 1300;
  st = dev.begin(makeConfig(bus));
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastErrorMs());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());
  TEST_ASSERT_FALSE(dev.lastErrorTimeValid());
  TEST_ASSERT_FALSE(dev.lastOkTimeValid());
  TEST_ASSERT_TRUE(dev.lastError().ok());
}

void test_begin_returns_busy_when_nvm_update_in_progress_without_calibration_read() {
  FakeBus bus;
  bus.imUpdateStatusReadsRemaining = 2;
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(2u, bus.statusReadCalls);
  TEST_ASSERT_FALSE(bus.calibrationReadWhileImUpdate);
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_queues_sleep_then_reports_busy_when_measuring_persists() {
  FakeBus bus;
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT32(1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS, bus.lastWriteReg);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  bus.reg[cmd::REG_STATUS] = 0;
  st = dev.begin(makeConfig(bus));
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_begin_nvm_timeout_uses_wrap_safe_deadline_without_tight_poll_loop() {
  FakeBus bus;
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
  bus.statusReadNowAdvanceMs = 2;
  // Quiescing reads status first and advances to 0xFFFFFFFE. The NVM
  // deadline is then 0xFFFFFFFF, and its status read finishes at zero.
  bus.nowMs = 0xFFFFFFFCu;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.nvmReadyTimeoutMs = 1;

  Status st = dev.begin(cfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(1, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(bus.calibrationReadWhileImUpdate);
  TEST_ASSERT_EQUAL_UINT32(2u, bus.statusReadCalls);
}

void test_begin_rejects_invalid_temperature_calibration() {
  FakeBus bus;
  putLe16(bus, cmd::REG_DIG_T1_LSB, 0);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_rejects_invalid_pressure_calibration() {
  FakeBus bus;
  putLe16(bus, cmd::REG_DIG_P1_LSB, 0);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_forced_mode_keeps_hardware_sleep_until_requested() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::SLEEP),
                          bus.reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE);

  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::FORCED),
                          bus.reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE);
}

void test_init_job_budget_one_instruction_per_poll() {
  FakeBus bus;
  BME280::BME280 dev;

  Status st = dev.startInitJob(makeConfig(bus));
  TEST_ASSERT_TRUE(st.inProgress());

  uint32_t instructionsTotal = 0;
  JobPollResult result{};
  for (uint8_t poll = 0; poll < 16; ++poll) {
    result = pollWithBudget(dev, bus, 1);
    instructionsTotal += result.instructionsUsed;
    if (result.state == JobState::DONE || result.state == JobState::FAILED) {
      break;
    }
  }

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(10u, instructionsTotal);
  TEST_ASSERT_EQUAL_UINT32(10u, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT32(2u, bus.statusReadCalls);
  TEST_ASSERT_FALSE(bus.calibrationReadWhileImUpdate);
}

void test_init_job_nvm_busy_reads_status_one_poll_at_a_time() {
  FakeBus bus;
  bus.imUpdateStatusReadsRemaining = 2;
  BME280::BME280 dev;

  Status st = dev.startInitJob(makeConfig(bus));
  TEST_ASSERT_TRUE(st.inProgress());

  JobPollResult result = pollUntilTerminal(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_EQUAL_UINT32(3u, bus.statusReadCalls);
  TEST_ASSERT_FALSE(bus.calibrationReadWhileImUpdate);
}

void test_init_job_stuck_nvm_no_spin_when_time_static() {
  FakeBus bus;
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
  BME280::BME280 dev;

  Status st = dev.startInitJob(makeConfig(bus));
  TEST_ASSERT_TRUE(st.inProgress());

  JobPollResult result = pollWithBudget(dev, bus, 5);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(2u, bus.statusReadCalls);
  TEST_ASSERT_TRUE(result.instructionsUsed <= 4u);

  for (uint16_t i = 1; i < 255; ++i) {
    const uint32_t statusReadsBefore = bus.statusReadCalls;
    result = pollWithBudget(dev, bus, 5);
    TEST_ASSERT_EQUAL_UINT32(statusReadsBefore + 1u, bus.statusReadCalls);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT8(1u, result.instructionsUsed);
  }

  const uint32_t statusReadsBefore = bus.statusReadCalls;
  result = pollWithBudget(dev, bus, 5);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_UINT32(statusReadsBefore, bus.statusReadCalls);
  TEST_ASSERT_FALSE(dev.isInitialized());
}

void test_apply_config_job_queues_sleep_then_waits_for_not_measuring() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t writesBefore = bus.writeCalls;
  bus.measuringStatusReadsRemaining = 2;

  Status st = dev.startApplyConfigJob();
  TEST_ASSERT_TRUE(st.inProgress());

  JobPollResult result = pollWithBudget(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);

  result = pollWithBudget(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);

  result = pollUntilTerminal(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 4u, bus.writeCalls);
}

void test_apply_config_job_checks_not_measuring_after_sleep_write() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t writesBefore = bus.writeCalls;
  bus.measuringOnStatusReadCall = bus.statusReadCalls + 1u;

  Status st = dev.startApplyConfigJob();
  TEST_ASSERT_TRUE(st.inProgress());

  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS, bus.lastWriteReg);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));

  result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_staged_cancel_replaces_same_job_provisional_busy_evidence() {
  const CancelReason reasons[] = {
      CancelReason::OWNER_REQUEST,
      CancelReason::DEADLINE_EXPIRED,
  };
  const Err expectedErrors[] = {
      Err::CANCELLED,
      Err::DEADLINE_EXPIRED,
  };
  const JobState expectedStates[] = {
      JobState::CANCELLED,
      JobState::TIMED_OUT,
  };

  for (size_t i = 0; i < sizeof(reasons) / sizeof(reasons[0]); ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.measuringStatusReadsRemaining = 1;

    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    JobPollResult result = pollWithBudget(dev, bus, 2);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(Err::BUSY),
        static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));

    const Status cancellation = dev.cancelJob(reasons[i]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedErrors[i]),
                            static_cast<uint8_t>(cancellation.code));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(expectedErrors[i]),
        static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));

    result = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedStates[i]),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedErrors[i]),
                            static_cast<uint8_t>(result.status.code));
  }
}

void test_init_and_resync_quiesce_normal_mode_before_calibration_reads() {
  {
    FakeBus bus;
    bus.reg[cmd::REG_CTRL_MEAS] = static_cast<uint8_t>(Mode::NORMAL);
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.mode = Mode::NORMAL;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.reg[cmd::REG_CTRL_MEAS] = static_cast<uint8_t>(Mode::NORMAL);
    bus.calibrationReadWhileNormal = false;
    TEST_ASSERT_TRUE(dev.recover().ok());
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
  }

  {
    FakeBus bus;
    bus.reg[cmd::REG_CTRL_MEAS] = static_cast<uint8_t>(Mode::NORMAL);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.startInitJob(makeConfig(bus)).inProgress());
    const JobPollResult result = pollUntilTerminal(dev, bus, 4);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.reg[cmd::REG_CTRL_MEAS] = static_cast<uint8_t>(Mode::NORMAL);
    bus.calibrationReadWhileNormal = false;
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    const JobPollResult result = pollUntilTerminal(dev, bus, 4);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
  }
}

void test_ignored_sleep_blocks_calibration_and_config_until_caller_retries() {
  enum class Operation { BEGIN, RECOVER, INIT_JOB, RESYNC_JOB, FILTER, APPLY_JOB };
  const Operation operations[] = {
      Operation::BEGIN, Operation::RECOVER, Operation::INIT_JOB,
      Operation::RESYNC_JOB, Operation::FILTER, Operation::APPLY_JOB,
  };
  for (const Operation operation : operations) {
    FakeBus bus;
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.mode = Mode::NORMAL;
    cfg.standby = Standby::MS_0_5;
    const bool initializing = operation == Operation::BEGIN ||
                              operation == Operation::INIT_JOB;
    if (!initializing) {
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    }
    const uint32_t failuresBefore = dev.totalFailures();
    const uint32_t writesBefore = bus.writeCalls;
    const uint8_t writeLogStart = bus.writeLogLen;

    // A diagnostic writer left a NORMAL transition pending during a forced
    // conversion. Its completion races this operation's ignored SLEEP write.
    bus.reg[cmd::REG_CTRL_MEAS] = 0x25;  // x1 temperature/pressure, FORCED
    bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
    bus.completePendingNormalBeforeIgnoredSleep = true;

    auto runOperation = [&]() -> Status {
      switch (operation) {
        case Operation::BEGIN: return dev.begin(cfg);
        case Operation::RECOVER: return dev.recover();
        case Operation::FILTER: return dev.setFilter(Filter::X4);
        case Operation::INIT_JOB:
          TEST_ASSERT_TRUE(dev.startInitJob(cfg).inProgress());
          break;
        case Operation::RESYNC_JOB:
          TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
          break;
        case Operation::APPLY_JOB:
          TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
          break;
      }
      return pollUntilTerminal(dev, bus, 1).status;
    };

    const Status st = runOperation();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_HEX32(0x00F40003, st.detail);  // mode: expected 0, actual 3
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    TEST_ASSERT_EQUAL_INT32(st.detail, dev.hardwareConfigDirtyError().detail);
    TEST_ASSERT_EQUAL_UINT32(failuresBefore + (initializing ? 0u : 1u),
                             dev.totalFailures());
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    TEST_ASSERT_EQUAL_UINT32(0u, countWritesToRegSince(
        bus, cmd::REG_CONFIG, writeLogStart));
    TEST_ASSERT_EQUAL_UINT8(cmd::REG_STATUS, bus.lastReadReg);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(bus.lastReadLen));

    // Once the old transition is complete, an explicit retry can enter SLEEP,
    // verify it, and safely finish the originally requested operation.
    TEST_ASSERT_TRUE(runOperation().ok());
    TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
    TEST_ASSERT_FALSE(bus.calibrationReadWhileNormal);
  }
}

void test_staged_successful_path_callback_caps_include_settings_readback() {
  {
    FakeBus bus;
    BME280::BME280 dev;
    const uint32_t callsBefore = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startInitJob(makeConfig(bus)).inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP, 600);
    bus.measuringStatusReadsRemaining = 255;
    (void)pollUntilPhase(dev, bus, JobPhase::NVM_POLL, 600);
    bus.imUpdateStatusReadsRemaining = 254;
    const JobPollResult result = pollUntilTerminal(dev, bus, 1, 600);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT32(519u, totalBusCalls(bus) - callsBefore);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const uint32_t callsBefore = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
    bus.measuringStatusReadsRemaining = 255;
    const JobPollResult result = pollUntilTerminal(dev, bus, 1, 300);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT32(261u, totalBusCalls(bus) - callsBefore);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const uint32_t callsBefore = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP, 600);
    bus.measuringStatusReadsRemaining = 255;
    (void)pollUntilPhase(dev, bus, JobPhase::NVM_POLL, 600);
    bus.imUpdateStatusReadsRemaining = 254;
    const JobPollResult result = pollUntilTerminal(dev, bus, 1, 600);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT32(519u, totalBusCalls(bus) - callsBefore);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const uint32_t callsBefore = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP, 600);
    bus.measuringStatusReadsRemaining = 255;
    (void)pollUntilPhase(dev, bus, JobPhase::NVM_POLL, 600);
    bus.imUpdateStatusReadsRemaining = 254;
    const JobPollResult result = pollUntilTerminal(dev, bus, 1, 600);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_EQUAL_UINT32(520u, totalBusCalls(bus) - callsBefore);
  }
}

void test_apply_settings_job_validation_and_start_are_zero_callback() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  const SensorSettings prior = dev.sensorSettings();

  SensorSettings invalid = makeDesiredSettings();
  invalid.osrsT = static_cast<Oversampling>(0x80);
  uint32_t callsBefore = totalBusCalls(bus);
  Status st = dev.startApplySettingsJob(invalid);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(
      static_cast<int32_t>(SettingsValidationReason::OSRS_T), st.detail);
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::IDLE),
                          static_cast<uint8_t>(dev.jobState()));
  assertSensorSettingsEqual(prior, dev.sensorSettings());

  const SensorSettings desired = makeDesiredSettings();
  callsBefore = totalBusCalls(bus);
  st = dev.startApplySettingsJob(desired);
  TEST_ASSERT_TRUE(st.inProgress());
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::APPLY_CONFIG),
                          static_cast<uint8_t>(dev.jobKind()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::APPLY_CTRL_MEAS_SLEEP),
                          static_cast<uint8_t>(dev.jobPhase()));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::UPDATE_IN_PROGRESS),
      static_cast<uint8_t>(dev.configSyncState()));
  assertSensorSettingsEqual(desired, dev.sensorSettings());

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                          static_cast<uint8_t>(
                              dev.cancelJob(CancelReason::OWNER_REQUEST).code));
  (void)pollWithBudget(dev, bus, 0);
  assertSensorSettingsEqual(prior, dev.sensorSettings());
}

void test_apply_settings_job_applies_order_and_advances_generation_once() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);
  SampleEnvelope oldSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(oldSample).ok());

  // A verified staged apply establishes a known-idle state even when the
  // preceding forced trigger had an ambiguous transport outcome.
  bus.failWriteAfterEffectOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -209);
  const Status ambiguousTrigger = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(ambiguousTrigger.code));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(dev.conversionState()));

  const uint32_t generationBefore = dev.configGeneration();
  const uint8_t writeLogStart = bus.writeLogLen;
  const uint32_t callsBeforeStart = totalBusCalls(bus);
  const SensorSettings desired = makeDesiredSettings();

  TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
  TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  const uint32_t jobId = dev.jobId();
  const JobPollResult result = pollUntilTerminal(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(jobId, result.jobId);
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_EQUAL_UINT32(generationBefore + 1u, dev.configGeneration());
  assertSensorSettingsEqual(desired, dev.sensorSettings());
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED),
      static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConversionState::IDLE),
                          static_cast<uint8_t>(dev.conversionState()));

  TEST_ASSERT_EQUAL_UINT8(writeLogStart + 4u, bus.writeLogLen);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS,
                         bus.writeRegLog[writeLogStart]);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CONFIG,
                         bus.writeRegLog[writeLogStart + 1u]);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_HUM,
                         bus.writeRegLog[writeLogStart + 2u]);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS,
                         bus.writeRegLog[writeLogStart + 3u]);
  const uint8_t expectedSleep = static_cast<uint8_t>(
      (static_cast<uint8_t>(desired.osrsT) << cmd::BIT_CTRL_MEAS_OSRS_T) |
      (static_cast<uint8_t>(desired.osrsP) << cmd::BIT_CTRL_MEAS_OSRS_P));
  const uint8_t expectedConfig = static_cast<uint8_t>(
      (static_cast<uint8_t>(desired.standby) << cmd::BIT_CONFIG_T_SB) |
      (static_cast<uint8_t>(desired.filter) << cmd::BIT_CONFIG_FILTER));
  const uint8_t expectedHum = static_cast<uint8_t>(
      static_cast<uint8_t>(desired.osrsH) << cmd::BIT_CTRL_HUM_OSRS_H);
  const uint8_t expectedFinal = static_cast<uint8_t>(
      expectedSleep |
      (static_cast<uint8_t>(desired.mode) << cmd::BIT_CTRL_MEAS_MODE));
  TEST_ASSERT_EQUAL_HEX8(expectedSleep,
                         bus.writeValueLog[writeLogStart]);
  TEST_ASSERT_EQUAL_HEX8(expectedConfig,
                         bus.writeValueLog[writeLogStart + 1u]);
  TEST_ASSERT_EQUAL_HEX8(expectedHum,
                         bus.writeValueLog[writeLogStart + 2u]);
  TEST_ASSERT_EQUAL_HEX8(expectedFinal,
                         bus.writeValueLog[writeLogStart + 3u]);

  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(oldSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_CHANGE),
      static_cast<uint8_t>(dev.sampleFreshness()));
  const JobPollResult idle = pollWithBudget(dev, bus, 0);
  TEST_ASSERT_EQUAL_UINT32(0u, idle.jobId);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::IDLE),
                          static_cast<uint8_t>(idle.state));
}

void test_apply_settings_cancel_and_failure_before_write_restore_prior_state() {
  const SensorSettings desired = makeDesiredSettings();

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    const SensorSettings prior = dev.sensorSettings();
    const ConfigSyncState priorSync = dev.configSyncState();
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint32_t callsBefore = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
    const uint32_t jobId = dev.jobId();
    TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                dev.cancelJob(CancelReason::OWNER_REQUEST).code));
    TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));
    assertSensorSettingsEqual(prior, dev.sensorSettings());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(priorSync),
                            static_cast<uint8_t>(dev.configSyncState()));
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    const JobPollResult terminal = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT32(jobId, terminal.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::CANCELLED),
                            static_cast<uint8_t>(terminal.state));
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    const SensorSettings prior = dev.sensorSettings();
    const ConfigSyncState priorSync = dev.configSyncState();
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint32_t writesBefore = bus.writeCalls;
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
    const uint32_t jobId = dev.jobId();
    bus.failWriteOnCall = writesBefore + 1u;
    bus.writeError =
        TransportResult::Error(TransportErr::NACK_ADDRESS, -210);
    const JobPollResult failed = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                            static_cast<uint8_t>(failed.state));
    TEST_ASSERT_EQUAL_UINT32(jobId, failed.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                            static_cast<uint8_t>(failed.status.code));
    TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    assertSensorSettingsEqual(prior, dev.sensorSettings());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(priorSync),
                            static_cast<uint8_t>(dev.configSyncState()));
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }
}

void test_apply_settings_cancel_after_each_exposed_write_keeps_desired_dirty() {
  const SensorSettings desired = makeDesiredSettings();
  const JobPhase phasesAfterWrite[] = {
      JobPhase::APPLY_WAIT_AFTER_SLEEP,
      JobPhase::APPLY_CTRL_HUM,
      JobPhase::APPLY_CTRL_MEAS,
      JobPhase::APPLY_VERIFY,
  };

  for (size_t i = 0; i < sizeof(phasesAfterWrite) /
                              sizeof(phasesAfterWrite[0]); ++i) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint32_t writesBefore = bus.writeCalls;
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
    const uint32_t jobId = dev.jobId();
    (void)pollUntilPhase(dev, bus, phasesAfterWrite[i]);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + static_cast<uint32_t>(i) + 1u,
                             bus.writeCalls);
    const uint32_t callsBeforeCancel = totalBusCalls(bus);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                dev.cancelJob(CancelReason::OWNER_REQUEST).code));
    TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
    assertSensorSettingsEqual(desired, dev.sensorSettings());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
        static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    const JobPollResult terminal = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT32(jobId, terminal.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::CANCELLED),
                            static_cast<uint8_t>(terminal.state));
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }
}

void test_apply_settings_failure_at_each_write_keeps_desired_dirty() {
  const SensorSettings desired = makeDesiredSettings();
  for (uint32_t failingWrite = 1; failingWrite <= 4; ++failingWrite) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint32_t writesBefore = bus.writeCalls;
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
    const uint32_t jobId = dev.jobId();
    const int32_t detail = -220 - static_cast<int32_t>(failingWrite);
    bus.failWriteOnCall = writesBefore + failingWrite;
    bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, detail);
    const JobPollResult failed = pollUntilTerminal(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                            static_cast<uint8_t>(failed.state));
    TEST_ASSERT_EQUAL_UINT32(jobId, failed.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                            static_cast<uint8_t>(failed.status.code));
    TEST_ASSERT_EQUAL_INT32(detail, failed.status.detail);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + failingWrite, bus.writeCalls);
    assertSensorSettingsEqual(desired, dev.sensorSettings());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
        static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    TEST_ASSERT_EQUAL_INT32(detail, dev.hardwareConfigDirtyError().detail);
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }
}

void test_resync_job_replaces_pending_capture() {
  checkReplacedCapture(JobKind::RESYNC, [](BME280::BME280& dev) {
    return dev.startResyncJob();
  });
}

void test_recovery_alias_replaces_pending_capture() {
  checkReplacedCapture(JobKind::RESYNC, [](BME280::BME280& dev) {
    return dev.startRecoveryJob();
  });
}

void test_soft_reset_job_replaces_pending_capture() {
  checkReplacedCapture(JobKind::SOFT_RESET, [](BME280::BME280& dev) {
    return dev.startSoftResetJob();
  });
}

void test_apply_config_job_replaces_pending_capture() {
  checkReplacedCapture(JobKind::APPLY_CONFIG, [](BME280::BME280& dev) {
    return dev.startApplyConfigJob();
  });
}

void test_apply_settings_job_replaces_pending_capture() {
  checkReplacedCapture(JobKind::APPLY_CONFIG, [](BME280::BME280& dev) {
    SensorSettings settings = dev.sensorSettings();
    settings.filter = Filter::X4;
    return dev.startApplySettingsJob(settings);
  });
}

void test_init_job_replaces_pending_capture() {
  checkReplacedCapture(JobKind::INIT, [](BME280::BME280& dev) {
    const Config cfg = dev.getConfig();
    return dev.startInitJob(cfg);
  });
}

void test_setters_and_recover_replace_pending_capture() {
  for (Mode mode : captureModes) {
    for (auto change : settingsChanges) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode, true);
      bus.nowMs += 2000;
      TEST_ASSERT_TRUE(change(dev).ok());
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);
      TEST_ASSERT_FALSE(dev.hasSample());
      if (dev.sensorSettings().mode == Mode::SLEEP) {
        TEST_ASSERT_TRUE(dev.setMode(mode).ok());
        assertCaptureCancelled(dev);
      }
      assertCapturePublished(owner, 2);
    }
  }
}

void test_reset_attempt_replaces_pending_capture() {
  const Err outcomes[] = {Err::I2C_NACK_ADDR, Err::OK, Err::I2C_TIMEOUT};
  for (Mode mode : captureModes) {
    for (Err expected : outcomes) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode, true);
      if (expected == Err::I2C_NACK_ADDR) {
        bus.writeErrorRemaining = 1;
        bus.writeError = TransportResult::Error(TransportErr::NACK_ADDRESS, -91);
      } else if (expected == Err::I2C_TIMEOUT) {
        bus.failWriteAfterEffectOnCall = bus.writeCalls + 1;
        bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -92);
      }
      const Status reset = dev.softReset();
      TEST_ASSERT_TRUE(reset.is(expected));
      TEST_ASSERT_EQUAL_INT32(expected == Err::I2C_NACK_ADDR ? -91 :
                              expected == Err::I2C_TIMEOUT ? -92 : 0, reset.detail);
      TEST_ASSERT_EQUAL_UINT32(expected == Err::I2C_NACK_ADDR ? 0 : 1, bus.softResetCount);
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);
      TEST_ASSERT_FALSE(dev.hasSample());
      if (expected == Err::I2C_TIMEOUT) {
        TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::RESYNC_REQUIRED);
        TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::INVALID);
        TEST_ASSERT_TRUE(dev.recover().ok());
        assertCaptureCancelled(dev);
      }
      TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
      TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::VALID);
      assertCapturePublished(owner, 2);
    }
  }
}

void test_reinitialization_replaces_pending_capture() {
  enum class Attempt { BEGIN, BAD_BEGIN, BAD_INIT, READ_TIMEOUT, WRONG_ID, SLEEP_NACK };
  struct Scenario {
    Attempt attempt;
    Err expected;
    int32_t detail;
  };
  const Scenario scenarios[] = {
      {Attempt::BEGIN, Err::OK, 0},
      {Attempt::BAD_BEGIN, Err::INVALID_CONFIG, 0},
      {Attempt::BAD_INIT, Err::INVALID_CONFIG, 0},
      {Attempt::READ_TIMEOUT, Err::I2C_TIMEOUT, -93},
      {Attempt::WRONG_ID, Err::CHIP_ID_MISMATCH, 0x58},
      {Attempt::SLEEP_NACK, Err::DEVICE_NOT_FOUND, -94},
  };
  for (Mode mode : captureModes) {
    for (const Scenario& scenario : scenarios) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode, true);
      const Config prior = dev.getConfig();
      Config cfg = prior;
      const uint32_t calls = totalBusCalls(bus);
      switch (scenario.attempt) {
        case Attempt::BEGIN: break;
        case Attempt::BAD_BEGIN:
        case Attempt::BAD_INIT: cfg.i2cTimeoutMs = 0; break;
        case Attempt::READ_TIMEOUT:
          bus.readErrorRemaining = 1;
          bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -93);
          break;
        case Attempt::WRONG_ID: bus.chipId = 0x58; break;
        case Attempt::SLEEP_NACK:
          bus.writeErrorRemaining = 1;
          bus.writeError = TransportResult::Error(TransportErr::NACK_ADDRESS, -94);
          break;
      }
      const Status result = scenario.attempt == Attempt::BAD_INIT
          ? dev.startInitJob(cfg) : dev.begin(cfg);
      TEST_ASSERT_TRUE(result.is(scenario.expected));
      TEST_ASSERT_EQUAL_INT32(scenario.detail, result.detail);
      TEST_ASSERT_EQUAL(result.ok(), dev.isInitialized());
      if (scenario.expected == Err::INVALID_CONFIG) {
        TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
        TEST_ASSERT_NULL(dev.getConfig().i2cUser);
      }
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);
      TEST_ASSERT_FALSE(dev.hasSample());
      if (!result.ok()) {
        bus.chipId = 0x60;
        TEST_ASSERT_TRUE(dev.begin(prior).ok());
        assertCaptureCancelled(dev);
      }
      assertCapturePublished(owner, 2);
    }
  }
}

void test_first_transfer_nack_preserves_pending_capture() {
  for (Mode mode : captureModes) {
    for (auto change : settingsChanges) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode);
      const uint32_t calls = totalBusCalls(bus);
      bus.deviceAddress = 0x77;
      const Status result = change(dev);
      bus.deviceAddress = 0x76;
      TEST_ASSERT_TRUE(result.is(Err::I2C_NACK_ADDR));
      TEST_ASSERT_EQUAL_INT32(0x76, result.detail);
      TEST_ASSERT_EQUAL_UINT32(calls + 1, totalBusCalls(bus));
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().inProgress());
      TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
      assertCapturePublished(owner);
    }
  }
}

void test_rejected_jobs_preserve_pending_capture() {
  for (Mode mode : captureModes) {
    FakeBus bus;
    BME280::BME280 dev;
    CaptureOwner owner{dev, bus};
    beginPendingCapture(owner, mode);
    const uint32_t calls = totalBusCalls(bus);
    SensorSettings settings = dev.sensorSettings();
    settings.filter = static_cast<Filter>(0xFF);
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(settings).is(Err::INVALID_PARAM));
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().inProgress());
    const Status forced = dev.startForcedMeasurementJob();
    TEST_ASSERT_TRUE(forced.is(mode == Mode::FORCED ? Err::BUSY : Err::INVALID_PARAM));
    TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().inProgress());
    assertCapturePublished(owner);
  }
}

void test_uncertain_device_cancels_pending_capture() {
  enum class Cause { SECOND_TRANSFER, AMBIGUOUS_WRITE, WRONG_ID, INVALIDATE, DIAGNOSTIC };
  const Cause causes[] = {Cause::SECOND_TRANSFER, Cause::AMBIGUOUS_WRITE,
                          Cause::WRONG_ID, Cause::INVALIDATE, Cause::DIAGNOSTIC};
  const bool recoveryOrders[] = {true, false};
  for (Mode mode : captureModes) {
    for (Cause cause : causes) {
      for (bool recoverFirst : recoveryOrders) {
        FakeBus bus;
        BME280::BME280 dev;
        CaptureOwner owner{dev, bus};
        beginPendingCapture(owner, mode);
        const uint32_t calls = totalBusCalls(bus);
        Status result{};
        switch (cause) {
          case Cause::SECOND_TRANSFER:
            bus.readErrorRemaining = 1;
            bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, -95);
            result = dev.setFilter(Filter::X2);
            TEST_ASSERT_TRUE(result.is(Err::I2C_NACK_ADDR));
            TEST_ASSERT_EQUAL_INT32(-95, result.detail);
            TEST_ASSERT_EQUAL_UINT32(calls + 2, totalBusCalls(bus));
            break;
          case Cause::AMBIGUOUS_WRITE:
            bus.failWriteAfterEffectOnCall = bus.writeCalls + 1;
            bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -96);
            result = dev.setFilter(Filter::X2);
            TEST_ASSERT_TRUE(result.is(Err::I2C_TIMEOUT));
            TEST_ASSERT_EQUAL_INT32(-96, result.detail);
            break;
          case Cause::WRONG_ID:
            bus.chipId = 0x58;
            result = dev.recover();
            TEST_ASSERT_TRUE(result.is(Err::CHIP_ID_MISMATCH));
            TEST_ASSERT_EQUAL_INT32(0x58, result.detail);
            bus.chipId = cmd::CHIP_ID_BME280;
            break;
          case Cause::INVALIDATE:
            TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
            break;
          case Cause::DIAGNOSTIC:
            TEST_ASSERT_TRUE(dev.writeRegister(0xF5, 0).ok());
            break;
        }
        TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::RESYNC_REQUIRED);
        TEST_ASSERT_FALSE(dev.hasSample());
        if (!recoverFirst) {
          assertCaptureCancelled(dev);
          assertCaptureFault(owner, Err::CANCELLED);
          assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
        }
        TEST_ASSERT_TRUE(dev.recover().ok());
        TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
        if (recoverFirst) {
          assertCaptureCancelled(dev);
          assertCaptureFault(owner, Err::CANCELLED);
        }
        TEST_ASSERT_FALSE(dev.hasSample());
        assertCapturePublished(owner);
      }
    }
  }
}

void test_refused_measurement_starts_replace_cancellation() {
  const bool stagedStarts[] = {false, true};
  for (bool staged : stagedStarts) {
    const auto start = [staged](BME280::BME280& dev) {
      return staged ? dev.startForcedMeasurementJob() : dev.requestMeasurement();
    };
    const auto assertResyncRequired = [&](BME280::BME280& dev, const FakeBus& bus) {
      const uint32_t calls = totalBusCalls(bus);
      TEST_ASSERT_TRUE(start(dev).is(Err::RESYNC_REQUIRED));
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::RESYNC_REQUIRED));
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
    };

    // Admission precedes the device state checks.
    {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, Mode::FORCED);
      TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
      TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).status.inProgress());
      TEST_ASSERT_EQUAL_UINT32(1, bus.softResetCount);
      TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::INVALID);
      assertCaptureCancelled(dev);
      const uint32_t calls = totalBusCalls(bus);
      assertBusyReason(start(dev), BusyReason::STAGED_JOB_ACTIVE);
      assertCaptureCancelled(dev);
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));

      const Status cancelled = dev.cancelJob(CancelReason::DEADLINE_EXPIRED);
      TEST_ASSERT_TRUE(cancelled.is(Err::DEADLINE_EXPIRED));
      TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::RESYNC_REQUIRED);
      assertBusyReason(start(dev), BusyReason::TERMINAL_RESULT_PENDING);
      assertCaptureCancelled(dev);
      const JobPollResult terminal = pollWithBudget(dev, bus, 0);
      TEST_ASSERT_TRUE(terminal.state == JobState::TIMED_OUT);
      TEST_ASSERT_TRUE(terminal.status.is(Err::DEADLINE_EXPIRED));
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
      assertCaptureCancelled(dev);
      assertResyncRequired(dev, bus);
    }

    {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, Mode::FORCED);
      const uint32_t calls = totalBusCalls(bus);
      dev.end();
      assertCaptureCancelled(dev);
      TEST_ASSERT_TRUE(start(dev).is(Err::NOT_INITIALIZED));
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(
          staged ? Err::CANCELLED : Err::NOT_INITIALIZED));
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
    }

    {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, Mode::FORCED);
      TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);
      assertResyncRequired(dev, bus);
      bus.readErrorRemaining = 1;
      bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -97);
      TEST_ASSERT_TRUE(dev.recover().is(Err::I2C_TIMEOUT));
      TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::INVALID);
      assertResyncRequired(dev, bus);
      TEST_ASSERT_TRUE(dev.recover().ok());
      assertCapturePublished(owner);
    }

    // Applying settings alone cannot reload calibration.
    const bool stagedRecoveries[] = {true, false};
    for (bool stagedRecovery : stagedRecoveries) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      // Start with the default image so a stale cache cannot pass the reload check.
      TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
      owner.serviceCapture(true);
      TEST_ASSERT_TRUE(owner.capturePending);
      TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
      TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
      TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
      assertCaptureCancelled(dev);
      TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
      TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::INVALID);
      assertCaptureFault(owner, Err::CANCELLED);
      assertResyncRequired(dev, bus);

      setBoschSyntheticCalibration(bus);
      if (stagedRecovery) {
        TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
        TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
      } else {
        TEST_ASSERT_TRUE(dev.recover().ok());
      }
      TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
      TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::VALID);
      Calibration reloaded{};
      TEST_ASSERT_TRUE(dev.getCalibration(reloaded).ok());
      TEST_ASSERT_EQUAL_UINT16(27504, reloaded.digT1);
      TEST_ASSERT_EQUAL_UINT16(36477, reloaded.digP1);
      assertCapturePublished(owner);
      TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::FRESH);
    }
  }

  // With valid calibration, a verified apply is enough.
  FakeBus bus;
  BME280::BME280 dev;
  CaptureOwner owner{dev, bus};
  beginPendingCapture(owner, Mode::FORCED);
  TEST_ASSERT_TRUE(dev.writeRegister(cmd::REG_CONFIG, 0).ok());
  TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::RESYNC_REQUIRED);
  TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::VALID);
  TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
  TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
  TEST_ASSERT_TRUE(dev.configSyncState() == ConfigSyncState::SYNCHRONIZED);
  TEST_ASSERT_TRUE(dev.calibrationState() == CalibrationState::VALID);
  assertCaptureFault(owner, Err::CANCELLED);
  assertCapturePublished(owner);
}

void test_end_preserves_one_fault_for_pending_capture() {
  enum class Point { DIRECT, TWICE, ADMITTED, POLLED, RETAINED, DONE };
  const Point points[] = {Point::DIRECT, Point::TWICE, Point::ADMITTED,
                          Point::POLLED, Point::RETAINED, Point::DONE};
  for (Mode mode : captureModes) {
    for (Point point : points) {
      FakeBus bus;
      BME280::BME280 dev;
      CaptureOwner owner{dev, bus};
      beginPendingCapture(owner, mode, true);
      const Config cfg = dev.getConfig();
      if (point != Point::DIRECT && point != Point::TWICE) {
        TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
        if (point == Point::POLLED) {
          TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).status.inProgress());
        } else if (point == Point::RETAINED) {
          TEST_ASSERT_TRUE(dev.cancelJob(CancelReason::OWNER_REQUEST).is(Err::CANCELLED));
        } else if (point == Point::DONE) {
          TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
        }
        assertCaptureCancelled(dev);
      }
      const uint32_t calls = totalBusCalls(bus);
      dev.end();
      if (point != Point::DIRECT) {
        assertCaptureCancelled(dev);
        dev.end();
      }
      TEST_ASSERT_FALSE(dev.isInitialized());
      TEST_ASSERT_NULL(dev.getConfig().i2cUser);
      TEST_ASSERT_TRUE(dev.getConfig().i2cWrite == nullptr);
      TEST_ASSERT_TRUE(dev.getConfig().i2cWriteRead == nullptr);
      TEST_ASSERT_TRUE(dev.jobKind() == JobKind::NONE);
      TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).state == JobState::IDLE);
      TEST_ASSERT_FALSE(dev.hasSample());
      TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
      assertCaptureCancelled(dev);
      assertCaptureFault(owner, Err::CANCELLED);
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      assertCaptureCancelled(dev);
      assertCapturePublished(owner);
    }
  }
}

void test_late_owner_sees_cancellation_until_the_next_capture() {
  for (Mode mode : captureModes) {
    FakeBus bus;
    BME280::BME280 dev;
    CaptureOwner owner{dev, bus};
    beginPendingCapture(owner, mode);
    const Config cfg = dev.getConfig();
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
    assertCaptureCancelled(dev);

    // Repeat the same operations after a new capture to catch stale cancellation.
    for (int pass = 0; pass < 2; ++pass) {
      const Err clean = pass == 0 ? Err::CANCELLED : Err::OK;
      const Err dirty = pass == 0 ? Err::CANCELLED : Err::RESYNC_REQUIRED;
      TEST_ASSERT_TRUE(dev.setFilter(Filter::X2).ok());
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(clean));
      TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(dirty));
      TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(dirty));
      TEST_ASSERT_TRUE(dev.recover().ok());
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(clean));
      bus.readErrorRemaining = 1;
      bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -97);
      TEST_ASSERT_TRUE(dev.setStandby(Standby::MS_250).is(Err::I2C_TIMEOUT));
      TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(dirty));
      dev.end();
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(clean));
      dev.end();
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(clean));
      TEST_ASSERT_TRUE(dev.begin(cfg).ok());
      TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(clean));
      if (pass == 0) {
        assertCaptureFault(owner, Err::CANCELLED);
        assertCapturePublished(owner);
      }
    }
  }
}

void test_cancelled_forced_job_status_survives_teardown() {
  FakeBus bus;
  BME280::BME280 dev;
  CaptureOwner owner{dev, bus};
  beginPendingCapture(owner, Mode::FORCED);
  assertCapturePublished(owner);

  // The staged trigger also sets measurementRequested. Teardown alone
  // discards that active job without cancelling a requestMeasurement().
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 1).phase == JobPhase::FORCE_WAIT_TIME);
  dev.end();
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());

  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  TEST_ASSERT_TRUE(dev.cancelJob(CancelReason::OWNER_REQUEST).is(Err::CANCELLED));
  TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 0).state == JobState::CANCELLED);
  assertCaptureCancelled(dev);
  TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
  assertCaptureCancelled(dev);
  TEST_ASSERT_TRUE(dev.recover().ok());
  assertCaptureCancelled(dev);
  dev.end();
  assertCaptureCancelled(dev);
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  assertCaptureCancelled(dev);
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().inProgress());
}

void test_without_pending_capture_apply_setter_and_rebind_keep_prior_behavior() {
  for (Mode mode : captureModes) {
    FakeBus bus;
    BME280::BME280 dev;
    CaptureOwner owner{dev, bus};
    beginPendingCapture(owner, mode);
    assertCapturePublished(owner);
    const Config cfg = dev.getConfig();
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(dev.sensorSettings()).inProgress());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::RESYNC_REQUIRED));
    TEST_ASSERT_TRUE(pollUntilTerminal(dev, bus, 1).state == JobState::DONE);
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::RESYNC_REQUIRED));
    TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::STALE_AFTER_CONFIG_CHANGE);
    TEST_ASSERT_TRUE(dev.setFilter(Filter::X2).ok());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
    TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::NONE);
    dev.end();
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  }
}

void test_resync_and_reset_without_pending_capture_preserve_sample_status() {
  const StartRecovery starts[] = {&BME280::BME280::startResyncJob,
                                  &BME280::BME280::startRecoveryJob,
                                  &BME280::BME280::startSoftResetJob};
  for (StartRecovery start : starts) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    TEST_ASSERT_TRUE(dev.measurementReady());
    TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::FRESH);
    const uint32_t calls = totalBusCalls(bus);
    TEST_ASSERT_TRUE((dev.*start)().inProgress());
    TEST_ASSERT_FALSE(dev.measurementReady());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
    TEST_ASSERT_TRUE(dev.cancelJob(CancelReason::OWNER_REQUEST).is(Err::CANCELLED));
    TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 0).state == JobState::CANCELLED);
    TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
    TEST_ASSERT_FALSE(dev.measurementReady());
    TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::FRESH);

    // With no pending capture, preserve a prior error at admission. A later
    // cancellation after the sleep write still reports uncertain device state.
    bus.readErrorRemaining = 1;
    bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -37);
    TEST_ASSERT_TRUE(dev.requestMeasurement().is(Err::I2C_TIMEOUT));
    TEST_ASSERT_TRUE((dev.*start)().inProgress());
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::I2C_TIMEOUT));
    TEST_ASSERT_EQUAL_INT32(-37, dev.lastMeasurementStatus().detail);
    pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
    TEST_ASSERT_TRUE(dev.cancelJob(CancelReason::OWNER_REQUEST).is(Err::CANCELLED));
    TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 0).state == JobState::CANCELLED);
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::RESYNC_REQUIRED));
  }
}

void test_apply_jobs_cancel_pending_sync_measurement_before_generation_change() {
  for (uint8_t typedSettings = 0; typedSettings < 2; ++typedSettings) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope priorSample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());
    const uint32_t generationBefore = dev.configGeneration();

    setRawSample(bus, 416000, 520000, 31000);
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_TRUE(snapshot.measurementRequested);
    const uint32_t callsBeforeStart = totalBusCalls(bus);

    Status start;
    if (typedSettings == 0) {
      start = dev.startApplyConfigJob();
    } else {
      SensorSettings desired = dev.sensorSettings();
      desired.filter = Filter::X2;
      desired.standby = Standby::MS_250;
      start = dev.startApplySettingsJob(desired);
    }
    TEST_ASSERT_TRUE(start.inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_FALSE(snapshot.measurementRequested);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                snapshot.lastMeasurementStatus.code));

    const JobPollResult result = pollUntilTerminal(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                            static_cast<uint8_t>(result.state));
    assertCaptureCancelled(dev);
    TEST_ASSERT_EQUAL_UINT32(generationBefore + 1u,
                             dev.configGeneration());
    const uint32_t callsBeforeTick = totalBusCalls(bus);
    bus.nowMs += 2000u;
    dev.tick(bus.nowMs);
    TEST_ASSERT_EQUAL_UINT32(callsBeforeTick, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_FALSE(snapshot.measurementRequested);
    SampleEnvelope retained{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
    assertSampleEnvelopeEqual(priorSample, retained);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_CHANGE),
        static_cast<uint8_t>(dev.sampleFreshness()));
  }
}

void test_setter_dirty_transition_immediately_clears_pending_measurement() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);
  SampleEnvelope priorSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());

  setRawSample(bus, 416000, 520000, 31000);
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -234);
  const Status setter = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(setter.code));
  TEST_ASSERT_EQUAL_INT32(-234, setter.detail);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(dev.configSyncState()));
  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_FALSE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);

  const uint32_t callsBeforeTick = totalBusCalls(bus);
  dev.tick(bus.nowMs);
  TEST_ASSERT_EQUAL_UINT32(callsBeforeTick, totalBusCalls(bus));
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_FALSE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                          static_cast<uint8_t>(
                              snapshot.lastMeasurementStatus.code));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(snapshot.conversionState));
  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(priorSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_init_job_success_clears_existing_dirty_state() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Status st = dev.writeRegister(cmd::REG_CTRL_MEAS, 0);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  st = dev.startInitJob(makeConfig(bus));
  TEST_ASSERT_TRUE(st.inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_recovery_job_success_clears_existing_dirty_state() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Status st = dev.writeRegister(cmd::REG_CONFIG, 0xA0);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  st = dev.startRecoveryJob();
  TEST_ASSERT_TRUE(st.inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_soft_reset_job_failure_after_reset_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -93);

  Status st = dev.startSoftResetJob();
  TEST_ASSERT_TRUE(st.inProgress());
  const JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_INT32(-93, result.status.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-93, dev.hardwareConfigDirtyError().detail);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(1u, dev.totalFailures());
}

void test_missing_now_ms_fallback_is_framework_neutral() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.nowMs = nullptr;
  cfg.timeUser = nullptr;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());
  TEST_ASSERT_FALSE(dev.lastOkTimeValid());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -175);
  uint8_t status = 0;
  st = dev.readStatus(status);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastErrorMs());
  TEST_ASSERT_FALSE(dev.lastErrorTimeValid());
}

void test_begin_without_now_ms_uses_framework_neutral_fallback() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.nowMs = nullptr;
  cfg.timeUser = nullptr;

  Status st = dev.begin(cfg);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.setMode(Mode::NORMAL);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());
  TEST_ASSERT_FALSE(dev.lastOkTimeValid());
}

void test_request_measurement_requires_now_ms_hook() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.nowMs = nullptr;
  cfg.timeUser = nullptr;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t writesBefore = bus.writeCalls;
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(writesBefore, bus.writeCalls);
  TEST_ASSERT_FALSE(dev.measurementReady());
}

void test_probe_transport_fault_is_preserved_and_does_not_update_health() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t beforeSuccess = dev.totalSuccess();
  const uint32_t beforeFailures = dev.totalFailures();
  const DriverState beforeState = dev.state();

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -7);
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-7, st.detail);
  TEST_ASSERT_EQUAL_UINT32(beforeSuccess, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(beforeFailures, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(beforeState),
                          static_cast<uint8_t>(dev.state()));
}

void test_probe_address_nack_maps_to_device_not_found_without_health_update() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t beforeSuccess = dev.totalSuccess();
  const uint32_t beforeFailures = dev.totalFailures();
  const DriverState beforeState = dev.state();

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, 2);
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(2, st.detail);
  TEST_ASSERT_EQUAL_UINT32(beforeSuccess, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(beforeFailures, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(beforeState),
                          static_cast<uint8_t>(dev.state()));
}

void test_probe_address_nack_maps_to_device_not_found() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, -17);
  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-17, st.detail);
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalFailures());
}

void test_probe_preserves_non_address_transport_errors_without_health_update() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t beforeFailures = dev.totalFailures();
  const uint32_t beforeSuccess = dev.totalSuccess();
  const DriverState beforeState = dev.state();

  struct MappingCase {
    TransportErr transport;
    Err driver;
  };
  const MappingCase cases[] = {
      {TransportErr::TIMEOUT, Err::I2C_TIMEOUT},
      {TransportErr::BUS, Err::I2C_BUS},
      {TransportErr::NACK_DATA, Err::I2C_NACK_DATA},
      {TransportErr::OTHER, Err::I2C_ERROR},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    bus.readErrorRemaining = 1;
    bus.readError = TransportResult::Error(
        cases[i].transport,
        static_cast<int32_t>(-60 - static_cast<int32_t>(i)));
    Status st = dev.probe();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cases[i].driver),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(-60 - static_cast<int32_t>(i)), st.detail);
    TEST_ASSERT_EQUAL_UINT32(beforeFailures, dev.totalFailures());
    TEST_ASSERT_EQUAL_UINT32(beforeSuccess, dev.totalSuccess());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(beforeState),
                            static_cast<uint8_t>(dev.state()));
  }
}

void test_probe_chip_id_mismatch_does_not_update_health() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t beforeFailures = dev.totalFailures();
  const uint32_t beforeSuccess = dev.totalSuccess();
  bus.chipId = 0x61;

  Status st = dev.probe();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x61, st.detail);
  TEST_ASSERT_EQUAL_UINT32(beforeFailures, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(beforeSuccess, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_accepts_both_supported_addresses_and_rejects_wrong_address() {
  FakeBus bus76;
  BME280::BME280 dev76;
  TEST_ASSERT_TRUE(dev76.begin(makeConfig(bus76)).ok());
  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev76.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_UINT8(0x76, snap.i2cAddress);

  FakeBus bus77;
  bus77.deviceAddress = 0x77;
  Config cfg77 = makeConfig(bus77);
  cfg77.i2cAddress = 0x77;
  BME280::BME280 dev77;
  TEST_ASSERT_TRUE(dev77.begin(cfg77).ok());
  TEST_ASSERT_TRUE(dev77.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_UINT8(0x77, snap.i2cAddress);

  FakeBus wrongAddressBus;
  wrongAddressBus.deviceAddress = 0x77;
  BME280::BME280 wrongAddressDev;
  Status st = wrongAddressDev.begin(makeConfig(wrongAddressBus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x76, st.detail);
  TEST_ASSERT_FALSE(wrongAddressDev.isInitialized());

  FakeBus wrongChipIdBus;
  wrongChipIdBus.deviceAddress = 0x77;
  wrongChipIdBus.chipId = 0x61;
  Config wrongChipCfg = makeConfig(wrongChipIdBus);
  wrongChipCfg.i2cAddress = 0x77;
  BME280::BME280 wrongChipDev;
  st = wrongChipDev.begin(wrongChipCfg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x61, st.detail);
  TEST_ASSERT_FALSE(wrongChipDev.isInitialized());
}

void test_begin_rejects_wrong_chip_id() {
  FakeBus bus;
  bus.chipId = 0x61;
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x61, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
}

void test_begin_address_nack_maps_to_device_not_found() {
  FakeBus bus;
  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, -22);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-22, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.totalFailures());
}

void test_begin_address_nack_after_chip_id_maps_to_device_not_found() {
  {
    FakeBus bus;
    bus.failReadReg = cmd::REG_STATUS;
    bus.failReadRegRemaining = 1;
    bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, -23);
    BME280::BME280 dev;

    Status st = dev.begin(makeConfig(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(-23, st.detail);
    TEST_ASSERT_FALSE(dev.isInitialized());
  }

  {
    FakeBus bus;
    bus.failReadRegEnabled = true;
    bus.failReadReg = cmd::REG_CALIB_TP_START;
    bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, -24);
    BME280::BME280 dev;

    Status st = dev.begin(makeConfig(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(-24, st.detail);
    TEST_ASSERT_FALSE(dev.isInitialized());
  }

  {
    FakeBus bus;
    bus.failWriteOnCall = 1;
    bus.writeError = TransportResult::Error(TransportErr::NACK_ADDRESS, -25);
    BME280::BME280 dev;

    Status st = dev.begin(makeConfig(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::DEVICE_NOT_FOUND),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(-25, st.detail);
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
}

void test_begin_preserves_timeout_transport_error() {
  FakeBus bus;
  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -21);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-21, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
}

void test_begin_preserves_chip_id_bus_and_data_errors() {
  struct MappingCase {
    TransportErr transport;
    Err driver;
  };
  const MappingCase cases[] = {
      {TransportErr::BUS, Err::I2C_BUS},
      {TransportErr::NACK_DATA, Err::I2C_NACK_DATA},
      {TransportErr::OTHER, Err::I2C_ERROR},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    FakeBus bus;
    bus.readErrorRemaining = 1;
    bus.readError = TransportResult::Error(
        cases[i].transport,
        static_cast<int32_t>(-70 - static_cast<int32_t>(i)));
    BME280::BME280 dev;

    Status st = dev.begin(makeConfig(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(cases[i].driver),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(-70 - static_cast<int32_t>(i)), st.detail);
    TEST_ASSERT_FALSE(dev.isInitialized());
  }
}

void test_recover_failure_updates_health_once() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -8);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(1u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(1u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs, dev.lastErrorMs());
}

void test_recover_success_returns_ready() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -9);
  (void)dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t successBefore = dev.totalSuccess();
  bus.nowMs = 4321;
  Status st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_GREATER_THAN_UINT32(successBefore, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(1u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT32(4321u, dev.lastOkMs());
}

void test_recover_chip_id_mismatch_updates_health() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  Calibration priorCalibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
  SampleEnvelope priorSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());

  bus.chipId = 0x61;
  const uint32_t readsBefore = bus.readCalls;
  const Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(0x61, st.detail);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(1u, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(1u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(dev.lastError().code));

  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(snapshot.calibrationState));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(snapshot.configSyncState));
  TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
      static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
  TEST_ASSERT_EQUAL_INT32(0x61, snapshot.hardwareConfigDirtyError.detail);
  assertCalibrationEqual(priorCalibration, snapshot.calibration);

  Calibration unavailable{};
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(
                              dev.getCalibration(unavailable).code));
  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(priorSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));
  assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
}

void test_recover_preserves_transport_error_code() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::NACK_ADDRESS, 7);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_set_oversampling_rejects_invalid_compensation_combo_without_write() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  const uint32_t writesBefore = bus.writeCalls;

  Status st = dev.setOversamplingT(Oversampling::SKIP);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(writesBefore, bus.writeCalls);

  Oversampling osrs = Oversampling::SKIP;
  st = dev.getOversamplingT(osrs);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(osrs));
}

void test_humidity_oversampling_writes_ctrl_hum_then_ctrl_meas() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint8_t writesBefore = bus.writeLogLen;
  Status st = dev.setOversamplingH(Oversampling::X4);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(writesBefore + 3u), bus.writeLogLen);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writesBefore]);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_HUM, bus.writeRegLog[writesBefore + 1u]);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X4),
                          bus.writeValueLog[writesBefore + 1u] &
                              cmd::MASK_CTRL_HUM_OSRS_H);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writesBefore + 2u]);

  Oversampling osrs = Oversampling::SKIP;
  TEST_ASSERT_TRUE(dev.getOversamplingH(osrs).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X4),
                          static_cast<uint8_t>(osrs));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_humidity_latch_address_nack_after_ctrl_hum_marks_resync_required() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  const uint32_t writesBefore = bus.writeCalls;
  const uint8_t writeLogStart = bus.writeLogLen;
  bus.failWriteOnCall = writesBefore + 3u;
  bus.writeError =
      TransportResult::Error(TransportErr::NACK_ADDRESS, -233);

  const Status st = dev.setOversamplingH(Oversampling::X4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-233, st.detail);
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 3u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(writeLogStart + 2u, bus.writeLogLen);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_HUM,
                         bus.writeRegLog[writeLogStart + 1u]);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(Oversampling::X4),
      bus.writeValueLog[writeLogStart + 1u] & cmd::MASK_CTRL_HUM_OSRS_H);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(
                              dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-233, dev.hardwareConfigDirtyError().detail);
  Oversampling cached = Oversampling::SKIP;
  TEST_ASSERT_TRUE(dev.getOversamplingH(cached).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(cached));
}

void test_config_change_in_normal_mode_sleeps_writes_config_and_restores() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint8_t writesBefore = bus.writeLogLen;
  Status st = dev.setFilter(Filter::X4);
  TEST_ASSERT_TRUE(st.ok());

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(writesBefore + 3u), bus.writeLogLen);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writesBefore]);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::SLEEP),
                          bus.writeValueLog[writesBefore] & cmd::MASK_CTRL_MEAS_MODE);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CONFIG, bus.writeRegLog[writesBefore + 1u]);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writesBefore + 2u]);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::NORMAL),
                          bus.writeValueLog[writesBefore + 2u] & cmd::MASK_CTRL_MEAS_MODE);

  Mode mode = Mode::SLEEP;
  TEST_ASSERT_TRUE(dev.getMode(mode).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::NORMAL), static_cast<uint8_t>(mode));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_config_write_queues_sleep_then_busy_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t writesBefore = bus.writeCalls;
  const uint8_t writeLogBefore = bus.writeLogLen;
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;

  Status st = dev.setFilter(Filter::X4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(writeLogBefore + 1u, bus.writeLogLen);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  bus.reg[cmd::REG_STATUS] = 0;
  st = dev.setFilter(Filter::X4);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  Filter filter = Filter::OFF;
  TEST_ASSERT_TRUE(dev.getFilter(filter).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Filter::X4),
                          static_cast<uint8_t>(filter));
}

void test_config_write_measuring_after_sleep_marks_dirty_without_config_write() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t statusBefore = bus.statusReadCalls;
  const uint8_t writesBefore = bus.writeLogLen;
  bus.measuringOnStatusReadCall = statusBefore + 1u;

  Status st = dev.setFilter(Filter::X4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(writesBefore + 1u), bus.writeLogLen);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writesBefore]);
}

void test_config_write_timeout_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -41);
  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-41, dev.hardwareConfigDirtyError().detail);
}

void test_config_write_data_nack_marks_dirty_without_restore() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  const SensorSettings prior = dev.sensorSettings();
  const uint32_t writesBefore = bus.writeCalls;
  const uint8_t writeLogStart = bus.writeLogLen;

  bus.failWriteOnCall = writesBefore + 2u;  // sleep succeeds, config fails
  bus.writeError = TransportResult::Error(TransportErr::NACK_DATA, -42);
  Status st = dev.setStandby(Standby::MS_250);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-42, st.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-42, dev.hardwareConfigDirtyError().detail);
  // Failure stops the sequence: no write restores NORMAL or commits settings.
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 2u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(writeLogStart + 1u, bus.writeLogLen);
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_CTRL_MEAS, bus.writeRegLog[writeLogStart]);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::SLEEP),
                          bus.reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE);
  assertSensorSettingsEqual(prior, dev.sensorSettings());
}

void test_humidity_quiesce_write_failure_marks_dirty_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -43);
  Status st = dev.setOversamplingH(Oversampling::X4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-43, dev.hardwareConfigDirtyError().detail);
}

void test_humidity_ctrl_hum_write_failure_marks_dirty_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  // setOversamplingH writes ctrl_meas=SLEEP (quiesce), then ctrl_hum, then the
  // final ctrl_meas. Write #2 is the ctrl_hum write this test targets; the
  // datasheet (3.3.1) singles it out as the one write the device may drop.
  const uint32_t writesBefore = bus.writeCalls;
  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -47);

  Status st = dev.setOversamplingH(Oversampling::X4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 2u, bus.writeCalls);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-47, dev.hardwareConfigDirtyError().detail);

  // The cache must not claim the change landed.
  Oversampling osrsH = Oversampling::SKIP;
  TEST_ASSERT_TRUE(dev.getOversamplingH(osrsH).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Oversampling::X1),
                          static_cast<uint8_t>(osrsH));
}

void test_staged_apply_wait_after_sleep_times_out_on_poll_cap() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  // measuring never clears and the clock never advances, so only the poll cap
  // can end the wait.
  bus.measuringStatusReadsRemaining = 100000u;
  bus.statusReadNowAdvanceMs = 0u;

  TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
  JobPollResult result = pollUntilTerminal(dev, bus, 1, 400);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::APPLY_WAIT_AFTER_SLEEP),
                          static_cast<uint8_t>(result.phase));
}

void test_staged_apply_wait_after_sleep_times_out_on_deadline() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  // measuring never clears, but each status read burns 50 ms, so the phase
  // deadline is crossed long before the poll cap is reached.
  bus.measuringStatusReadsRemaining = 100000u;
  bus.statusReadNowAdvanceMs = 50u;

  TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
  JobPollResult result = pollUntilTerminal(dev, bus, 1, 64);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::APPLY_WAIT_AFTER_SLEEP),
                          static_cast<uint8_t>(result.phase));
  // Prove the deadline ended it, not the 255-poll cap.
  TEST_ASSERT_GREATER_THAN_UINT32(99000u, bus.measuringStatusReadsRemaining);
}

void test_recover_apply_config_first_write_failure_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -44);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-44, dev.hardwareConfigDirtyError().detail);
}

void test_measurement_time_estimate_uses_oversampling_formula() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::X1;
  cfg.osrsP = Oversampling::X1;
  cfg.osrsH = Oversampling::X1;
  cfg.standby = Standby::MS_62_5;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  TEST_ASSERT_EQUAL_UINT32(11u, dev.estimateMeasurementTimeMs());
  TEST_ASSERT_EQUAL_UINT32(63u, dev.getStandbyTimeMs());
  TEST_ASSERT_EQUAL_UINT32(74u, dev.estimateNormalCycleMs());

  TEST_ASSERT_TRUE(dev.setOversamplingT(Oversampling::X16).ok());
  TEST_ASSERT_TRUE(dev.setOversamplingP(Oversampling::X16).ok());
  TEST_ASSERT_TRUE(dev.setOversamplingH(Oversampling::X16).ok());
  TEST_ASSERT_EQUAL_UINT32(114u, dev.estimateMeasurementTimeMs());
}

void test_config_readback_failure_marks_hardware_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CTRL_HUM;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -31);

  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-31, dev.hardwareConfigDirtyError().detail);

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_TRUE(snap.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(snap.hardwareConfigDirtyError.code));
}

void test_synchronous_settings_readback_mismatch_preserves_cache_and_details() {
  const uint8_t mismatchRegisters[] = {
      cmd::REG_CTRL_HUM, cmd::REG_CTRL_MEAS, cmd::REG_CONFIG,
  };
  const uint8_t expectedValues[] = {0x01, 0x24, 0x44};
  const uint8_t actualValues[] = {0x00, 0x25, 0x45};

  for (size_t i = 0; i < sizeof(mismatchRegisters); ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const SensorSettings prior = dev.sensorSettings();
    const uint32_t generationBefore = dev.configGeneration();
    const uint32_t failuresBefore = dev.totalFailures();
    bus.settingsReadbackOverrideEnabled = true;
    bus.settingsReadbackOverrideReg = mismatchRegisters[i];
    bus.settingsReadbackOverrideValue = actualValues[i];

    const Status st = dev.setFilter(Filter::X2);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(st.code));
    const int32_t expectedDetail = static_cast<int32_t>(
        (static_cast<uint32_t>(mismatchRegisters[i]) << 16) |
        (static_cast<uint32_t>(expectedValues[i]) << 8) |
        actualValues[i]);
    TEST_ASSERT_EQUAL_INT32(expectedDetail, st.detail);
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    TEST_ASSERT_EQUAL_INT32(expectedDetail,
                            dev.hardwareConfigDirtyError().detail);
    TEST_ASSERT_EQUAL_UINT32(generationBefore, dev.configGeneration());
    assertSensorSettingsEqual(prior, dev.sensorSettings());
    TEST_ASSERT_EQUAL_UINT32(failuresBefore + 1u, dev.totalFailures());
  }
}

void test_settings_readback_ignores_status_and_reserved_bits() {
  const uint8_t overrideRegisters[] = {
      cmd::REG_CTRL_HUM, cmd::REG_STATUS, cmd::REG_CONFIG,
  };
  // ctrl_hum[7:3], all status bits, and config[1] are not driver-owned.
  const uint8_t overrideValues[] = {0xF9, 0xFF, 0x46};
  for (size_t i = 0; i < sizeof(overrideRegisters); ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.settingsReadbackOverrideEnabled = true;
    bus.settingsReadbackOverrideReg = overrideRegisters[i];
    bus.settingsReadbackOverrideValue = overrideValues[i];
    TEST_ASSERT_TRUE(dev.setFilter(Filter::X2).ok());
    TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  }
}

void test_staged_apply_verification_is_one_callback_and_keeps_desired_dirty() {
  for (uint8_t transportFailure = 0; transportFailure < 2; ++transportFailure) {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    const SensorSettings desired = makeDesiredSettings();
    const uint32_t generationBefore = dev.configGeneration();
    TEST_ASSERT_TRUE(dev.startApplySettingsJob(desired).inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_VERIFY);
    assertSensorSettingsEqual(desired, dev.sensorSettings());

    if (transportFailure != 0) {
      bus.failReadRegEnabled = true;
      bus.failReadReg = cmd::REG_CTRL_HUM;
      bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -239);
    } else {
      bus.reg[cmd::REG_CTRL_MEAS] ^= cmd::MASK_CTRL_MEAS_MODE;
    }
    const uint32_t callsBefore = totalBusCalls(bus);
    const JobPollResult failed = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                            static_cast<uint8_t>(failed.state));
    TEST_ASSERT_EQUAL_UINT8(1u, failed.callbacksUsed);
    TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(transportFailure != 0
                                 ? Err::I2C_TIMEOUT
                                 : Err::RESYNC_REQUIRED),
        static_cast<uint8_t>(failed.status.code));
    if (transportFailure != 0) {
      TEST_ASSERT_EQUAL_INT32(-239, failed.status.detail);
    } else {
      const uint8_t expected = static_cast<uint8_t>(
          (static_cast<uint8_t>(desired.osrsT) <<
           cmd::BIT_CTRL_MEAS_OSRS_T) |
          (static_cast<uint8_t>(desired.osrsP) <<
           cmd::BIT_CTRL_MEAS_OSRS_P) |
          (static_cast<uint8_t>(desired.mode) <<
           cmd::BIT_CTRL_MEAS_MODE));
      const uint8_t actual = static_cast<uint8_t>(
          bus.reg[cmd::REG_CTRL_MEAS] &
          (cmd::MASK_CTRL_MEAS_OSRS_T | cmd::MASK_CTRL_MEAS_OSRS_P |
           cmd::MASK_CTRL_MEAS_MODE));
      TEST_ASSERT_EQUAL_INT32(
          static_cast<int32_t>((static_cast<uint32_t>(cmd::REG_CTRL_MEAS)
                                << 16) |
                               (static_cast<uint32_t>(expected) << 8) |
                               actual),
          failed.status.detail);
    }
    TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
    TEST_ASSERT_EQUAL_UINT32(generationBefore, dev.configGeneration());
    assertSensorSettingsEqual(desired, dev.sensorSettings());
  }
}

void test_dirty_state_clears_after_successful_recover_resync() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -32);
  Status st = dev.setStandby(Standby::MS_250);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS), static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_diagnostic_config_write_marks_dirty_after_success_and_recover_clears() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Status st = dev.writeRegister(cmd::REG_CTRL_MEAS, 0);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(0u, bus.reg[cmd::REG_CTRL_MEAS]);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(cmd::REG_CTRL_MEAS, dev.hardwareConfigDirtyError().detail);

  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_diagnostic_config_write_preserves_stale_envelope_but_clears_ready() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.measurementReady());
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

  Status st = dev.writeRegister(cmd::REG_CTRL_MEAS, 0);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));

  Measurement measurement{};
  st = dev.getMeasurement(measurement);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));

  SampleEnvelope after{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
  assertSampleEnvelopeEqual(before, after);
}

void test_multi_register_writes_use_exact_pairs_and_reject_malformed_ranges() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint8_t payload[] = {0x01, 0x02, 0x03, 0x04};
  const uint32_t callsBeforeWrap = totalBusCalls(bus);
  Status st = dev.writeRegisters(0xFE, payload, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_PARAM),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(callsBeforeWrap, totalBusCalls(bus));

  st = dev.writeRegisters(cmd::REG_CTRL_HUM, payload, sizeof(payload));
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(8u, static_cast<uint32_t>(bus.lastWriteLen));
  const uint8_t expected[] = {
      cmd::REG_CTRL_HUM, 0x01,
      cmd::REG_STATUS, 0x02,
      cmd::REG_CTRL_MEAS, 0x03,
      cmd::REG_CONFIG, 0x04,
  };
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, bus.lastWriteData, sizeof(expected));
  TEST_ASSERT_EQUAL_HEX8(0x01, bus.reg[cmd::REG_CTRL_HUM]);
  TEST_ASSERT_EQUAL_HEX8(0x02, bus.reg[cmd::REG_STATUS]);
  TEST_ASSERT_EQUAL_HEX8(0x03, bus.reg[cmd::REG_CTRL_MEAS]);
  TEST_ASSERT_EQUAL_HEX8(0x04, bus.reg[cmd::REG_CONFIG]);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(cmd::REG_CTRL_HUM, dev.hardwareConfigDirtyError().detail);

  FakeBus malformedBus;
  const uint8_t malformed[] = {cmd::REG_CTRL_HUM, 0x01, cmd::REG_STATUS};
  const TransportResult malformedResult = fakeWrite(
      malformedBus.deviceAddress, malformed, sizeof(malformed), 10,
      &malformedBus);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(malformedResult.code));
  TEST_ASSERT_EQUAL_INT32(-5, malformedResult.detail);
  TEST_ASSERT_EQUAL_HEX8(0, malformedBus.reg[cmd::REG_CTRL_HUM]);
}

void test_diagnostic_non_config_write_does_not_mark_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Status st = dev.writeRegister(cmd::REG_PRESS_MSB, 0xAB);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(0xAB, bus.reg[cmd::REG_PRESS_MSB]);
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_diagnostic_config_write_failure_preserves_error_and_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -52);
  Status st = dev.writeRegister(cmd::REG_CONFIG, 0xA0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-52, st.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-52, dev.hardwareConfigDirtyError().detail);
}

void test_diagnostic_config_write_address_nack_does_not_mark_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.deviceAddress = 0x77;
  Status st = dev.writeRegister(cmd::REG_CONFIG, 0xA0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
}

void test_recover_preserves_cached_sample_until_successful_resync_then_invalidates() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  const uint32_t sampleTimestamp = dev.sampleTimestampMs();
  RawSample rawBefore{};
  CompensatedSample compBefore{};
  TEST_ASSERT_TRUE(dev.getRawSample(rawBefore).ok());
  TEST_ASSERT_TRUE(dev.getCompensatedSample(compBefore).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;  // sleep succeeds, config fails
  bus.writeError = TransportResult::Error(TransportErr::BUS, -35);
  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-35, dev.hardwareConfigDirtyError().detail);
  TEST_ASSERT_TRUE(dev.hasSample());

  bus.failWriteOnCall = bus.writeCalls + 2u;  // recover sleep write succeeds, config write fails
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -36);
  st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-35, dev.hardwareConfigDirtyError().detail);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT32(sampleTimestamp, dev.sampleTimestampMs());

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_TRUE(snap.hardwareConfigDirty);
  TEST_ASSERT_TRUE(snap.hasSample);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Filter::OFF),
                          static_cast<uint8_t>(snap.filter));
  TEST_ASSERT_EQUAL_INT32(rawBefore.adcT, snap.rawSample.adcT);
  TEST_ASSERT_EQUAL_INT32(rawBefore.adcP, snap.rawSample.adcP);
  TEST_ASSERT_EQUAL_INT32(rawBefore.adcH, snap.rawSample.adcH);
  TEST_ASSERT_EQUAL_INT32(compBefore.tempC_x100, snap.compSample.tempC_x100);
  TEST_ASSERT_EQUAL_UINT32(compBefore.pressurePa, snap.compSample.pressurePa);
  TEST_ASSERT_EQUAL_UINT32(compBefore.humidityPct_x1024, snap.compSample.humidityPct_x1024);

  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirtyError().ok());
  TEST_ASSERT_FALSE(dev.hasSample());
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.sampleTimestampMs());

  RawSample rawAfter{};
  st = dev.getRawSample(rawAfter);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));
}

void test_resync_job_failure_preserves_cached_sample_until_successful_resync() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  const uint32_t sampleTimestamp = dev.sampleTimestampMs();
  const uint32_t generationBefore = dev.configGeneration();
  SampleEnvelope sampleBefore{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(sampleBefore).ok());

  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -126);
  TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT32(sampleTimestamp, dev.sampleTimestampMs());
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
                          static_cast<uint8_t>(dev.sampleFreshness()));

  SampleEnvelope sampleAfterFailure{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(sampleAfterFailure).ok());
  assertSampleEnvelopeEqual(sampleBefore, sampleAfterFailure);

  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.configGeneration() > generationBefore);
  SampleEnvelope sampleAfterRecovery{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(sampleAfterRecovery).ok());
  assertSampleEnvelopeEqual(sampleBefore, sampleAfterRecovery);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_CHANGE),
                          static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_invalid_begin_does_not_clear_existing_dirty_state() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -34);
  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS), static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  Config bad = makeConfig(bus);
  bad.i2cAddress = 0x75;
  st = dev.begin(bad);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::INVALID_CONFIG),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-34, dev.hardwareConfigDirtyError().detail);
}

void test_apply_config_partial_failure_marks_dirty_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;  // ctrl_meas sleep succeeds, config write fails
  bus.writeError = TransportResult::Error(TransportErr::NACK_DATA, -33);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_INT32(-33, dev.hardwareConfigDirtyError().detail);
}

void test_soft_reset_write_timeout_marks_dirty_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -80);
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-80, st.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-80, dev.hardwareConfigDirtyError().detail);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_soft_reset_write_address_nack_preserves_error_without_dirty_state() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::NACK_ADDRESS, -91);
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-91, st.detail);
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_soft_reset_nvm_im_update_busy_marks_dirty_and_health_failure() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_begin_nvm_transport_error_preserved() {
  FakeBus bus;
  // Chip ID and the quiesce status check must succeed; fail the following NVM
  // status read so this test cannot pass on an earlier idle-check failure.
  bus.failReadOnCall = 3;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -81);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-81, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT32(3u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(1u, bus.statusReadCalls);
  TEST_ASSERT_EQUAL_UINT32(1u, bus.writeCalls);
}

void test_begin_calibration_read_failure_preserves_transport_error() {
  FakeBus bus;
  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CALIB_TP_START;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -89);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-89, st.detail);
  TEST_ASSERT_FALSE(dev.isInitialized());
}

void test_begin_apply_config_failure_marks_dirty_and_stays_uninitialized() {
  FakeBus bus;
  bus.failWriteOnCall = 1;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -90);
  BME280::BME280 dev;

  Status st = dev.begin(makeConfig(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-90, dev.hardwareConfigDirtyError().detail);
}

void test_soft_reset_nvm_transport_error_preserved_and_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 300;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -82);
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-82, st.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_soft_reset_nvm_status_transport_error_preserves_detail() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -92);

  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-92, st.detail);
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_soft_reset_calibration_read_failure_marks_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  setBoschSyntheticCalibration(bus);

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CALIB_H_START;
  bus.readError = TransportResult::Error(TransportErr::BUS, -83);
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));

  Calibration after{};
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(dev.getCalibration(after).code));
}

void test_soft_reset_invalid_calibration_marks_dirty_and_records_health_failure() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.reg[cmd::REG_DIG_T1_LSB] = 0;
  bus.reg[cmd::REG_DIG_T1_MSB] = 0;

  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_soft_reset_apply_config_failure_marks_dirty_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;  // reset write succeeds, apply sleep write fails
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -84);
  Status st = dev.softReset();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_INT32(-84, dev.hardwareConfigDirtyError().detail);
}

void test_soft_reset_success_reloads_calibration_and_clears_dirty() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -85);
  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());

  setBoschSyntheticCalibration(bus);
  st = dev.softReset();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());

  Calibration calib{};
  TEST_ASSERT_TRUE(dev.getCalibration(calib).ok());
  TEST_ASSERT_EQUAL_UINT16(27504, calib.digT1);
  TEST_ASSERT_EQUAL_INT16(26435, calib.digT2);
  TEST_ASSERT_EQUAL_UINT16(36477, calib.digP1);
}

void test_soft_reset_reapplies_control_registers_the_device_cleared() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::X2;
  cfg.osrsP = Oversampling::X4;
  cfg.osrsH = Oversampling::X8;
  cfg.filter = Filter::X4;
  cfg.standby = Standby::MS_250;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint8_t ctrlHumAfterBegin = bus.reg[cmd::REG_CTRL_HUM];
  const uint8_t ctrlMeasAfterBegin = bus.reg[cmd::REG_CTRL_MEAS];
  const uint8_t configAfterBegin = bus.reg[cmd::REG_CONFIG];
  TEST_ASSERT_NOT_EQUAL_UINT8(0x00, ctrlHumAfterBegin);
  TEST_ASSERT_NOT_EQUAL_UINT8(0x00, configAfterBegin);

  // The fake models the power-on-reset: writing 0xB6 to 0xE0 clears the three
  // control registers, so a driver that failed to re-apply them would leave
  // the device at its reset defaults.
  TEST_ASSERT_TRUE(dev.softReset().ok());
  TEST_ASSERT_EQUAL_UINT32(1u, bus.softResetCount);
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());

  TEST_ASSERT_EQUAL_HEX8(ctrlHumAfterBegin, bus.reg[cmd::REG_CTRL_HUM]);
  TEST_ASSERT_EQUAL_HEX8(ctrlMeasAfterBegin, bus.reg[cmd::REG_CTRL_MEAS]);
  TEST_ASSERT_EQUAL_HEX8(configAfterBegin, bus.reg[cmd::REG_CONFIG]);
}

void test_staged_soft_reset_reapplies_control_registers_and_verifies() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::X2;
  cfg.osrsP = Oversampling::X4;
  cfg.osrsH = Oversampling::X8;
  cfg.filter = Filter::X4;
  cfg.standby = Standby::MS_250;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint8_t ctrlHumAfterBegin = bus.reg[cmd::REG_CTRL_HUM];
  const uint8_t ctrlMeasAfterBegin = bus.reg[cmd::REG_CTRL_MEAS];
  const uint8_t configAfterBegin = bus.reg[cmd::REG_CONFIG];

  TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
  JobPollResult result = pollUntilTerminal(dev, bus, 1, 64);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(1u, bus.softResetCount);
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());

  // APPLY_VERIFY must have seen the re-applied image, not the reset defaults.
  TEST_ASSERT_EQUAL_HEX8(ctrlHumAfterBegin, bus.reg[cmd::REG_CTRL_HUM]);
  TEST_ASSERT_EQUAL_HEX8(ctrlMeasAfterBegin, bus.reg[cmd::REG_CTRL_MEAS]);
  TEST_ASSERT_EQUAL_HEX8(configAfterBegin, bus.reg[cmd::REG_CONFIG]);
}

void test_soft_reset_success_invalidates_cached_samples() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());

  Status st = dev.softReset();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.hasSample());
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.sampleTimestampMs());

  RawSample raw{};
  st = dev.getRawSample(raw);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));
}

void test_recover_returns_busy_when_nvm_update_in_progress_without_calibration_read() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  setBoschSyntheticCalibration(bus);
  bus.imUpdateStatusReadsRemaining = 2;
  const uint32_t statusReadsBefore = bus.statusReadCalls;
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(bus.calibrationReadWhileImUpdate);
  TEST_ASSERT_EQUAL_UINT32(statusReadsBefore + 2u, bus.statusReadCalls);

  Calibration calib{};
  TEST_ASSERT_TRUE(dev.getCalibration(calib).ok());
  TEST_ASSERT_NOT_EQUAL_UINT16(27504, calib.digT1);
}

void test_recover_nvm_transport_error_updates_health_and_preserves_error() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t readsBefore = bus.readCalls;
  const uint32_t statusReadsBefore = bus.statusReadCalls;
  const uint32_t writesBefore = bus.writeCalls;
  // Identity and the quiesce status check must succeed; fail the following NVM
  // status read so this test exercises recover's NVM failure handling.
  bus.failReadOnCall = readsBefore + 3u;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -86);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-86, st.detail);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 3u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(statusReadsBefore + 1u, bus.statusReadCalls);
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
}

void test_recover_invalid_calibration_records_health_failure() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  Calibration priorCalibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
  SampleEnvelope priorSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());

  bus.reg[cmd::REG_DIG_T1_LSB] = 0;
  bus.reg[cmd::REG_DIG_T1_MSB] = 0;

  const uint32_t writesBefore = bus.writeCalls;
  const Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));

  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(snapshot.calibrationState));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(snapshot.configSyncState));
  TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(
                              snapshot.hardwareConfigDirtyError.code));
  assertCalibrationEqual(priorCalibration, snapshot.calibration);
  TEST_ASSERT_NOT_EQUAL_UINT16(0u, snapshot.calibration.digT1);

  Calibration unavailable{};
  const Calibration unavailableBefore = unavailable;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(
                              dev.getCalibration(unavailable).code));
  assertCalibrationEqual(unavailableBefore, unavailable);
  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(priorSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));
  assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
}

void test_recover_changed_tp_then_h_failure_invalidates_calibration() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  Calibration priorCalibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
  SampleEnvelope priorSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());
  putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
  bus.reg[cmd::REG_DIG_H1] = 0xA5;
  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CALIB_H_START;
  bus.readError = TransportResult::Error(TransportErr::BUS, -187);

  const uint32_t readsBefore = bus.readCalls;
  const uint32_t writesBefore = bus.writeCalls;
  const Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-187, st.detail);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 5u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_H_START, bus.lastReadReg);

  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(snapshot.calibrationState));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(snapshot.configSyncState));
  TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(
                              snapshot.hardwareConfigDirtyError.code));
  TEST_ASSERT_EQUAL_INT32(-187, snapshot.hardwareConfigDirtyError.detail);
  assertCalibrationEqual(priorCalibration, snapshot.calibration);
  TEST_ASSERT_NOT_EQUAL_UINT16(0x4321, snapshot.calibration.digT1);
  TEST_ASSERT_NOT_EQUAL_UINT8(0xA5, snapshot.calibration.digH1);

  Calibration unavailable{};
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(
                              dev.getCalibration(unavailable).code));
  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(priorSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));
  assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
}

void test_recover_changed_candidate_apply_failure_stays_private() {
  for (uint8_t outcome = 0; outcome < 2; ++outcome) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);

    Calibration priorCalibration{};
    TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
    SampleEnvelope priorSample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());
    putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
    putLe16(bus, cmd::REG_DIG_P1_LSB, 0x5678);

    const uint32_t readsBefore = bus.readCalls;
    const uint32_t writesBefore = bus.writeCalls;
    if (outcome == 0) {
      bus.failWriteOnCall = writesBefore + 2u;
      bus.writeError = TransportResult::Error(TransportErr::NACK_DATA, -188);
    } else {
      bus.failReadOnCall = readsBefore + 6u;
      bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -189);
    }

    const Status st = dev.recover();
    const Err expectedError = outcome == 0 ? Err::I2C_NACK_DATA
                                           : Err::I2C_TIMEOUT;
    const int32_t expectedDetail = outcome == 0 ? -188 : -189;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedError),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_EQUAL_INT32(expectedDetail, st.detail);
    TEST_ASSERT_EQUAL_UINT32(readsBefore + (outcome == 0 ? 5u : 6u),
                             bus.readCalls);
    TEST_ASSERT_EQUAL_UINT32(writesBefore + (outcome == 0 ? 2u : 4u),
                             bus.writeCalls);

    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(snapshot.calibrationState));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
        static_cast<uint8_t>(snapshot.configSyncState));
    TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(expectedError),
        static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
    TEST_ASSERT_EQUAL_INT32(expectedDetail,
                            snapshot.hardwareConfigDirtyError.detail);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedError),
                            static_cast<uint8_t>(dev.lastError().code));
    TEST_ASSERT_EQUAL_INT32(expectedDetail, dev.lastError().detail);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(
                                snapshot.lastMeasurementStatus.code));
    assertCalibrationEqual(priorCalibration, snapshot.calibration);
    TEST_ASSERT_NOT_EQUAL_UINT16(0x4321, snapshot.calibration.digT1);
    TEST_ASSERT_NOT_EQUAL_UINT16(0x5678, snapshot.calibration.digP1);

    Calibration unavailable{};
    const Calibration unavailableBefore = unavailable;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(
                                dev.getCalibration(unavailable).code));
    assertCalibrationEqual(unavailableBefore, unavailable);
    SampleEnvelope retained{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
    assertSampleEnvelopeEqual(priorSample, retained);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
        static_cast<uint8_t>(dev.sampleFreshness()));
    assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
  }
}

void test_set_mode_forced_does_not_trigger_conversion() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.setMode(Mode::FORCED);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::SLEEP),
                          bus.reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE);
  TEST_ASSERT_FALSE(dev.measurementReady());
}

void test_example_transport_reports_setup_failures_and_allows_retry() {
  Wire._setBeginResult(false);
  TEST_ASSERT_FALSE(transport::initWire(8, 9, 400000, 77));

  Wire._clearBeginResult();
  Wire._setClockResult(false);
  const uint32_t clockCallsBefore = Wire._clockCalls;
  TEST_ASSERT_TRUE(transport::initWire(8, 9, 400000, 77));
  TEST_ASSERT_EQUAL_UINT32(clockCallsBefore, Wire._clockCalls);
  TEST_ASSERT_EQUAL_UINT32(400000, Wire._beginFrequency);

  Wire._clearClockResult();
  TEST_ASSERT_TRUE(transport::initWire(8, 9, 400000, 77));
  TEST_ASSERT_EQUAL_UINT32(77u, Wire.getTimeOut());
}

void test_example_transport_applies_read_timeout_to_supplied_bus() {
  TwoWire selected;
  selected.setTimeOut(77);
  Wire.setTimeOut(88);
  const uint8_t tx = 0;
  uint8_t rx = 0;
  TEST_ASSERT_TRUE(transport::wireWriteRead(0x76, &tx, 1, &rx, 1, 3, &selected).ok());
  TEST_ASSERT_EQUAL_UINT32(3u, selected.getTimeOut());
  TEST_ASSERT_EQUAL_UINT32(88u, Wire.getTimeOut());
  TEST_ASSERT_TRUE(transport::wireWriteRead(0x76, &tx, 1, &rx, 1, 70000, &selected).ok());
  TEST_ASSERT_EQUAL_UINT32(65535u, selected.getTimeOut());
  TEST_ASSERT_TRUE(transport::wireWrite(0x76, &tx, 1, 2, &selected).ok());
  TEST_ASSERT_EQUAL_UINT32(2u, selected.getTimeOut());
  TEST_ASSERT_TRUE(transport::wireWrite(0x76, &tx, 1, 70000, &selected).ok());
  TEST_ASSERT_EQUAL_UINT32(65535u, selected.getTimeOut());
}

void test_example_transport_maps_wire_errors_and_applies_callback_timeout() {
  transport::resetTransferStats();
  Wire._clearEndTransmissionResult();
  Wire._clearRequestFromOverride();

  TEST_ASSERT_TRUE(transport::initWire(8, 9, 400000, 77));
  TEST_ASSERT_EQUAL_UINT32(77u, Wire.getTimeOut());

  const uint8_t byte = 0x55;

  Wire._setEndTransmissionResult(2);
  TransportResult st = transport::wireWrite(0x76, &byte, 1, 123, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::NACK_ADDRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(2, st.detail);
  TEST_ASSERT_EQUAL_UINT32(123u, Wire.getTimeOut());

  Wire._setEndTransmissionResult(3);
  st = transport::wireWrite(0x76, &byte, 1, 999, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(3, st.detail);
  TEST_ASSERT_EQUAL_UINT32(999u, Wire.getTimeOut());

  Wire._setEndTransmissionResult(4);
  st = transport::wireWrite(0x76, &byte, 1, 999, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::BUS),
                          static_cast<uint8_t>(st.code));

  Wire._setEndTransmissionResult(5);
  st = transport::wireWrite(0x76, &byte, 1, 999, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::TIMEOUT),
                          static_cast<uint8_t>(st.code));

  Wire._setEndTransmissionResult(1);
  st = transport::wireWrite(0x76, &byte, 1, 999, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(1, st.detail);
  const transport::TransferStats stats = transport::transferStats();
  TEST_ASSERT_EQUAL_UINT32(0u, stats.read);
  TEST_ASSERT_EQUAL_UINT32(5u, stats.write);
  TEST_ASSERT_EQUAL_UINT32(5u, stats.total);
}

void test_example_transport_validates_params_and_handles_write_read() {
  transport::resetTransferStats();
  const uint8_t tx = 0x00;
  uint8_t rx = 0;

  TransportResult st = transport::wireWrite(0x76, nullptr, 1, 50, nullptr);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-1, st.detail);

  st = transport::wireWrite(0x76, &tx, 0, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-2, st.detail);

  st = transport::wireWriteRead(0x76, nullptr, 1, &rx, 1, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-2, st.detail);

  st = transport::wireWriteRead(0x76, &tx, 1, nullptr, 1, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-2, st.detail);

  Wire._setEndTransmissionResult(0);
  Wire._setRequestFromResult(1);
  st = transport::wireWriteRead(0x76, &tx, 1, &rx, 1, 50, &Wire);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(st.writeCount));
  TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(st.readCount));

  Wire._setRequestFromResult(0);
  st = transport::wireWriteRead(0x76, &tx, 1, &rx, 1, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OK),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(st.writeCount));
  TEST_ASSERT_EQUAL_UINT32(0u, static_cast<uint32_t>(st.readCount));

  transport::TransferStats stats = transport::transferStats();
  TEST_ASSERT_EQUAL_UINT32(2u, stats.read);
  TEST_ASSERT_EQUAL_UINT32(0u, stats.write);
  TEST_ASSERT_EQUAL_UINT32(2u, stats.total);
  transport::resetTransferStats();
  stats = transport::transferStats();
  TEST_ASSERT_EQUAL_UINT32(0u, stats.read);
  TEST_ASSERT_EQUAL_UINT32(0u, stats.write);
  TEST_ASSERT_EQUAL_UINT32(0u, stats.total);
}

void test_example_transport_counters_saturate_without_wrapping() {
  transport::TransferStats& stats = transport::transferStatsStorage();
  stats.read = UINT32_MAX;
  stats.write = UINT32_MAX;
  stats.total = UINT32_MAX;

  transport::incrementSaturating(stats.read);
  transport::incrementSaturating(stats.write);
  transport::incrementSaturating(stats.total);

  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, stats.read);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, stats.write);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, stats.total);
  transport::resetTransferStats();
}

void test_example_transport_honors_wire_128_byte_capacity_boundary() {
  static_assert(I2C_BUFFER_LENGTH == 128,
                "native Wire stub must model ESP32's 128-byte buffer");
  uint8_t tx[129] = {};
  uint8_t rx[129] = {};
  Wire._setEndTransmissionResult(0);
  Wire._clearRequestFromOverride();

  TransportResult st = transport::wireWrite(0x76, tx, 128, 50, &Wire);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(128u, static_cast<uint32_t>(st.writeCount));

  st = transport::wireWrite(0x76, tx, 129, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(129, st.detail);

  Wire._setRequestFromResult(128);
  st = transport::wireWriteRead(0x76, tx, 128, rx, 128, 50, &Wire);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT32(128u, static_cast<uint32_t>(st.writeCount));
  TEST_ASSERT_EQUAL_UINT32(128u, static_cast<uint32_t>(st.readCount));

  st = transport::wireWriteRead(0x76, tx, 129, rx, 1, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-4, st.detail);
  st = transport::wireWriteRead(0x76, tx, 1, rx, 129, 50, &Wire);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TransportErr::OTHER),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-4, st.detail);
  Wire._clearRequestFromOverride();
}

void test_recover_reaches_offline_when_threshold_is_one() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -10);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.isOnline());
}

void test_offline_history_does_not_block_public_register_read() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -11);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t readsBefore = bus.readCalls;
  const uint32_t successesBefore = dev.totalSuccess();
  const uint32_t failuresBefore = dev.totalFailures();
  uint8_t value = 0;
  st = dev.readRegister(cmd::REG_CHIP_ID, value);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_HEX8(cmd::CHIP_ID_BME280, value);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(successesBefore + 1u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_offline_history_does_not_block_typed_config_setters() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -111);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR), static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());

  const uint32_t callsBefore = totalBusCalls(bus);
  const uint32_t successesBefore = dev.totalSuccess();
  const uint32_t failuresBefore = dev.totalFailures();
  st = dev.setMode(Mode::SLEEP);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.setOversamplingT(Oversampling::X2);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.setOversamplingP(Oversampling::X2);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.setOversamplingH(Oversampling::X2);
  TEST_ASSERT_TRUE(st.ok());

  TEST_ASSERT_EQUAL_UINT32(callsBefore + 14u, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT32(successesBefore + 14u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_probe_works_while_offline_without_clearing_latch() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -87);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t failuresBefore = dev.totalFailures();
  st = dev.probe();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
}

void test_successful_recover_from_offline_clears_latch_and_allows_i2c() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -88);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  st = dev.recover();
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());

  const uint32_t readsBefore = bus.readCalls;
  uint8_t value = 0;
  st = dev.readRegister(cmd::REG_CHIP_ID, value);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_GREATER_THAN_UINT32(readsBefore, bus.readCalls);
}

void test_failed_recover_from_offline_reports_current_health_observation() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 3;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  for (uint8_t i = 0; i < cfg.offlineThreshold; ++i) {
    bus.readErrorRemaining = 1;
    bus.readError = TransportResult::Error(TransportErr::OTHER, -12);
    (void)dev.recover();
  }
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  bus.writeErrorRemaining = 1;
  bus.writeError = TransportResult::Error(TransportErr::OTHER, -13);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_ERROR),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(1u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(cfg.offlineThreshold) + 1u,
                           dev.totalFailures());

  const uint32_t readsBefore = bus.readCalls;
  uint8_t value = 0;
  st = dev.readRegister(cmd::REG_CHIP_ID, value);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_EQUAL_HEX8(cmd::CHIP_ID_BME280, value);
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
}

void test_recovery_job_from_offline_clears_latch_and_allows_i2c() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -120);
  Status st = dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t callsBefore = totalBusCalls(bus);
  st = dev.startRecoveryJob();
  TEST_ASSERT_TRUE(st.inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_GREATER_THAN_UINT32(callsBefore, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_FALSE(dev.hardwareConfigDirty());
}

void test_recovery_job_from_offline_failure_reasserts_offline_latch() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -121);
  (void)dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CHIP_ID;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -122);
  Status st = dev.startRecoveryJob();
  TEST_ASSERT_TRUE(st.inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_INT32(-122, result.status.detail);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_TRUE(dev.consecutiveFailures() >= cfg.offlineThreshold);
}

void test_recovery_job_from_offline_updates_health_before_job_completion() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -125);
  (void)dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_TRUE(dev.consecutiveFailures() >= cfg.offlineThreshold);

  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));

  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());

  const uint32_t readsBefore = bus.readCalls;
  uint8_t value = 0;
  Status st = dev.readRegister(cmd::REG_CHIP_ID, value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::BUSY),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(readsBefore, bus.readCalls);

  result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_offline_history_does_not_block_staged_measurement_job() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.offlineThreshold = 1;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.readErrorRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::OTHER, -123);
  (void)dev.recover();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::OFFLINE),
                          static_cast<uint8_t>(dev.state()));

  const uint32_t callsBefore = totalBusCalls(bus);
  const uint32_t successesBefore = dev.totalSuccess();
  const uint32_t failuresBefore = dev.totalFailures();
  Status st = dev.startForcedMeasurementJob();
  TEST_ASSERT_TRUE(st.inProgress());
  TEST_ASSERT_EQUAL_UINT32(callsBefore, totalBusCalls(bus));

  const JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(1u, result.instructionsUsed);
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT32(successesBefore + 1u, dev.totalSuccess());
  TEST_ASSERT_EQUAL_UINT32(failuresBefore, dev.totalFailures());
  TEST_ASSERT_EQUAL_UINT8(0u, dev.consecutiveFailures());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_forced_measurement_timing_wraparound_reaches_ready() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.nowMs = 0xFFFFFFF8u;
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.measurementReady());

  // Elapsed time across uint32 wrap should still satisfy forced-mode deadline.
  bus.nowMs = 20u;
  dev.tick(bus.nowMs);
  TEST_ASSERT_TRUE(dev.measurementReady());
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs, dev.sampleTimestampMs());
  TEST_ASSERT_EQUAL_UINT32(0u, dev.sampleAgeMs(bus.nowMs));
  TEST_ASSERT_EQUAL_UINT32(25u, dev.sampleAgeMs(bus.nowMs + 25u));

  Measurement m{};
  st = dev.getMeasurement(m);
  TEST_ASSERT_TRUE(st.ok());
}

void test_sample_freshness_none_before_capture() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  TEST_ASSERT_FALSE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::NONE),
                          static_cast<uint8_t>(dev.sampleFreshness()));
  TEST_ASSERT_FALSE(dev.sampleFresh(bus.nowMs, 1000));

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::NONE),
                          static_cast<uint8_t>(snap.sampleFreshness));
}

void test_sample_freshness_fresh_after_successful_capture() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::FRESH),
                          static_cast<uint8_t>(dev.sampleFreshness()));
  TEST_ASSERT_TRUE(dev.sampleFresh(bus.nowMs, 0));
  TEST_ASSERT_TRUE(dev.sampleFresh(bus.nowMs + 10u, 10));
  TEST_ASSERT_FALSE(dev.sampleFresh(bus.nowMs + 11u, 10));
}

void test_sample_freshness_stale_after_failed_refresh() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::FRESH),
                          static_cast<uint8_t>(dev.sampleFreshness()));

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_STATUS;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -70);
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_ERROR),
                          static_cast<uint8_t>(dev.sampleFreshness()));
  TEST_ASSERT_FALSE(dev.sampleFresh(bus.nowMs, 1000));
}

void test_sample_freshness_stale_when_hardware_config_dirty() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  bus.failWriteOnCall = bus.writeCalls + 2u;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -71);
  Status st = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
                          static_cast<uint8_t>(dev.sampleFreshness()));
  TEST_ASSERT_FALSE(dev.sampleFresh(bus.nowMs, 1000));

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
                          static_cast<uint8_t>(snap.sampleFreshness));
}

void test_sample_fresh_uses_wrap_safe_age_check() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  bus.nowMs = 0xFFFFFFF0u;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  const uint32_t sampleTs = dev.sampleTimestampMs();
  TEST_ASSERT_TRUE(dev.sampleFresh(sampleTs + 10u, 10));
  TEST_ASSERT_FALSE(dev.sampleFresh(sampleTs + 11u, 10));
}

void test_normal_mode_request_waits_for_fresh_cycle() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  cfg.standby = Standby::MS_125;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.measurementReady());

  const uint32_t readsAfterRequest = bus.readCalls;
  dev.tick(bus.nowMs);
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest, bus.readCalls);

  const uint32_t worstPhaseFreshnessMs =
      (2u * dev.estimateMeasurementTimeMs()) + 157u;
  TEST_ASSERT_EQUAL_UINT32(179u, worstPhaseFreshnessMs);
  bus.nowMs += worstPhaseFreshnessMs - 1U;
  dev.tick(bus.nowMs);
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest, bus.readCalls);

  bus.nowMs += 1U;
  dev.tick(bus.nowMs);
  TEST_ASSERT_TRUE(dev.measurementReady());
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_DATA_START, bus.lastReadReg);
  TEST_ASSERT_EQUAL_UINT32(8u, bus.lastReadLen);
}

Config shortStandbyConfig(FakeBus& bus) {
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  cfg.osrsT = Oversampling::X16;
  cfg.osrsP = Oversampling::SKIP;
  cfg.osrsH = Oversampling::SKIP;
  cfg.standby = Standby::MS_0_5;
  return cfg;
}

void setNormalCycleAt(FakeBus& bus, uint32_t elapsedMs) {
  // Half-ms units: convert for 76, then stand by for one.
  const uint32_t halfMs = 2u * elapsedMs;
  const int32_t completed = static_cast<int32_t>((halfMs + 1u) / 77u);
  bus.reg[cmd::REG_STATUS] = halfMs % 77u < 76u ? cmd::MASK_STATUS_MEASURING : 0;
  setRawSample(bus, 0x80000, 519888 + completed, 0x8000);
}

void test_normal_mode_reads_completed_sample_during_next_conversion() {
  struct Case {
    uint32_t start;
    uint32_t captureMs;
  };
  const Case cases[] = {{1000u, 81u}, {0xFFFFFFF0u, 104u}};
  for (const Case& c : cases) {
    FakeBus bus;
    bus.nowMs = c.start;
    setBoschSyntheticCalibration(bus);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(shortStandbyConfig(bus)).ok());
    TEST_ASSERT_EQUAL_UINT32(40u, dev.estimateMeasurementTimeMs());
    const uint32_t calls = totalBusCalls(bus);
    const uint32_t statusReads = bus.statusReadCalls;
    const uint32_t writes = bus.writeCalls;
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    for (uint32_t ms = 0; ms <= 80; ++ms) {
      setNormalCycleAt(bus, ms);
      dev.tick(c.start + ms);
    }
    TEST_ASSERT_EQUAL_UINT32(calls, totalBusCalls(bus));
    TEST_ASSERT_FALSE(dev.measurementReady());

    // The second result is available from 76.5 ms, the third is not due until 115.
    setNormalCycleAt(bus, c.captureMs);
    TEST_ASSERT_EQUAL_HEX8(cmd::MASK_STATUS_MEASURING, bus.reg[cmd::REG_STATUS]);
    const uint32_t now = c.start + c.captureMs;
    dev.tick(now);
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
    TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT32(writes, bus.writeCalls);
    TEST_ASSERT_EQUAL_UINT32(statusReads, bus.statusReadCalls);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_DATA_START, bus.lastReadReg);
    TEST_ASSERT_EQUAL_UINT32(8u, bus.lastReadLen);
    TEST_ASSERT_TRUE(dev.lastOkTimeValid());
    TEST_ASSERT_EQUAL_UINT32(now, dev.lastOkMs());
    SampleEnvelope sample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(sample).ok());
    TEST_ASSERT_EQUAL_INT32(519890, sample.rawSample.adcT);
    TEST_ASSERT_EQUAL_UINT32(1u, sample.sampleSequence);
    TEST_ASSERT_EQUAL_UINT32(now, sample.timestampMs);
    TEST_ASSERT_TRUE(dev.sampleFreshness() == SampleFreshness::FRESH);
    Measurement measurement{};
    TEST_ASSERT_TRUE(dev.getMeasurement(measurement).ok());
    TEST_ASSERT_TRUE(measurement.temperatureValid);
    TEST_ASSERT_FALSE(measurement.pressureValid);
    TEST_ASSERT_FALSE(measurement.humidityValid);
    TEST_ASSERT_TRUE(dev.getMeasurement(measurement).is(Err::MEASUREMENT_NOT_READY));
    dev.tick(now + 1u);
    TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));
  }
}

void test_normal_mode_burst_error_preserves_sample_and_ends_request() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(shortStandbyConfig(bus)).ok());
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  setNormalCycleAt(bus, 81);
  dev.tick(bus.nowMs + 81u);
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

  bus.nowMs += 154u;  // Four cycles after the first request.
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  setNormalCycleAt(bus, 154u + 81u);
  bus.failReadReg = cmd::REG_DATA_START;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -184);
  const uint32_t calls = totalBusCalls(bus);
  const uint32_t now = bus.nowMs + 81u;
  dev.tick(now);
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().is(Err::I2C_NACK_DATA));
  TEST_ASSERT_EQUAL_INT32(-184, dev.lastMeasurementStatus().detail);
  TEST_ASSERT_TRUE(dev.lastErrorTimeValid());
  TEST_ASSERT_EQUAL_UINT32(now, dev.lastErrorMs());
  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_FALSE(snapshot.measurementRequested);
  TEST_ASSERT_FALSE(snapshot.measurementReady);
  TEST_ASSERT_TRUE(snapshot.sampleFreshness == SampleFreshness::STALE_AFTER_ERROR);
  assertSampleEnvelopeEqual(before, snapshot.sample);
  dev.tick(now + 100u);
  TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));
}

void test_normal_freshness_budget_covers_every_standby_tolerance() {
  // Bosch specifies standby time accuracy as max +/-25%, so the private
  // freshness budget must reserve the worst-case standby for every setting.
  // Public accessors keep reporting the nominal value.
  struct Case {
    Standby standby;
    uint32_t nominalMs;
    uint32_t worstCaseMs;
  };
  const Case cases[] = {
      {Standby::MS_0_5, 1u, 1u},        {Standby::MS_10, 10u, 13u},
      {Standby::MS_20, 20u, 25u},       {Standby::MS_62_5, 63u, 79u},
      {Standby::MS_125, 125u, 157u},    {Standby::MS_250, 250u, 313u},
      {Standby::MS_500, 500u, 625u},    {Standby::MS_1000, 1000u, 1250u},
  };

  for (const Case& testCase : cases) {
    FakeBus bus;
    BME280::BME280 dev;
    Config cfg = makeConfig(bus);
    cfg.mode = Mode::NORMAL;
    cfg.standby = testCase.standby;
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    TEST_ASSERT_EQUAL_UINT32(testCase.nominalMs, dev.getStandbyTimeMs());

    const uint32_t startMs = bus.nowMs;
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    const uint32_t readinessMs =
        (2u * dev.estimateMeasurementTimeMs()) + testCase.worstCaseMs;

    dev.tick(startMs + readinessMs - 1u);
    TEST_ASSERT_FALSE(dev.measurementReady());

    dev.tick(startMs + readinessMs);
    TEST_ASSERT_TRUE(dev.measurementReady());
  }
}

void test_high_osr_normal_freshness_deadline_is_wrap_safe() {
  FakeBus bus;
  bus.nowMs = 0xFFFFFFF0u;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::NORMAL;
  cfg.osrsT = Oversampling::X16;
  cfg.osrsP = Oversampling::X16;
  cfg.osrsH = Oversampling::X16;
  cfg.standby = Standby::MS_1000;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  const uint32_t requestStartMs = bus.nowMs;
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  const uint32_t readinessMs =
      (2u * dev.estimateMeasurementTimeMs()) + 1250u;
  TEST_ASSERT_EQUAL_UINT32(1478u, readinessMs);
  const uint32_t readsAfterRequest = bus.readCalls;

  dev.tick(requestStartMs + readinessMs - 1u);
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest, bus.readCalls);
  TEST_ASSERT_FALSE(dev.measurementReady());

  dev.tick(requestStartMs + readinessMs);
  TEST_ASSERT_GREATER_THAN_UINT32(readsAfterRequest, bus.readCalls);
  TEST_ASSERT_TRUE(dev.measurementReady());
}

void test_forced_measurement_request_while_busy_tracks_completion() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  // Simulate an in-flight forced conversion (e.g., started by prior config write).
  bus.measuringStatusReadsRemaining = 1;
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(dev.measurementReady());

  bus.nowMs += dev.estimateMeasurementTimeMs();
  dev.tick(bus.nowMs);
  TEST_ASSERT_TRUE(dev.measurementReady());

  Measurement m{};
  st = dev.getMeasurement(m);
  TEST_ASSERT_TRUE(st.ok());
}

void test_ambiguous_high_osr_forced_request_reserves_full_wrap_safe_conversion() {
  FakeBus bus;
  bus.nowMs = 0xFFFFFFF0u;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::X16;
  cfg.osrsP = Oversampling::X16;
  cfg.osrsH = Oversampling::X16;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.measuringStatusReadsRemaining = 2;
  const uint32_t requestStartMs = bus.nowMs;
  TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
  const uint32_t readsAfterRequest = bus.readCalls;
  const uint32_t conversionMs = dev.estimateMeasurementTimeMs();
  TEST_ASSERT_EQUAL_UINT32(114u, conversionMs);

  dev.tick(requestStartMs + conversionMs - 1u);
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest, bus.readCalls);
  TEST_ASSERT_FALSE(dev.measurementReady());

  dev.tick(requestStartMs + conversionMs);
  TEST_ASSERT_EQUAL_UINT32(readsAfterRequest + 1u, bus.readCalls);
  TEST_ASSERT_FALSE(dev.measurementReady());

  dev.tick(requestStartMs + conversionMs + 1u);
  TEST_ASSERT_TRUE(dev.measurementReady());
}

void test_tick_raw_read_failure_records_measurement_status() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_DATA_START;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -55);
  bus.nowMs += dev.estimateMeasurementTimeMs();
  dev.tick(bus.nowMs);

  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_FALSE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_INT32(-55, dev.lastMeasurementStatus().detail);

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.hasSample);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(snap.lastMeasurementStatus.code));

  const uint32_t callsAfterFailure = totalBusCalls(bus);
  dev.tick(bus.nowMs + 1u);
  TEST_ASSERT_EQUAL_UINT32(callsAfterFailure, totalBusCalls(bus));
}

void test_tick_status_and_compensation_failures_are_terminal_until_new_request() {
  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    bus.failReadRegEnabled = true;
    bus.failReadReg = cmd::REG_STATUS;
    bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -56);
    bus.nowMs += dev.estimateMeasurementTimeMs();
    dev.tick(bus.nowMs);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                            static_cast<uint8_t>(dev.lastMeasurementStatus().code));
    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_FALSE(snapshot.measurementRequested);
    const uint32_t callsAfterFailure = totalBusCalls(bus);
    dev.tick(bus.nowMs + 1u);
    TEST_ASSERT_EQUAL_UINT32(callsAfterFailure, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    TEST_ASSERT_GREATER_THAN_UINT32(callsAfterFailure, totalBusCalls(bus));
  }

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, cmd::RAW_PRESSURE_SKIPPED, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    bus.nowMs += dev.estimateMeasurementTimeMs();
    dev.tick(bus.nowMs);
    TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_FALSE(snapshot.measurementRequested);
    const uint32_t callsAfterFailure = totalBusCalls(bus);
    dev.tick(bus.nowMs + 1u);
    TEST_ASSERT_EQUAL_UINT32(callsAfterFailure, totalBusCalls(bus));
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    TEST_ASSERT_GREATER_THAN_UINT32(callsAfterFailure, totalBusCalls(bus));
  }
}

void test_tick_stuck_measuring_times_out_without_raw_read() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  cfg.i2cTimeoutMs = 2;
  cfg.conversionReadyTimeoutMs = 10;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));

  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
  bus.nowMs += dev.estimateMeasurementTimeMs() +
               cfg.conversionReadyTimeoutMs + 1U;
  dev.tick(bus.nowMs);

  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_FALSE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);
}

void test_set_mode_sleep_cancels_pending_measurement_request() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_TRUE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);

  st = dev.setMode(Mode::SLEEP);
  TEST_ASSERT_TRUE(st.ok());

  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);

  st = dev.setMode(Mode::FORCED);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
}

void test_raw_and_compensated_samples_remain_available_after_measurement_read() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  RawSample raw{};
  CompensatedSample comp{};

  Status st = dev.getRawSample(raw);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));
  st = dev.getCompensatedSample(comp);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));

  st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(st.code));
  bus.nowMs += dev.estimateMeasurementTimeMs();
  dev.tick(bus.nowMs);
  TEST_ASSERT_TRUE(dev.measurementReady());

  Measurement m{};
  st = dev.getMeasurement(m);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_FALSE(dev.measurementReady());

  st = dev.getRawSample(raw);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.getCompensatedSample(comp);
  TEST_ASSERT_TRUE(st.ok());
}

void test_calibration_parses_bosch_synthetic_coefficients() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Calibration calib{};
  TEST_ASSERT_TRUE(dev.getCalibration(calib).ok());
  TEST_ASSERT_EQUAL_UINT16(27504, calib.digT1);
  TEST_ASSERT_EQUAL_INT16(26435, calib.digT2);
  TEST_ASSERT_EQUAL_INT16(-1000, calib.digT3);
  TEST_ASSERT_EQUAL_UINT16(36477, calib.digP1);
  TEST_ASSERT_EQUAL_INT16(-10685, calib.digP2);
  TEST_ASSERT_EQUAL_INT16(3024, calib.digP3);
  TEST_ASSERT_EQUAL_INT16(2855, calib.digP4);
  TEST_ASSERT_EQUAL_INT16(140, calib.digP5);
  TEST_ASSERT_EQUAL_INT16(-7, calib.digP6);
  TEST_ASSERT_EQUAL_INT16(15500, calib.digP7);
  TEST_ASSERT_EQUAL_INT16(-14600, calib.digP8);
  TEST_ASSERT_EQUAL_INT16(6000, calib.digP9);
  TEST_ASSERT_EQUAL_UINT8(75, calib.digH1);
  TEST_ASSERT_EQUAL_INT16(362, calib.digH2);
  TEST_ASSERT_EQUAL_UINT8(0, calib.digH3);
  TEST_ASSERT_EQUAL_INT16(325, calib.digH4);
  TEST_ASSERT_EQUAL_INT16(50, calib.digH5);
  TEST_ASSERT_EQUAL_INT8(30, calib.digH6);
}

void test_calibration_parses_signed_boundaries_and_humidity_nibbles() {
  FakeBus bus;
  putLe16(bus, cmd::REG_DIG_T1_LSB, 1);
  putS16(bus, cmd::REG_DIG_T2_LSB, -32768);
  putS16(bus, cmd::REG_DIG_T3_LSB, 32767);
  putLe16(bus, cmd::REG_DIG_P1_LSB, 2);
  putS16(bus, cmd::REG_DIG_P2_LSB, -32768);
  putS16(bus, cmd::REG_DIG_P3_LSB, -1);
  putS16(bus, cmd::REG_DIG_P4_LSB, 0);
  putS16(bus, cmd::REG_DIG_P5_LSB, 32767);
  putS16(bus, cmd::REG_DIG_P6_LSB, -123);
  putS16(bus, cmd::REG_DIG_P7_LSB, 123);
  putS16(bus, cmd::REG_DIG_P8_LSB, -32768);
  putS16(bus, cmd::REG_DIG_P9_LSB, 32767);
  bus.reg[cmd::REG_DIG_H1] = 255;
  putS16(bus, cmd::REG_DIG_H2_LSB, -32768);
  bus.reg[cmd::REG_DIG_H3] = 255;
  setH4H5(bus, 2047, -2048);
  bus.reg[cmd::REG_DIG_H6] = static_cast<uint8_t>(-128);

  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Calibration calib{};
  TEST_ASSERT_TRUE(dev.getCalibration(calib).ok());
  TEST_ASSERT_EQUAL_INT16(-32768, calib.digT2);
  TEST_ASSERT_EQUAL_INT16(32767, calib.digT3);
  TEST_ASSERT_EQUAL_INT16(-32768, calib.digP2);
  TEST_ASSERT_EQUAL_INT16(-1, calib.digP3);
  TEST_ASSERT_EQUAL_INT16(32767, calib.digP5);
  TEST_ASSERT_EQUAL_INT16(-32768, calib.digP8);
  TEST_ASSERT_EQUAL_UINT8(255, calib.digH1);
  TEST_ASSERT_EQUAL_INT16(-32768, calib.digH2);
  TEST_ASSERT_EQUAL_UINT8(255, calib.digH3);
  TEST_ASSERT_EQUAL_INT16(2047, calib.digH4);
  TEST_ASSERT_EQUAL_INT16(-2048, calib.digH5);
  TEST_ASSERT_EQUAL_INT8(-128, calib.digH6);
}

void test_invalid_pressure_calibration_is_rejected() {
  FakeBus busZero;
  setBoschSyntheticCalibration(busZero);
  putLe16(busZero, cmd::REG_DIG_P1_LSB, 0);
  BME280::BME280 zeroDev;
  Status st = zeroDev.begin(makeConfig(busZero));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(zeroDev.isInitialized());

  FakeBus busFfff;
  setBoschSyntheticCalibration(busFfff);
  putLe16(busFfff, cmd::REG_DIG_P1_LSB, 0xFFFF);
  BME280::BME280 ffffDev;
  st = ffffDev.begin(makeConfig(busFfff));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_FALSE(ffffDev.isInitialized());
}

void test_read_calibration_raw_uses_register_bytes_and_preserves_error() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  CalibrationRaw raw{};
  const uint32_t readsBefore = bus.readCalls;
  const uint8_t readLogStart = bus.readLogLen;
  TEST_ASSERT_TRUE(dev.readCalibrationRaw(raw).ok());
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 2u, bus.readCalls);
  TEST_ASSERT_EQUAL_UINT8(readLogStart + 2u, bus.readLogLen);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_TP_START,
                         bus.readRegLog[readLogStart]);
  TEST_ASSERT_EQUAL_UINT32(
      cmd::REG_CALIB_TP_LEN,
      static_cast<uint32_t>(bus.readLengthLog[readLogStart]));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_H_START,
                         bus.readRegLog[readLogStart + 1u]);
  TEST_ASSERT_EQUAL_UINT32(
      cmd::REG_CALIB_H_LEN,
      static_cast<uint32_t>(bus.readLengthLog[readLogStart + 1u]));
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_T1_LSB],
                          raw.tp[cmd::REG_DIG_T1_LSB - cmd::REG_CALIB_TP_START]);
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_P9_MSB],
                          raw.tp[cmd::REG_DIG_P9_MSB - cmd::REG_CALIB_TP_START]);
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_H1],
                          raw.tp[cmd::REG_DIG_H1 - cmd::REG_CALIB_TP_START]);
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_H4_MSB],
                          raw.h[cmd::REG_DIG_H4_MSB - cmd::REG_CALIB_H_START]);
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_H4_H5],
                          raw.h[cmd::REG_DIG_H4_H5 - cmd::REG_CALIB_H_START]);
  TEST_ASSERT_EQUAL_UINT8(bus.reg[cmd::REG_DIG_H5_MSB],
                          raw.h[cmd::REG_DIG_H5_MSB - cmd::REG_CALIB_H_START]);

  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CALIB_H_START;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -31);
  const uint32_t readsBeforeFailure = bus.readCalls;
  Status st = dev.readCalibrationRaw(raw);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_INT32(-31, st.detail);
  TEST_ASSERT_EQUAL_UINT32(readsBeforeFailure + 2u, bus.readCalls);
}

void test_raw_burst_reconstructs_20_and_16_bit_samples() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawBurstBytes(bus, 0xAB, 0xCD, 0xEF, 0x54, 0x32, 0x1F, 0xBE, 0xEF);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(cmd::REG_DATA_START, bus.lastReadReg);
  TEST_ASSERT_EQUAL_UINT32(cmd::DATA_LEN, bus.lastReadLen);

  RawSample raw{};
  TEST_ASSERT_TRUE(dev.getRawSample(raw).ok());
  TEST_ASSERT_EQUAL_INT32(0x54321, raw.adcT);
  TEST_ASSERT_EQUAL_INT32(0xABCDE, raw.adcP);
  TEST_ASSERT_EQUAL_INT32(0xBEEF, raw.adcH);
  TEST_ASSERT_TRUE(raw.temperatureValid);
  TEST_ASSERT_TRUE(raw.pressureValid);
  TEST_ASSERT_TRUE(raw.humidityValid);
}

void test_compensation_matches_datasheet_derived_synthetic_vector() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Calibration calibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(calibration).ok());
  TEST_ASSERT_EQUAL_INT16(-10685, calibration.digP2);

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.measurementReady());

  CompensatedSample comp{};
  TEST_ASSERT_TRUE(dev.getCompensatedSample(comp).ok());
  TEST_ASSERT_EQUAL_INT32(2508, comp.tempC_x100);
  TEST_ASSERT_EQUAL_UINT32(100653, comp.pressurePa);
  TEST_ASSERT_EQUAL_UINT32(51941, comp.humidityPct_x1024);
  TEST_ASSERT_TRUE(comp.temperatureValid);
  TEST_ASSERT_TRUE(comp.pressureValid);
  TEST_ASSERT_TRUE(comp.humidityValid);

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_EQUAL_INT32(128422, snap.tFine);

  Measurement measurement{};
  TEST_ASSERT_TRUE(dev.getMeasurement(measurement).ok());
  TEST_ASSERT_TRUE(measurement.temperatureValid);
  TEST_ASSERT_TRUE(measurement.pressureValid);
  TEST_ASSERT_TRUE(measurement.humidityValid);
}

void test_checked_humidity_overflow_preserves_last_good_sample_envelope() {
  FakeBus bus;
  setExtremeSignedOverflowCalibration(bus);
  setRawSample(bus, cmd::RAW_PRESSURE_SKIPPED, 0, 30000);
  Config cfg = makeConfig(bus);
  cfg.osrsP = Oversampling::SKIP;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Calibration calibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(calibration).ok());
  TEST_ASSERT_EQUAL_UINT16(1u, calibration.digT1);
  TEST_ASSERT_EQUAL_UINT16(1u, calibration.digP1);
  TEST_ASSERT_EQUAL_INT16(32767, calibration.digT2);
  TEST_ASSERT_EQUAL_INT16(32767, calibration.digT3);
  TEST_ASSERT_EQUAL_INT16(32767, calibration.digH2);
  TEST_ASSERT_EQUAL_INT16(2047, calibration.digH4);
  TEST_ASSERT_EQUAL_INT16(2047, calibration.digH5);

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

  setRawSample(bus, cmd::RAW_PRESSURE_SKIPPED, 1048575, 30000);
  captureForcedSample(dev, bus);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::COMPENSATION_ERROR),
                          static_cast<uint8_t>(
                              dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_STRING(toString(Err::COMPENSATION_ERROR),
                           dev.lastMeasurementStatus().msg);
  TEST_ASSERT_TRUE(dev.hasSample());

  SampleEnvelope after{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
  assertSampleEnvelopeEqual(before, after);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_ERROR),
      static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_humidity_compensation_clamps_low_and_high() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  setRawSample(bus, 415148, 519888, 0);
  captureForcedSample(dev, bus);
  CompensatedSample comp{};
  TEST_ASSERT_TRUE(dev.getCompensatedSample(comp).ok());
  TEST_ASSERT_EQUAL_UINT32(0, comp.humidityPct_x1024);
  TEST_ASSERT_TRUE(comp.humidityValid);

  setRawSample(bus, 415148, 519888, 40000);
  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.getCompensatedSample(comp).ok());
  TEST_ASSERT_EQUAL_UINT32(102400, comp.humidityPct_x1024);
  TEST_ASSERT_TRUE(comp.humidityValid);
}

void test_skipped_sentinels_are_explicit_validity_flags() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus,
               cmd::RAW_PRESSURE_SKIPPED,
               519888,
               cmd::RAW_HUMIDITY_SKIPPED);
  Config cfg = makeConfig(bus);
  cfg.osrsP = Oversampling::SKIP;
  cfg.osrsH = Oversampling::SKIP;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());

  RawSample raw{};
  TEST_ASSERT_TRUE(dev.getRawSample(raw).ok());
  TEST_ASSERT_EQUAL_INT32(519888, raw.adcT);
  TEST_ASSERT_EQUAL_INT32(cmd::RAW_PRESSURE_SKIPPED, raw.adcP);
  TEST_ASSERT_EQUAL_INT32(cmd::RAW_HUMIDITY_SKIPPED, raw.adcH);
  TEST_ASSERT_TRUE(raw.temperatureValid);
  TEST_ASSERT_FALSE(raw.pressureValid);
  TEST_ASSERT_FALSE(raw.humidityValid);

  CompensatedSample comp{};
  TEST_ASSERT_TRUE(dev.getCompensatedSample(comp).ok());
  TEST_ASSERT_TRUE(comp.temperatureValid);
  TEST_ASSERT_FALSE(comp.pressureValid);
  TEST_ASSERT_FALSE(comp.humidityValid);
  TEST_ASSERT_EQUAL_UINT32(0, comp.pressurePa);
  TEST_ASSERT_EQUAL_UINT32(0, comp.humidityPct_x1024);

  Measurement measurement{};
  TEST_ASSERT_TRUE(dev.getMeasurement(measurement).ok());
  TEST_ASSERT_TRUE(measurement.temperatureValid);
  TEST_ASSERT_FALSE(measurement.pressureValid);
  TEST_ASSERT_FALSE(measurement.humidityValid);
}

void triggerAndArmForcedJob(BME280::BME280& dev, FakeBus& bus) {
  JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_TRUE(result.phase == JobPhase::FORCE_WAIT_TIME);
  TEST_ASSERT_FALSE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(0u, result.phaseDeadlineMs);
  result = pollWithBudget(dev, bus, 0);
  TEST_ASSERT_TRUE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs + dev.estimateMeasurementTimeMs(),
                           result.phaseDeadlineMs);
}

Config delayedTriggerConfig(FakeBus& bus) {
  Config cfg = makeConfig(bus);
  cfg.i2cTimeoutMs = 50;
  cfg.osrsT = Oversampling::X16;
  cfg.osrsP = Oversampling::X16;
  cfg.osrsH = Oversampling::SKIP;
  bus.forcedTriggerDelayMs = 40;
  return cfg;
}

void test_forced_job_allows_full_conversion_after_delayed_trigger() {
  struct Case {
    uint32_t start;
    bool useHook;
  };
  const Case cases[] = {
      {1000u, true}, {1000u, false},
      {0u - 117u, true},  // Active wait deadline wraps to zero.
      {0u - 40u, false},  // The arming poll itself occurs at zero.
  };
  for (const Case& c : cases) {
    FakeBus bus;
    bus.nowMs = c.start;
    setBoschSyntheticCalibration(bus);
    BME280::BME280 dev;
    Config cfg = delayedTriggerConfig(bus);
    if (!c.useHook) {
      cfg.nowMs = nullptr;
    }
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    TEST_ASSERT_EQUAL_UINT32(77u, dev.estimateMeasurementTimeMs());
    const uint32_t calls = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    const uint32_t id = dev.jobId();
    JobPollResult result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT32(c.start + 40u, bus.nowMs);
    TEST_ASSERT_EQUAL_UINT32(50u, bus.lastWriteTimeoutMs);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS, bus.lastWriteReg);
    TEST_ASSERT_TRUE(result.phase == JobPhase::FORCE_WAIT_TIME);
    TEST_ASSERT_TRUE(result.state == JobState::WAITING);
    TEST_ASSERT_TRUE(result.status.inProgress());
    TEST_ASSERT_FALSE(result.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(0u, result.phaseDeadlineMs);
    TEST_ASSERT_TRUE(dev.lastOkTimeValid());
    TEST_ASSERT_EQUAL_UINT32(c.start, dev.lastOkMs());

    SettingsSnapshot snap{};
    TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
    TEST_ASSERT_TRUE(snap.measurementRequested);
    TEST_ASSERT_FALSE(snap.measurementReady);
    TEST_ASSERT_TRUE(snap.conversionState == ConversionState::IN_PROGRESS);
    TEST_ASSERT_EQUAL_UINT32(c.start, snap.measurementStartMs);
    assertBusyReason(dev.requestMeasurement(), BusyReason::STAGED_JOB_ACTIVE);

    // Poll offsets from write completion. The simulated sensor needs 75 ms.
    const uint32_t trigger = bus.nowMs;
    const uint32_t offsets[] = {0, 37, 57, 75, 76};
    for (uint32_t elapsed : offsets) {
      bus.nowMs = trigger + elapsed;
      bus.reg[cmd::REG_STATUS] = elapsed < 75 ? cmd::MASK_STATUS_MEASURING : 0;
      if (elapsed == 75) {
        setRawSample(bus, 415148, 519888, 0x8000);
      }
      result = pollWithBudget(dev, bus, elapsed == 0 ? 0 : 1);
      TEST_ASSERT_TRUE(result.status.inProgress());
      TEST_ASSERT_TRUE(result.state == JobState::WAITING);
      TEST_ASSERT_TRUE(result.phaseDeadlineActive);
      TEST_ASSERT_EQUAL_UINT32(trigger + 77u, result.phaseDeadlineMs);
      TEST_ASSERT_EQUAL_UINT8(0u, result.callbacksUsed);
    }
    // The staged job still owns the capture 76 ms after the trigger took effect.
    dev.tick(bus.nowMs);
    TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
    TEST_ASSERT_TRUE(snap.measurementRequested);
    TEST_ASSERT_TRUE(snap.lastMeasurementStatus.inProgress());
    TEST_ASSERT_EQUAL_UINT32(c.start, snap.measurementStartMs);
    TEST_ASSERT_EQUAL_UINT32(calls + 1u, totalBusCalls(bus));

    bus.nowMs = trigger + 77u;
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_TRUE(result.phase == JobPhase::FORCE_READ_DATA);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
    TEST_ASSERT_FALSE(dev.hasSample());
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT32(id, result.jobId);
    TEST_ASSERT_TRUE(result.state == JobState::DONE);
    TEST_ASSERT_TRUE(result.status.ok());
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_DATA_START, bus.lastReadReg);
    TEST_ASSERT_EQUAL_UINT32(8u, bus.lastReadLen);
    TEST_ASSERT_EQUAL_UINT32(calls + 3u, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT32(1u, dev.sampleSequence());
    TEST_ASSERT_EQUAL_UINT32(bus.nowMs, dev.sampleTimestampMs());
    TEST_ASSERT_EQUAL_UINT32(bus.nowMs, dev.lastOkMs());
    TEST_ASSERT_TRUE(dev.measurementReady());
  }
}

void test_forced_job_delayed_trigger_grace_is_fixed_even_with_late_polls() {
  struct Case {
    uint32_t armMs;
    uint32_t firstStatusMs;
    bool measuring;
  };
  const Case cases[] = {
      {1040, 1136, true},  // Busy with one ms left, then timeout at 1137.
      {1040, 1138, true},  // No earlier status poll to establish grace.
      {1070, 1170, false}, // Delayed arm, clear on first poll after grace.
  };
  for (const Case& c : cases) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 0x8000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(delayedTriggerConfig(bus)).ok());
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    JobPollResult result = pollWithBudget(dev, bus, 4);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
    TEST_ASSERT_TRUE(result.state == JobState::WAITING);
    TEST_ASSERT_TRUE(result.status.inProgress());
    TEST_ASSERT_FALSE(result.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(0u, result.phaseDeadlineMs);
    // The clock advances after the caller samples the arming timestamp.
    bus.nowMs = c.armMs + 1u;
    result = pollAtWithBudget(dev, bus, c.armMs, 1);
    TEST_ASSERT_EQUAL_UINT8(0u, result.callbacksUsed);
    TEST_ASSERT_TRUE(result.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(c.armMs + 77u, result.phaseDeadlineMs);

    bus.reg[cmd::REG_STATUS] = c.measuring ? cmd::MASK_STATUS_MEASURING : 0;
    bus.nowMs = c.firstStatusMs;
    result = pollWithBudget(dev, bus, 4);
    if (!c.measuring) {
      TEST_ASSERT_TRUE(result.state == JobState::DONE);
      TEST_ASSERT_EQUAL_UINT8(2u, result.callbacksUsed);
      TEST_ASSERT_TRUE(dev.measurementReady());
      continue;
    }
    if (bus.nowMs == 1136) {
      TEST_ASSERT_TRUE(result.state == JobState::WAITING);
      TEST_ASSERT_TRUE(result.phaseDeadlineActive);
      TEST_ASSERT_EQUAL_UINT32(1137u, result.phaseDeadlineMs);
      bus.nowMs = 1137;
      result = pollWithBudget(dev, bus, 4);
    }
    TEST_ASSERT_TRUE(result.status.is(Err::TIMEOUT));
    TEST_ASSERT_TRUE(result.conversionState ==
                     ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
    TEST_ASSERT_FALSE(dev.hasSample());
  }
}

void pollBusyStatusToLimit(BME280::BME280& dev, FakeBus& bus) {
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
  for (uint32_t i = 0; i < 255; ++i) {
    const JobPollResult result = pollWithBudget(dev, bus, 4);
    TEST_ASSERT_TRUE(result.state == JobState::WAITING);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
  }
}

void test_forced_job_status_poll_limit_with_frozen_clock() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);
  bus.nowMs += dev.estimateMeasurementTimeMs();
  pollBusyStatusToLimit(dev, bus);
  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_TRUE(result.state == JobState::FAILED);
  TEST_ASSERT_TRUE(result.status.is(Err::TIMEOUT));
  TEST_ASSERT_TRUE(result.conversionState ==
                   ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR);
  TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
  TEST_ASSERT_FALSE(dev.hasSample());

  // A final clear status at the limit permits the burst. The first job
  // must reconcile the previous timeout, the next starts from known idle.
  const uint32_t bounds[] = {514u, 258u};
  for (uint32_t bound : bounds) {
    const uint32_t calls = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    if (bound == 514u) {
      pollBusyStatusToLimit(dev, bus);
      bus.reg[cmd::REG_STATUS] = 0;
      result = pollWithBudget(dev, bus, 1);
      TEST_ASSERT_TRUE(result.phase == JobPhase::FORCE_TRIGGER);
    }
    triggerAndArmForcedJob(dev, bus);
    bus.nowMs += dev.estimateMeasurementTimeMs();
    pollBusyStatusToLimit(dev, bus);
    bus.reg[cmd::REG_STATUS] = 0;
    result = pollWithBudget(dev, bus, 4);
    TEST_ASSERT_TRUE(result.state == JobState::DONE);
    TEST_ASSERT_EQUAL_UINT32(bound, totalBusCalls(bus) - calls);
  }
}

void test_forced_measurement_job_budget_and_raw_fixed_outputs() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());
  const uint8_t writeLogStart = bus.writeLogLen;

  Status st = dev.startForcedMeasurementJob();
  TEST_ASSERT_TRUE(st.inProgress());
  const uint32_t jobId = dev.jobId();
  TEST_ASSERT_NOT_EQUAL(0u, jobId);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS),
                           dev.lastMeasurementStatus().msg);

  JobPollResult result = pollWithBudget(dev, bus, 0);
  TEST_ASSERT_EQUAL_UINT32(jobId, result.jobId);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_TRIGGER),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_FALSE(result.phaseDeadlineActive);

  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(jobId, result.jobId);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::FORCED_MEASUREMENT),
                          static_cast<uint8_t>(result.kind));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_WAIT_TIME),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_FALSE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(0u, result.phaseDeadlineMs);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CTRL_MEAS, bus.lastWriteReg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Mode::FORCED),
                          bus.reg[cmd::REG_CTRL_MEAS] & cmd::MASK_CTRL_MEAS_MODE);

  const uint32_t callsBeforeDelay = totalBusCalls(bus);
  result = dev.pollJob(bus.nowMs, 1);
  TEST_ASSERT_TRUE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs + dev.estimateMeasurementTimeMs(),
                           result.phaseDeadlineMs);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(0u, result.instructionsUsed);
  TEST_ASSERT_EQUAL_UINT32(callsBeforeDelay, totalBusCalls(bus));

  bus.nowMs += dev.estimateMeasurementTimeMs();
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);

  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_DATA_START, bus.lastReadReg);
  TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(cmd::DATA_LEN),
                           static_cast<uint32_t>(bus.lastReadLen));
  TEST_ASSERT_TRUE(dev.measurementReady());
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  TEST_ASSERT_EQUAL_UINT32(
      0u, countWritesToRegSince(bus, cmd::REG_CTRL_HUM, writeLogStart));
  TEST_ASSERT_EQUAL_UINT32(
      1u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));

  RawSample raw{};
  CompensatedSample comp{};
  st = dev.getRawSample(raw);
  TEST_ASSERT_TRUE(st.ok());
  st = dev.getCompensatedSample(comp);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(comp.pressureValid);
  TEST_ASSERT_EQUAL_UINT32(100653, comp.pressurePa);
}

void test_forced_measurement_job_reports_in_progress_status() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  Status st = dev.startForcedMeasurementJob();
  TEST_ASSERT_TRUE(st.inProgress());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS),
                           dev.lastMeasurementStatus().msg);

  const JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::IN_PROGRESS),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_STRING(toString(Err::IN_PROGRESS),
                           dev.lastMeasurementStatus().msg);
}

void test_forced_measurement_job_success_clears_last_measurement_status() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);
  bus.nowMs += dev.estimateMeasurementTimeMs();
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
}

void test_forced_measurement_job_failure_preserves_last_measurement_status() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);

  bus.nowMs += dev.estimateMeasurementTimeMs();
  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_DATA_START;
  bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -124);
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_DATA),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_EQUAL_INT32(-124, dev.lastMeasurementStatus().detail);
}

void test_forced_measurement_job_measuring_status_does_not_read_raw_same_poll() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);

  bus.nowMs += dev.estimateMeasurementTimeMs();
  bus.measuringStatusReadsRemaining = 1;
  const uint32_t readsBefore = bus.readCalls;
  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(readsBefore + 1u, bus.readCalls);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);

  result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_DATA_START, bus.lastReadReg);
}

void test_forced_measurement_job_status_failure_clears_pending_state() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);

  bus.nowMs += dev.estimateMeasurementTimeMs();
  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -95);
  JobPollResult result = pollWithBudget(dev, bus, 2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(result.status.code));

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(snap.lastMeasurementStatus.code));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(snap.conversionState));

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_RECONCILE_STATUS),
                          static_cast<uint8_t>(dev.jobPhase()));
}

void test_forced_measurement_job_stuck_measuring_times_out_without_raw_read() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.mode = Mode::FORCED;
  cfg.i2cTimeoutMs = 2;
  cfg.conversionReadyTimeoutMs = 10;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  triggerAndArmForcedJob(dev, bus);

  bus.nowMs += dev.estimateMeasurementTimeMs();
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);

  bus.nowMs += cfg.conversionReadyTimeoutMs + 1U;
  result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
  TEST_ASSERT_FALSE(dev.measurementReady());

  SettingsSnapshot snap{};
  TEST_ASSERT_TRUE(dev.getSettings(snap).ok());
  TEST_ASSERT_FALSE(snap.measurementRequested);
  TEST_ASSERT_FALSE(snap.measurementReady);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(snap.lastMeasurementStatus.code));
}

void test_recovery_job_budget_and_full_sequence() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  const uint32_t callsBefore = totalBusCalls(bus);
  Status st = dev.startRecoveryJob();
  TEST_ASSERT_TRUE(st.inProgress());

  uint32_t instructionsTotal = 0;
  JobPollResult result{};
  for (uint8_t poll = 0; poll < 16; ++poll) {
    result = pollWithBudget(dev, bus, 1);
    instructionsTotal += result.instructionsUsed;
    if (result.state == JobState::DONE || result.state == JobState::FAILED) {
      break;
    }
  }

  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_TRUE(result.status.ok());
  TEST_ASSERT_EQUAL_UINT32(10u, instructionsTotal);
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 10u, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::READY),
                          static_cast<uint8_t>(dev.state()));
}

void test_recovery_job_chip_id_mismatch_records_health_failure() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  Calibration priorCalibration{};
  TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
  SampleEnvelope priorSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());

  bus.chipId = 0x61;
  const uint32_t callsBefore = totalBusCalls(bus);
  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_INT32(0x61, result.status.detail);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 1u, totalBusCalls(bus));

  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(snapshot.calibrationState));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(snapshot.configSyncState));
  TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(Err::CHIP_ID_MISMATCH),
      static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
  TEST_ASSERT_EQUAL_INT32(0x61, snapshot.hardwareConfigDirtyError.detail);
  assertCalibrationEqual(priorCalibration, snapshot.calibration);

  Calibration unavailable{};
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(
                              dev.getCalibration(unavailable).code));
  SampleEnvelope retained{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
  assertSampleEnvelopeEqual(priorSample, retained);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
      static_cast<uint8_t>(dev.sampleFreshness()));
  assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
}

void test_recovery_job_nvm_busy_uses_one_status_read_per_poll() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;

  const uint32_t statusReadsBefore = bus.statusReadCalls;
  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 3);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(statusReadsBefore + 1u, bus.statusReadCalls);

  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(statusReadsBefore + 2u, bus.statusReadCalls);
}

void test_recovery_job_nvm_timeout_records_health_failure() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_IM_UPDATE;
  bus.statusReadNowAdvanceMs = 11;

  Status st = dev.startRecoveryJob();
  TEST_ASSERT_TRUE(st.inProgress());

  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_TRUE(dev.hardwareConfigDirty());
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(Err::TIMEOUT),
      static_cast<uint8_t>(dev.hardwareConfigDirtyError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(dev.lastError().code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::DEGRADED),
                          static_cast<uint8_t>(dev.state()));
}

void test_recovery_job_failed_humidity_calibration_keeps_previous_coefficients() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  Calibration before{};
  TEST_ASSERT_TRUE(dev.getCalibration(before).ok());
  putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
  putLe16(bus, cmd::REG_DIG_P1_LSB, 0x5678);
  bus.failReadRegEnabled = true;
  bus.failReadReg = cmd::REG_CALIB_H_START;
  bus.readError = TransportResult::Error(TransportErr::BUS, -94);

  const uint32_t writesBefore = bus.writeCalls;
  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_INT32(-94, result.status.detail);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_H_START, bus.lastReadReg);
  TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);

  Calibration unavailable{};
  const Calibration unavailableBefore = unavailable;
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(
                              dev.getCalibration(unavailable).code));
  assertCalibrationEqual(unavailableBefore, unavailable);

  SettingsSnapshot snapshot{};
  TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(snapshot.calibrationState));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
      static_cast<uint8_t>(snapshot.configSyncState));
  TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(
                              snapshot.hardwareConfigDirtyError.code));
  TEST_ASSERT_EQUAL_INT32(-94, snapshot.hardwareConfigDirtyError.detail);
  assertCalibrationEqual(before, snapshot.calibration);
  TEST_ASSERT_NOT_EQUAL_UINT16(0x4321, snapshot.calibration.digT1);
  TEST_ASSERT_NOT_EQUAL_UINT16(0x5678, snapshot.calibration.digP1);
  assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
}

void test_staged_init_keeps_candidate_calibration_private_until_config_commit() {
  for (uint8_t outcome = 0; outcome < 2; ++outcome) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
    putLe16(bus, cmd::REG_DIG_P1_LSB, 0x5678);
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startInitJob(cfg).inProgress());
    const uint32_t jobId = dev.jobId();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));

    advanceJobPastCalibrationValidation(dev, bus, JobKind::INIT);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(dev.calibrationState()));
    Calibration unpublished{};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                            static_cast<uint8_t>(
                                dev.getCalibration(unpublished).code));

    if (outcome == 0) {
      const uint32_t callsBeforeCancel = totalBusCalls(bus);
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(Err::CANCELLED),
          static_cast<uint8_t>(
              dev.cancelJob(CancelReason::OWNER_REQUEST).code));
      TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
      const JobPollResult terminal = pollWithBudget(dev, bus, 0);
      TEST_ASSERT_EQUAL_UINT32(jobId, terminal.jobId);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::CANCELLED),
                              static_cast<uint8_t>(terminal.state));
    } else {
      const uint32_t writesBefore = bus.writeCalls;
      bus.failWriteOnCall = writesBefore + 1u;
      bus.writeError =
          TransportResult::Error(TransportErr::NACK_ADDRESS, -231);
      const JobPollResult failed = pollWithBudget(dev, bus, 1);
      TEST_ASSERT_EQUAL_UINT32(jobId, failed.jobId);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                              static_cast<uint8_t>(failed.state));
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                              static_cast<uint8_t>(failed.status.code));
      TEST_ASSERT_EQUAL_INT32(-231, failed.status.detail);
      TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    }

    TEST_ASSERT_FALSE(dev.isInitialized());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(dev.calibrationState()));
    TEST_ASSERT_FALSE(dev.hasSample());
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }
}

void test_staged_resync_changed_candidate_failure_keeps_private_bytes_and_stale_sample() {
  for (uint8_t outcome = 0; outcome < 2; ++outcome) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    Calibration priorCalibration{};
    TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
    SampleEnvelope priorSample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::FRESH),
                            static_cast<uint8_t>(dev.sampleFreshness()));

    putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
    putLe16(bus, cmd::REG_DIG_P1_LSB, 0x5678);
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    const uint32_t jobId = dev.jobId();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    advanceJobPastCalibrationValidation(dev, bus, JobKind::RESYNC);

    Calibration duringApply{};
    TEST_ASSERT_TRUE(dev.getCalibration(duringApply).ok());
    assertCalibrationEqual(priorCalibration, duringApply);
    SampleEnvelope duringSample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(duringSample).ok());
    assertSampleEnvelopeEqual(priorSample, duringSample);
    TEST_ASSERT_NOT_EQUAL(static_cast<uint8_t>(SampleFreshness::FRESH),
                          static_cast<uint8_t>(dev.sampleFreshness()));

    if (outcome == 0) {
      const uint32_t callsBeforeCancel = totalBusCalls(bus);
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(Err::CANCELLED),
          static_cast<uint8_t>(
              dev.cancelJob(CancelReason::OWNER_REQUEST).code));
      TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
      const JobPollResult terminal = pollWithBudget(dev, bus, 0);
      TEST_ASSERT_EQUAL_UINT32(jobId, terminal.jobId);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::CANCELLED),
                              static_cast<uint8_t>(terminal.state));
    } else {
      const uint32_t writesBefore = bus.writeCalls;
      bus.failWriteOnCall = writesBefore + 1u;
      bus.writeError =
          TransportResult::Error(TransportErr::NACK_ADDRESS, -232);
      const JobPollResult failed = pollWithBudget(dev, bus, 1);
      TEST_ASSERT_EQUAL_UINT32(jobId, failed.jobId);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                              static_cast<uint8_t>(failed.state));
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_NACK_ADDR),
                              static_cast<uint8_t>(failed.status.code));
      TEST_ASSERT_EQUAL_INT32(-232, failed.status.detail);
      TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);
    }

    Calibration unavailable{};
    const Calibration unavailableBefore = unavailable;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(
                                dev.getCalibration(unavailable).code));
    assertCalibrationEqual(unavailableBefore, unavailable);
    SampleEnvelope retained{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
    assertSampleEnvelopeEqual(priorSample, retained);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
        static_cast<uint8_t>(dev.sampleFreshness()));

    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(snapshot.calibrationState));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
        static_cast<uint8_t>(snapshot.configSyncState));
    TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
    if (outcome == 0) {
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(Err::CANCELLED),
          static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
    } else {
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(Err::I2C_NACK_ADDR),
          static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
      TEST_ASSERT_EQUAL_INT32(-232,
                              snapshot.hardwareConfigDirtyError.detail);
    }
    assertCalibrationEqual(priorCalibration, snapshot.calibration);
    TEST_ASSERT_NOT_EQUAL_UINT16(0x4321, snapshot.calibration.digT1);
    TEST_ASSERT_NOT_EQUAL_UINT16(0x5678, snapshot.calibration.digP1);
    assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
    TEST_ASSERT_EQUAL_UINT32(0u, pollWithBudget(dev, bus, 0).jobId);
  }
}

void test_staged_resync_partial_or_invalid_calibration_evidence_forces_resync() {
  for (uint8_t outcome = 0; outcome < 2; ++outcome) {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);

    Calibration priorCalibration{};
    TEST_ASSERT_TRUE(dev.getCalibration(priorCalibration).ok());
    SampleEnvelope priorSample{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(priorSample).ok());

    if (outcome == 0) {
      putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
      bus.reg[cmd::REG_DIG_H1] = 0xA5;
    } else {
      for (size_t i = 0; i < cmd::REG_CALIB_H_LEN; ++i) {
        bus.reg[static_cast<uint8_t>(cmd::REG_CALIB_H_START +
                                     static_cast<uint8_t>(i))] = 0;
      }
    }

    const uint32_t writesBefore = bus.writeCalls;
    const uint8_t readsBefore = bus.readLogLen;
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    TEST_ASSERT_EQUAL_UINT32(writesBefore, bus.writeCalls);

    JobPollResult result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::APPLY_CTRL_MEAS_SLEEP),
                            static_cast<uint8_t>(result.phase));
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::APPLY_WAIT_AFTER_SLEEP),
                            static_cast<uint8_t>(result.phase));
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::NVM_POLL),
                            static_cast<uint8_t>(result.phase));
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::CALIB_TP),
                            static_cast<uint8_t>(result.phase));
    result = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::CALIB_H),
                            static_cast<uint8_t>(result.phase));
    TEST_ASSERT_EQUAL_UINT8(readsBefore + 4u, bus.readLogLen);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_CHIP_ID, bus.readRegLog[readsBefore]);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS,
                           bus.readRegLog[readsBefore + 1u]);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS,
                           bus.readRegLog[readsBefore + 2u]);
    TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_TP_START,
                           bus.readRegLog[readsBefore + 3u]);

    Calibration during{};
    TEST_ASSERT_TRUE(dev.getCalibration(during).ok());
    assertCalibrationEqual(priorCalibration, during);

    if (outcome == 0) {
      const uint32_t callsBeforeCancel = totalBusCalls(bus);
      TEST_ASSERT_EQUAL_UINT8(
          static_cast<uint8_t>(Err::CANCELLED),
          static_cast<uint8_t>(
              dev.cancelJob(CancelReason::OWNER_REQUEST).code));
      TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
      result = pollWithBudget(dev, bus, 0);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::CANCELLED),
                              static_cast<uint8_t>(result.state));
      TEST_ASSERT_EQUAL_UINT8(readsBefore + 4u, bus.readLogLen);
    } else {
      result = pollWithBudget(dev, bus, 1);
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                              static_cast<uint8_t>(result.state));
      TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                              static_cast<uint8_t>(result.status.code));
      TEST_ASSERT_EQUAL_UINT8(readsBefore + 5u, bus.readLogLen);
      TEST_ASSERT_EQUAL_HEX8(cmd::REG_CALIB_H_START,
                             bus.readRegLog[readsBefore + 4u]);
    }
    TEST_ASSERT_EQUAL_UINT32(writesBefore + 1u, bus.writeCalls);

    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(snapshot.calibrationState));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
        static_cast<uint8_t>(snapshot.configSyncState));
    TEST_ASSERT_TRUE(snapshot.hardwareConfigDirty);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(outcome == 0 ? Err::CANCELLED
                                          : Err::CALIBRATION_INVALID),
        static_cast<uint8_t>(snapshot.hardwareConfigDirtyError.code));
    assertCalibrationEqual(priorCalibration, snapshot.calibration);

    Calibration unavailable{};
    const Calibration unavailableBefore = unavailable;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                            static_cast<uint8_t>(
                                dev.getCalibration(unavailable).code));
    assertCalibrationEqual(unavailableBefore, unavailable);
    SampleEnvelope retained{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(retained).ok());
    assertSampleEnvelopeEqual(priorSample, retained);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
        static_cast<uint8_t>(dev.sampleFreshness()));
    assertMeasurementBlockedByResyncWithoutI2c(dev, bus);
  }
}

void test_recovery_job_error_stops_without_extra_instructions() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  bus.writeErrorRemaining = 1;
  bus.writeError = TransportResult::Error(TransportErr::BUS, -55);
  TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());

  JobPollResult result = pollWithBudget(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(1u, result.instructionsUsed);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_BUS),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_INT32(-55, result.status.detail);
}

void test_enabled_raw_sentinel_is_a_valid_adc_sample() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, cmd::RAW_PRESSURE_SKIPPED,
               cmd::RAW_TEMPERATURE_SKIPPED,
               cmd::RAW_HUMIDITY_SKIPPED);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.measurementReady());
  TEST_ASSERT_TRUE(dev.hasSample());

  CompensatedSample comp{};
  Status st = dev.getCompensatedSample(comp);
  TEST_ASSERT_TRUE(st.ok());
  TEST_ASSERT_TRUE(comp.temperatureValid);
  TEST_ASSERT_TRUE(comp.pressureValid);
  TEST_ASSERT_TRUE(comp.humidityValid);
}

void test_pressure_compensation_divide_by_zero_guard_blocks_sample() {
  FakeBus bus;
  setPressureDenominatorZeroCalibration(bus);
  setRawSample(bus, 415148, 211674, cmd::RAW_HUMIDITY_SKIPPED);
  Config cfg = makeConfig(bus);
  cfg.osrsH = Oversampling::SKIP;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_FALSE(dev.measurementReady());
  TEST_ASSERT_FALSE(dev.hasSample());
}

void test_config_change_invalidates_cached_samples() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.setOversamplingP(Oversampling::SKIP).ok());
  TEST_ASSERT_FALSE(dev.hasSample());

  RawSample raw{};
  Status st = dev.getRawSample(raw);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::MEASUREMENT_NOT_READY),
                          static_cast<uint8_t>(st.code));
}

void test_enabled_raw_sentinel_commits_a_new_sample_envelope() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
  TEST_ASSERT_NOT_EQUAL(0u, before.sampleSequence);
  TEST_ASSERT_NOT_EQUAL(0u, before.configGeneration);

  setRawSample(bus, cmd::RAW_PRESSURE_SKIPPED, 520000, 31000);
  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  TEST_ASSERT_TRUE(dev.hasSample());

  SampleEnvelope after{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
  TEST_ASSERT_TRUE(after.sampleSequence > before.sampleSequence);
  TEST_ASSERT_EQUAL_INT32(cmd::RAW_PRESSURE_SKIPPED,
                          after.rawSample.adcP);
  TEST_ASSERT_TRUE(after.rawSample.pressureValid);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::FRESH),
                          static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_pressure_divide_by_zero_failure_preserves_committed_sample_envelope() {
  FakeBus bus;
  setPressureDenominatorZeroCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  captureForcedSample(dev, bus);
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_TRUE(dev.lastMeasurementStatus().ok());
  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

  setRawSample(bus, 415148, 211674, 30000);
  captureForcedSample(dev, bus);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::COMPENSATION_ERROR),
                          static_cast<uint8_t>(dev.lastMeasurementStatus().code));
  TEST_ASSERT_TRUE(dev.hasSample());

  SampleEnvelope after{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
  assertSampleEnvelopeEqual(before, after);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_ERROR),
                          static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_resync_required_blocks_sync_and_staged_measurement_without_i2c() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                          static_cast<uint8_t>(dev.calibrationState()));

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -141);
  const Status configStatus = dev.setFilter(Filter::X2);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(configStatus.code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
                          static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                          static_cast<uint8_t>(dev.calibrationState()));

  const uint32_t callsBeforeBlockedRequests = totalBusCalls(bus);
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  st = dev.startForcedMeasurementJob();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(callsBeforeBlockedRequests, totalBusCalls(bus));
}

void test_staged_apply_advances_generation_without_freshening_old_sample() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  SampleEnvelope oldSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(oldSample).ok());
  const uint32_t oldGeneration = dev.configGeneration();
  const uint32_t oldSequence = dev.sampleSequence();
  TEST_ASSERT_NOT_EQUAL(0u, oldGeneration);
  TEST_ASSERT_NOT_EQUAL(0u, oldSequence);

  bus.failWriteOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -142);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::I2C_TIMEOUT),
                          static_cast<uint8_t>(dev.setFilter(Filter::X2).code));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
                          static_cast<uint8_t>(dev.configSyncState()));

  TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED),
                          static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_TRUE(dev.configGeneration() > oldGeneration);

  SampleEnvelope afterApply{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(afterApply).ok());
  assertSampleEnvelopeEqual(oldSample, afterApply);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_CHANGE),
                          static_cast<uint8_t>(dev.sampleFreshness()));

  setRawSample(bus, 416000, 520000, 31000);
  captureForcedSample(dev, bus);
  SampleEnvelope newSample{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(newSample).ok());
  TEST_ASSERT_EQUAL_UINT32(dev.configGeneration(), newSample.configGeneration);
  TEST_ASSERT_TRUE(newSample.sampleSequence > oldSequence);
  TEST_ASSERT_NOT_EQUAL(0u, newSample.sampleSequence);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::FRESH),
                          static_cast<uint8_t>(dev.sampleFreshness()));
}

void test_invalidate_device_state_is_zero_i2c_and_recovery_reloads_state() {
  FakeBus bus;
  setBoschSyntheticCalibration(bus);
  setRawSample(bus, 415148, 519888, 30000);
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  captureForcedSample(dev, bus);

  SampleEnvelope before{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
  const uint32_t generationBefore = dev.configGeneration();
  const uint32_t callsBeforeInvalidation = totalBusCalls(bus);
  TEST_ASSERT_TRUE(dev.invalidateDeviceState().ok());
  TEST_ASSERT_EQUAL_UINT32(callsBeforeInvalidation, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
                          static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                          static_cast<uint8_t>(dev.calibrationState()));
  TEST_ASSERT_TRUE(dev.hasSample());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
                          static_cast<uint8_t>(dev.sampleFreshness()));

  SampleEnvelope afterInvalidation{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(afterInvalidation).ok());
  assertSampleEnvelopeEqual(before, afterInvalidation);

  Calibration invalidCalibration{};
  invalidCalibration.digT1 = 0xCAFE;
  invalidCalibration.digT2 = -101;
  invalidCalibration.digT3 = 102;
  invalidCalibration.digP1 = 0xBEEF;
  invalidCalibration.digP2 = -201;
  invalidCalibration.digP3 = 202;
  invalidCalibration.digP4 = -203;
  invalidCalibration.digP5 = 204;
  invalidCalibration.digP6 = -205;
  invalidCalibration.digP7 = 206;
  invalidCalibration.digP8 = -207;
  invalidCalibration.digP9 = 208;
  invalidCalibration.digH1 = 0xA1;
  invalidCalibration.digH2 = -301;
  invalidCalibration.digH3 = 0xA3;
  invalidCalibration.digH4 = -304;
  invalidCalibration.digH5 = 305;
  invalidCalibration.digH6 = -36;
  const Calibration expectedInvalidOutput = invalidCalibration;
  const Status calibrationStatus = dev.getCalibration(invalidCalibration);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(calibrationStatus.code));
  assertCalibrationEqual(expectedInvalidOutput, invalidCalibration);

  const uint32_t callsBeforeBlockedRequests = totalBusCalls(bus);
  Status st = dev.requestMeasurement();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  st = dev.startForcedMeasurementJob();
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::RESYNC_REQUIRED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(callsBeforeBlockedRequests, totalBusCalls(bus));

  putLe16(bus, cmd::REG_DIG_T1_LSB, 0x4321);
  putLe16(bus, cmd::REG_DIG_P1_LSB, 0x5678);
  TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
  const JobPollResult result = pollUntilTerminal(dev, bus, 4);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED),
                          static_cast<uint8_t>(dev.configSyncState()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                          static_cast<uint8_t>(dev.calibrationState()));
  TEST_ASSERT_TRUE(dev.configGeneration() > generationBefore);
  TEST_ASSERT_TRUE(dev.hasSample());

  SampleEnvelope afterRecovery{};
  TEST_ASSERT_TRUE(dev.getSampleEnvelope(afterRecovery).ok());
  assertSampleEnvelopeEqual(before, afterRecovery);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_CHANGE),
                          static_cast<uint8_t>(dev.sampleFreshness()));

  Calibration reloaded{};
  TEST_ASSERT_TRUE(dev.getCalibration(reloaded).ok());
  TEST_ASSERT_EQUAL_HEX16(0x4321, reloaded.digT1);
  TEST_ASSERT_EQUAL_HEX16(0x5678, reloaded.digP1);
}

void test_erased_humidity_calibration_is_rejected_unless_humidity_skipped() {
  const uint8_t erasedValues[] = {0x00, 0xFF};
  for (size_t caseIndex = 0; caseIndex < sizeof(erasedValues); ++caseIndex) {
    FakeBus bus;
    for (size_t i = 0; i < cmd::REG_CALIB_H_LEN; ++i) {
      bus.reg[static_cast<uint8_t>(cmd::REG_CALIB_H_START + static_cast<uint8_t>(i))] =
          erasedValues[caseIndex];
    }
    BME280::BME280 dev;
    const Status st = dev.begin(makeConfig(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                            static_cast<uint8_t>(st.code));
    TEST_ASSERT_FALSE(dev.isInitialized());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(dev.calibrationState()));
  }

  FakeBus skipBus;
  for (size_t i = 0; i < cmd::REG_CALIB_H_LEN; ++i) {
    skipBus.reg[static_cast<uint8_t>(cmd::REG_CALIB_H_START + static_cast<uint8_t>(i))] = 0;
  }
  Config skipConfig = makeConfig(skipBus);
  skipConfig.osrsH = Oversampling::SKIP;
  BME280::BME280 skipDev;
  TEST_ASSERT_TRUE(skipDev.begin(skipConfig).ok());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                          static_cast<uint8_t>(skipDev.calibrationState()));
  const uint32_t callsBeforeEnable = totalBusCalls(skipBus);
  const Status enableStatus = skipDev.setOversamplingH(Oversampling::X1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CALIBRATION_INVALID),
                          static_cast<uint8_t>(enableStatus.code));
  TEST_ASSERT_EQUAL_UINT32(callsBeforeEnable, totalBusCalls(skipBus));
}

void test_cancel_result_is_zero_i2c_exactly_once_and_blocks_until_retrieved() {
  const CancelReason reasons[] = {
      CancelReason::OWNER_REQUEST, CancelReason::DEADLINE_EXPIRED};
  const Err expectedErrors[] = {Err::CANCELLED, Err::DEADLINE_EXPIRED};
  const JobState expectedStates[] = {JobState::CANCELLED, JobState::TIMED_OUT};

  for (size_t i = 0; i < 2; ++i) {
    FakeBus bus;
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    const uint32_t cancelledJobId = dev.jobId();
    TEST_ASSERT_NOT_EQUAL(0u, cancelledJobId);
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));

    const Status cancellation = dev.cancelJob(reasons[i]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedErrors[i]),
                            static_cast<uint8_t>(cancellation.code));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedStates[i]),
                            static_cast<uint8_t>(dev.jobState()));
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED),
                            static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                            static_cast<uint8_t>(dev.calibrationState()));

    assertAllHardwareApisBusy(dev, bus, cfg);
    assertBusyReason(dev.invalidateDeviceState(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startInitJob(cfg),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startForcedMeasurementJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startApplyConfigJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startResyncJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startRecoveryJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    assertBusyReason(dev.startSoftResetJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));

    JobPollResult terminal = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT32(cancelledJobId, terminal.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::APPLY_CONFIG),
                            static_cast<uint8_t>(terminal.kind));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(JobPhase::APPLY_CTRL_MEAS_SLEEP),
                            static_cast<uint8_t>(terminal.phase));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedStates[i]),
                            static_cast<uint8_t>(terminal.state));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedErrors[i]),
                            static_cast<uint8_t>(terminal.status.code));

    const JobPollResult idle = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT32(0u, idle.jobId);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::NONE),
                            static_cast<uint8_t>(idle.kind));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::IDLE),
                            static_cast<uint8_t>(idle.state));
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    TEST_ASSERT_NOT_EQUAL(cancelledJobId, dev.jobId());
  }
}

void test_cancellation_preserves_last_good_state_across_mutating_phases() {
  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());

    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    (void)pollUntilPhase(dev, bus, JobPhase::APPLY_WAIT_AFTER_SLEEP);
    const uint32_t callsBeforeCancel = totalBusCalls(bus);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                dev.cancelJob(CancelReason::OWNER_REQUEST).code));
    TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
                            static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                            static_cast<uint8_t>(dev.calibrationState()));
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(SampleFreshness::STALE_AFTER_CONFIG_DIRTY),
        static_cast<uint8_t>(dev.sampleFreshness()));
    (void)pollWithBudget(dev, bus, 0);
  }

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint8_t writeLogStart = bus.writeLogLen;

    TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
    const JobPollResult afterReset = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::RESYNC_READ_CHIP_ID),
                            static_cast<uint8_t>(afterReset.phase));
    const uint32_t callsBeforeCancel = totalBusCalls(bus);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(Err::DEADLINE_EXPIRED),
        static_cast<uint8_t>(
            dev.cancelJob(CancelReason::DEADLINE_EXPIRED).code));
    TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT32(
        1u, countWritesToRegSince(bus, cmd::REG_RESET, writeLogStart));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::RESYNC_REQUIRED),
                            static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::INVALID),
                            static_cast<uint8_t>(dev.calibrationState()));
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    (void)pollWithBudget(dev, bus, 0);
  }

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    captureForcedSample(dev, bus);
    SampleEnvelope before{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(before).ok());
    const uint8_t writeLogStart = bus.writeLogLen;

    TEST_ASSERT_TRUE(dev.measurementReady());
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    const JobPollResult afterTrigger = pollWithBudget(dev, bus, 1);
    TEST_ASSERT_FALSE(dev.measurementReady());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_WAIT_TIME),
                            static_cast<uint8_t>(afterTrigger.phase));
    TEST_ASSERT_FALSE(afterTrigger.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(0u, afterTrigger.phaseDeadlineMs);
    const uint32_t callsBeforeCancel = totalBusCalls(bus);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::CANCELLED),
                            static_cast<uint8_t>(
                                dev.cancelJob(CancelReason::OWNER_REQUEST).code));
    TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ConfigSyncState::SYNCHRONIZED),
                            static_cast<uint8_t>(dev.configSyncState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CalibrationState::VALID),
                            static_cast<uint8_t>(dev.calibrationState()));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
        static_cast<uint8_t>(dev.conversionState()));
    TEST_ASSERT_EQUAL_UINT32(
        0u, countWritesToRegSince(bus, cmd::REG_CTRL_HUM, writeLogStart));
    TEST_ASSERT_EQUAL_UINT32(
        1u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));
    SampleEnvelope after{};
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    assertBusyReason(dev.startForcedMeasurementJob(),
                     BusyReason::TERMINAL_RESULT_PENDING);
    const JobPollResult cancelled = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_EQUAL_UINT32(afterTrigger.jobId, cancelled.jobId);
    TEST_ASSERT_TRUE(cancelled.status.is(Err::CANCELLED));
    TEST_ASSERT_TRUE(pollWithBudget(dev, bus, 0).state == JobState::IDLE);
    TEST_ASSERT_EQUAL_UINT32(callsBeforeCancel, totalBusCalls(bus));

    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    TEST_ASSERT_TRUE(dev.jobPhase() == JobPhase::FORCE_RECONCILE_STATUS);
    bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
    const JobPollResult busy = pollWithBudget(dev, bus, 4);
    TEST_ASSERT_TRUE(busy.phase == JobPhase::FORCE_RECONCILE_STATUS);
    TEST_ASSERT_EQUAL_UINT8(1u, busy.callbacksUsed);
    TEST_ASSERT_EQUAL_UINT32(
        1u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));
    bus.reg[cmd::REG_STATUS] = 0;
    const JobPollResult retrigger = pollWithBudget(dev, bus, 4);
    TEST_ASSERT_EQUAL_UINT8(2u, retrigger.callbacksUsed);
    TEST_ASSERT_TRUE(retrigger.phase == JobPhase::FORCE_WAIT_TIME);
    TEST_ASSERT_FALSE(retrigger.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(0u, retrigger.phaseDeadlineMs);
    TEST_ASSERT_EQUAL_UINT32(
        2u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));

    const uint32_t callsAfterRetrigger = totalBusCalls(bus);
    const JobPollResult armed = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_TRUE(armed.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(bus.nowMs + dev.estimateMeasurementTimeMs(),
                             armed.phaseDeadlineMs);
    const Status cancelledWhileArmed = dev.cancelJob(CancelReason::OWNER_REQUEST);
    TEST_ASSERT_TRUE(cancelledWhileArmed.is(Err::CANCELLED));
    const JobPollResult terminal = pollWithBudget(dev, bus, 0);
    TEST_ASSERT_TRUE(terminal.status.is(Err::CANCELLED));
    TEST_ASSERT_FALSE(terminal.phaseDeadlineActive);
    TEST_ASSERT_EQUAL_UINT32(0u, terminal.phaseDeadlineMs);
    TEST_ASSERT_TRUE(terminal.conversionState ==
                     ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR);
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(after).ok());
    assertSampleEnvelopeEqual(before, after);
    TEST_ASSERT_EQUAL_UINT32(callsAfterRetrigger, totalBusCalls(bus));
  }
}

void test_resync_never_resets_and_soft_reset_has_exact_payload() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());

  uint8_t writeLogStart = bus.writeLogLen;
  uint32_t callsBefore = totalBusCalls(bus);
  TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
  JobPollResult result = pollUntilTerminal(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::RESYNC),
                          static_cast<uint8_t>(result.kind));
  TEST_ASSERT_EQUAL_UINT32(callsBefore + 10u, totalBusCalls(bus));
  TEST_ASSERT_EQUAL_UINT32(
      0u, countWritesToRegSince(bus, cmd::REG_RESET, writeLogStart));

  writeLogStart = bus.writeLogLen;
  TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
  result = pollUntilTerminal(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::RESYNC),
                          static_cast<uint8_t>(result.kind));
  TEST_ASSERT_EQUAL_UINT32(
      0u, countWritesToRegSince(bus, cmd::REG_RESET, writeLogStart));

  writeLogStart = bus.writeLogLen;
  TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::SOFT_RESET),
                          static_cast<uint8_t>(result.kind));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::RESYNC_READ_CHIP_ID),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_RESET, bus.writeRegLog[writeLogStart]);
  TEST_ASSERT_EQUAL_HEX8(cmd::RESET_VALUE, bus.writeValueLog[writeLogStart]);
  result = pollUntilTerminal(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::DONE),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(
      1u, countWritesToRegSince(bus, cmd::REG_RESET, writeLogStart));
}

void test_ambiguous_trigger_reconciles_before_any_new_trigger() {
  FakeBus bus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
  const uint8_t writeLogStart = bus.writeLogLen;

  bus.failWriteAfterEffectOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -171);
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_INT32(-171, result.status.detail);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(result.conversionState));
  TEST_ASSERT_EQUAL_UINT32(
      1u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));
  TEST_ASSERT_EQUAL_UINT32(
      0u, countWritesToRegSince(bus, cmd::REG_CTRL_HUM, writeLogStart));

  bus.failReadReg = cmd::REG_STATUS;
  bus.failReadRegRemaining = 1;
  bus.readError = TransportResult::Error(TransportErr::BUS, -172);
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_RECONCILE_STATUS),
                          static_cast<uint8_t>(dev.jobPhase()));
  const uint32_t writesBeforeReconcile = bus.writeCalls;
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(writesBeforeReconcile, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(dev.conversionState()));

  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_HEX8(cmd::REG_STATUS, bus.lastReadReg);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_TRIGGER),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_EQUAL_UINT32(writesBeforeReconcile, bus.writeCalls);
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_WAIT_TIME),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_EQUAL_UINT32(writesBeforeReconcile + 1u, bus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(
      2u, countWritesToRegSince(bus, cmd::REG_CTRL_MEAS, writeLogStart));
  TEST_ASSERT_EQUAL_UINT32(
      0u, countWritesToRegSince(bus, cmd::REG_CTRL_HUM, writeLogStart));
}

void test_staged_ambiguous_high_osr_reconcile_uses_full_readiness_budget() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.osrsT = Oversampling::X16;
  cfg.osrsP = Oversampling::X16;
  cfg.osrsH = Oversampling::X16;
  cfg.conversionReadyTimeoutMs = 7;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.failWriteAfterEffectOnCall = bus.writeCalls + 1u;
  bus.writeError = TransportResult::Error(TransportErr::TIMEOUT, -175);
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ConversionState::UNKNOWN_AFTER_TRIGGER_ERROR),
      static_cast<uint8_t>(dev.conversionState()));

  bus.nowMs = 0xFFFFFFF0u;
  bus.measuringStatusReadsRemaining = 1;
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobPhase::FORCE_RECONCILE_STATUS),
                          static_cast<uint8_t>(result.phase));
  TEST_ASSERT_TRUE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(
      bus.nowMs + dev.estimateMeasurementTimeMs() +
          cfg.conversionReadyTimeoutMs,
      result.phaseDeadlineMs);
}

void test_forced_job_wrap_and_conversion_timeout_are_independent() {
  FakeBus bus;
  BME280::BME280 dev;
  Config cfg = makeConfig(bus);
  cfg.i2cTimeoutMs = 3;
  cfg.conversionReadyTimeoutMs = 7;
  TEST_ASSERT_TRUE(dev.begin(cfg).ok());

  bus.nowMs = 0xFFFFFFF8u;
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
  JobPollResult result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_FALSE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(0u, result.phaseDeadlineMs);
  result = pollWithBudget(dev, bus, 0);
  TEST_ASSERT_TRUE(result.state == JobState::WAITING);
  TEST_ASSERT_TRUE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs + dev.estimateMeasurementTimeMs(),
                           result.phaseDeadlineMs);
  TEST_ASSERT_EQUAL_UINT32(cfg.i2cTimeoutMs, bus.lastWriteTimeoutMs);

  bus.reg[cmd::REG_STATUS] = cmd::MASK_STATUS_MEASURING;
  bus.nowMs = result.phaseDeadlineMs;
  result = pollWithBudget(dev, bus, 0);
  TEST_ASSERT_EQUAL_UINT8(0u, result.callbacksUsed);
  TEST_ASSERT_TRUE(result.phase == JobPhase::FORCE_READ_STATUS);
  TEST_ASSERT_TRUE(result.phaseDeadlineActive);
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs + cfg.conversionReadyTimeoutMs,
                           result.phaseDeadlineMs);
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT32(bus.nowMs + cfg.conversionReadyTimeoutMs,
                           result.phaseDeadlineMs);
  const uint32_t readyDeadline = result.phaseDeadlineMs;

  bus.nowMs = readyDeadline - 1u;
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::WAITING),
                          static_cast<uint8_t>(result.state));
  bus.nowMs = readyDeadline;
  result = pollWithBudget(dev, bus, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                          static_cast<uint8_t>(result.state));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::TIMEOUT),
                          static_cast<uint8_t>(result.status.code));
  TEST_ASSERT_EQUAL_UINT32(cfg.i2cTimeoutMs, bus.lastReadTimeoutMs);
}

void test_poll_and_tick_use_explicit_health_timestamp_context() {
  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.nowMs = 9000u;
    TEST_ASSERT_TRUE(dev.startResyncJob().inProgress());
    JobPollResult result = pollAtWithBudget(dev, bus, 0u, 1);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);
    TEST_ASSERT_TRUE(dev.lastOkTimeValid());
    TEST_ASSERT_EQUAL_UINT32(0u, dev.lastOkMs());

    result = pollAtWithBudget(dev, bus, 0u, 1);
    TEST_ASSERT_EQUAL_UINT8(1u, result.callbacksUsed);

    bus.failReadReg = cmd::REG_STATUS;
    bus.failReadRegRemaining = 1;
    bus.readError = TransportResult::Error(TransportErr::TIMEOUT, -173);
    result = pollAtWithBudget(dev, bus, 1234u, 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::FAILED),
                            static_cast<uint8_t>(result.state));
    TEST_ASSERT_TRUE(dev.lastErrorTimeValid());
    TEST_ASSERT_EQUAL_UINT32(1234u, dev.lastErrorMs());
    TEST_ASSERT_EQUAL_UINT32(9000u, bus.nowMs);
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    TEST_ASSERT_TRUE(dev.begin(makeConfig(bus)).ok());
    bus.nowMs = 0u;
    TEST_ASSERT_TRUE(dev.requestMeasurement().inProgress());
    const uint32_t tickNow = dev.estimateMeasurementTimeMs();
    bus.nowMs = 9000u;
    bus.failReadRegEnabled = true;
    bus.failReadReg = cmd::REG_DATA_START;
    bus.readError = TransportResult::Error(TransportErr::NACK_DATA, -174);
    dev.tick(tickNow);
    TEST_ASSERT_TRUE(dev.lastOkTimeValid());
    TEST_ASSERT_TRUE(dev.lastErrorTimeValid());
    TEST_ASSERT_EQUAL_UINT32(tickNow, dev.lastOkMs());
    TEST_ASSERT_EQUAL_UINT32(tickNow, dev.lastErrorMs());
    TEST_ASSERT_EQUAL_UINT32(9000u, bus.nowMs);
    SettingsSnapshot snapshot{};
    TEST_ASSERT_TRUE(dev.getSettings(snapshot).ok());
    TEST_ASSERT_TRUE(snapshot.lastOkTimeValid);
    TEST_ASSERT_TRUE(snapshot.lastErrorTimeValid);
  }
}

void test_staged_jobs_exclusively_own_hardware_operations() {
  {
    FakeBus bus;
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startInitJob(cfg).inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::INIT),
                            static_cast<uint8_t>(dev.jobKind()));
    assertRepresentativeHardwareApisBusy(dev, bus, cfg);
    SettingsSnapshot settings{};
    TEST_ASSERT_TRUE(dev.getSettings(settings).ok());
    TEST_ASSERT_FALSE(settings.initialized);
    TEST_ASSERT_TRUE(dev.estimateMeasurementTimeMs() > 0u);
    dev.end();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  }

  {
    FakeBus bus;
    setBoschSyntheticCalibration(bus);
    setRawSample(bus, 415148, 519888, 30000);
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    captureForcedSample(dev, bus);

    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::FORCED_MEASUREMENT),
                            static_cast<uint8_t>(dev.jobKind()));
    assertAllHardwareApisBusy(dev, bus, cfg);

    SettingsSnapshot settings{};
    Calibration calibration{};
    RawSample raw{};
    CompensatedSample compensated{};
    SampleEnvelope envelope{};
    Mode mode = Mode::SLEEP;
    Oversampling osrs = Oversampling::SKIP;
    Filter filter = Filter::X16;
    Standby standby = Standby::MS_1000;
    TEST_ASSERT_TRUE(dev.getSettings(settings).ok());
    TEST_ASSERT_TRUE(dev.getCalibration(calibration).ok());
    TEST_ASSERT_TRUE(dev.getRawSample(raw).ok());
    TEST_ASSERT_TRUE(dev.getCompensatedSample(compensated).ok());
    TEST_ASSERT_TRUE(dev.getSampleEnvelope(envelope).ok());
    TEST_ASSERT_TRUE(dev.getMode(mode).ok());
    TEST_ASSERT_TRUE(dev.getOversamplingT(osrs).ok());
    TEST_ASSERT_TRUE(dev.getOversamplingP(osrs).ok());
    TEST_ASSERT_TRUE(dev.getOversamplingH(osrs).ok());
    TEST_ASSERT_TRUE(dev.getFilter(filter).ok());
    TEST_ASSERT_TRUE(dev.getStandby(standby).ok());
    TEST_ASSERT_TRUE(dev.estimateMeasurementTimeMs() > 0u);
    TEST_ASSERT_TRUE(dev.getStandbyTimeMs() > 0u);
    TEST_ASSERT_TRUE(dev.estimateNormalCycleMs() > 0u);
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::RUNNING),
                            static_cast<uint8_t>(dev.jobState()));
    dev.end();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startApplyConfigJob().inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::APPLY_CONFIG),
                            static_cast<uint8_t>(dev.jobKind()));
    assertRepresentativeHardwareApisBusy(dev, bus, cfg);
    dev.end();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startRecoveryJob().inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::RESYNC),
                            static_cast<uint8_t>(dev.jobKind()));
    assertRepresentativeHardwareApisBusy(dev, bus, cfg);
    dev.end();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  }

  {
    FakeBus bus;
    BME280::BME280 dev;
    const Config cfg = makeConfig(bus);
    TEST_ASSERT_TRUE(dev.begin(cfg).ok());
    const uint32_t callsBeforeStart = totalBusCalls(bus);
    TEST_ASSERT_TRUE(dev.startSoftResetJob().inProgress());
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::SOFT_RESET),
                            static_cast<uint8_t>(dev.jobKind()));
    assertRepresentativeHardwareApisBusy(dev, bus, cfg);
    dev.end();
    TEST_ASSERT_EQUAL_UINT32(callsBeforeStart, totalBusCalls(bus));
  }
}

void test_end_is_zero_i2c_idempotent_and_rebinds_transport() {
  FakeBus firstBus;
  BME280::BME280 dev;
  TEST_ASSERT_TRUE(dev.begin(makeConfig(firstBus)).ok());
  TEST_ASSERT_TRUE(dev.startForcedMeasurementJob().inProgress());

  const uint32_t firstWritesBeforeEnd = firstBus.writeCalls;
  const uint32_t firstReadsBeforeEnd = firstBus.readCalls;

  dev.end();
  TEST_ASSERT_EQUAL_UINT32(firstWritesBeforeEnd, firstBus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);
  TEST_ASSERT_FALSE(dev.isInitialized());
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DriverState::UNINIT),
                          static_cast<uint8_t>(dev.state()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobKind::NONE),
                          static_cast<uint8_t>(dev.jobKind()));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(JobState::IDLE),
                          static_cast<uint8_t>(dev.jobState()));
  TEST_ASSERT_TRUE(dev.getConfig().i2cWrite == nullptr);
  TEST_ASSERT_TRUE(dev.getConfig().i2cWriteRead == nullptr);
  TEST_ASSERT_TRUE(dev.getConfig().i2cUser == nullptr);
  TEST_ASSERT_TRUE(dev.getConfig().nowMs == nullptr);
  TEST_ASSERT_TRUE(dev.getConfig().timeUser == nullptr);

  dev.end();
  TEST_ASSERT_EQUAL_UINT32(firstWritesBeforeEnd, firstBus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);

  uint8_t value = 0;
  Status st = dev.readRegister(cmd::REG_CHIP_ID, value);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);

  st = dev.writeRegister(cmd::REG_CTRL_MEAS, 0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(firstWritesBeforeEnd, firstBus.writeCalls);

  st = dev.readRegisters(cmd::REG_CHIP_ID, &value, 1);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Err::NOT_INITIALIZED),
                          static_cast<uint8_t>(st.code));
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);

  FakeBus secondBus;
  secondBus.deviceAddress = 0x77;
  Config secondConfig = makeConfig(secondBus);
  secondConfig.i2cAddress = 0x77;
  TEST_ASSERT_TRUE(dev.begin(secondConfig).ok());
  TEST_ASSERT_TRUE(dev.isInitialized());
  TEST_ASSERT_TRUE(totalBusCalls(secondBus) > 0u);
  TEST_ASSERT_EQUAL_UINT32(firstWritesBeforeEnd, firstBus.writeCalls);
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);

  const uint32_t secondReadsBefore = secondBus.readCalls;
  TEST_ASSERT_TRUE(dev.readRegister(cmd::REG_CHIP_ID, value).ok());
  TEST_ASSERT_EQUAL_HEX8(cmd::CHIP_ID_BME280, value);
  TEST_ASSERT_EQUAL_UINT32(secondReadsBefore + 1u, secondBus.readCalls);
  TEST_ASSERT_EQUAL_UINT32(firstReadsBeforeEnd, firstBus.readCalls);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_example_bus_clear_releases_lines_and_bounds_stuck_clock);
  RUN_TEST(test_status_ok);
  RUN_TEST(test_status_error);
  RUN_TEST(test_status_in_progress);
  RUN_TEST(test_transport_result_contract_is_terminal_only);
  RUN_TEST(test_status_copy_assignment_and_persistent_fields_use_canonical_messages);
  RUN_TEST(test_successful_transport_callbacks_report_exact_counts_once);
  RUN_TEST(test_short_ok_counts_map_to_short_transfer_without_retry);
  RUN_TEST(test_every_transport_error_maps_detail_and_nack_remap_is_presence_only);
  RUN_TEST(test_mutating_short_transfer_marks_dirty_or_trigger_ambiguous);
  RUN_TEST(test_partial_raw_read_preserves_committed_sample);
  RUN_TEST(test_sensor_settings_defaults_and_exhaustive_validation_are_pure);
  RUN_TEST(test_pure_measurement_time_helpers_match_bosch_boundaries);
  RUN_TEST(test_checked_fixed_point_unit_conversions_preserve_output_on_overflow);
  RUN_TEST(test_chip_id_helper_is_exhaustive);
  RUN_TEST(test_all_enum_to_string_overloads_cover_values_and_invalid_fallbacks);
  RUN_TEST(test_busy_statuses_use_typed_nonzero_reasons);
  RUN_TEST(test_config_defaults);
  RUN_TEST(test_driver_is_not_copyable_or_movable);
  RUN_TEST(test_get_settings_snapshot);
  RUN_TEST(test_begin_rejects_missing_callbacks);
  RUN_TEST(test_begin_rejects_zero_nvm_timeout);
  RUN_TEST(test_begin_rejects_oversized_nvm_timeout_without_i2c);
  RUN_TEST(test_begin_rejects_invalid_conversion_timeout_without_i2c);
  RUN_TEST(test_conversion_ready_timeout_respects_wrap_safe_interval_boundaries);
  RUN_TEST(test_begin_rejects_invalid_i2c_timeout_without_i2c);
  RUN_TEST(test_begin_rejects_invalid_oversampling_combination);
  RUN_TEST(test_high_bit_enum_values_are_rejected_without_i2c);
  RUN_TEST(test_invalid_begin_after_success_resets_default_runtime);
  RUN_TEST(test_begin_normalizes_offline_threshold_on_stored_copy);
  RUN_TEST(test_begin_success_sets_ready_without_health_counts);
  RUN_TEST(test_begin_passes_configured_i2c_timeout_to_transport);
  RUN_TEST(test_begin_starts_new_health_session_and_resets_counters);
  RUN_TEST(test_begin_returns_busy_when_nvm_update_in_progress_without_calibration_read);
  RUN_TEST(test_begin_queues_sleep_then_reports_busy_when_measuring_persists);
  RUN_TEST(test_begin_nvm_timeout_uses_wrap_safe_deadline_without_tight_poll_loop);
  RUN_TEST(test_begin_rejects_invalid_temperature_calibration);
  RUN_TEST(test_begin_rejects_invalid_pressure_calibration);
  RUN_TEST(test_begin_forced_mode_keeps_hardware_sleep_until_requested);
  RUN_TEST(test_init_and_resync_quiesce_normal_mode_before_calibration_reads);
  RUN_TEST(test_ignored_sleep_blocks_calibration_and_config_until_caller_retries);
  RUN_TEST(test_init_job_budget_one_instruction_per_poll);
  RUN_TEST(test_init_job_nvm_busy_reads_status_one_poll_at_a_time);
  RUN_TEST(test_init_job_stuck_nvm_no_spin_when_time_static);
  RUN_TEST(test_apply_config_job_queues_sleep_then_waits_for_not_measuring);
  RUN_TEST(test_apply_config_job_checks_not_measuring_after_sleep_write);
  RUN_TEST(test_staged_cancel_replaces_same_job_provisional_busy_evidence);
  RUN_TEST(test_staged_successful_path_callback_caps_include_settings_readback);
  RUN_TEST(test_apply_settings_job_validation_and_start_are_zero_callback);
  RUN_TEST(test_apply_settings_job_applies_order_and_advances_generation_once);
  RUN_TEST(test_apply_settings_cancel_and_failure_before_write_restore_prior_state);
  RUN_TEST(test_apply_settings_cancel_after_each_exposed_write_keeps_desired_dirty);
  RUN_TEST(test_apply_settings_failure_at_each_write_keeps_desired_dirty);
  RUN_TEST(test_resync_job_replaces_pending_capture);
  RUN_TEST(test_recovery_alias_replaces_pending_capture);
  RUN_TEST(test_soft_reset_job_replaces_pending_capture);
  RUN_TEST(test_apply_config_job_replaces_pending_capture);
  RUN_TEST(test_apply_settings_job_replaces_pending_capture);
  RUN_TEST(test_init_job_replaces_pending_capture);
  RUN_TEST(test_setters_and_recover_replace_pending_capture);
  RUN_TEST(test_reset_attempt_replaces_pending_capture);
  RUN_TEST(test_reinitialization_replaces_pending_capture);
  RUN_TEST(test_first_transfer_nack_preserves_pending_capture);
  RUN_TEST(test_rejected_jobs_preserve_pending_capture);
  RUN_TEST(test_uncertain_device_cancels_pending_capture);
  RUN_TEST(test_refused_measurement_starts_replace_cancellation);
  RUN_TEST(test_end_preserves_one_fault_for_pending_capture);
  RUN_TEST(test_late_owner_sees_cancellation_until_the_next_capture);
  RUN_TEST(test_cancelled_forced_job_status_survives_teardown);
  RUN_TEST(test_without_pending_capture_apply_setter_and_rebind_keep_prior_behavior);
  RUN_TEST(test_resync_and_reset_without_pending_capture_preserve_sample_status);
  RUN_TEST(test_apply_jobs_cancel_pending_sync_measurement_before_generation_change);
  RUN_TEST(test_setter_dirty_transition_immediately_clears_pending_measurement);
  RUN_TEST(test_init_job_success_clears_existing_dirty_state);
  RUN_TEST(test_recovery_job_success_clears_existing_dirty_state);
  RUN_TEST(test_soft_reset_job_failure_after_reset_marks_dirty);
  RUN_TEST(test_missing_now_ms_fallback_is_framework_neutral);
  RUN_TEST(test_begin_without_now_ms_uses_framework_neutral_fallback);
  RUN_TEST(test_request_measurement_requires_now_ms_hook);
  RUN_TEST(test_probe_transport_fault_is_preserved_and_does_not_update_health);
  RUN_TEST(test_probe_address_nack_maps_to_device_not_found_without_health_update);
  RUN_TEST(test_probe_address_nack_maps_to_device_not_found);
  RUN_TEST(test_probe_preserves_non_address_transport_errors_without_health_update);
  RUN_TEST(test_probe_chip_id_mismatch_does_not_update_health);
  RUN_TEST(test_begin_accepts_both_supported_addresses_and_rejects_wrong_address);
  RUN_TEST(test_begin_rejects_wrong_chip_id);
  RUN_TEST(test_begin_address_nack_maps_to_device_not_found);
  RUN_TEST(test_begin_address_nack_after_chip_id_maps_to_device_not_found);
  RUN_TEST(test_begin_preserves_timeout_transport_error);
  RUN_TEST(test_begin_preserves_chip_id_bus_and_data_errors);
  RUN_TEST(test_recover_failure_updates_health_once);
  RUN_TEST(test_recover_success_returns_ready);
  RUN_TEST(test_recover_chip_id_mismatch_updates_health);
  RUN_TEST(test_recover_preserves_transport_error_code);
  RUN_TEST(test_set_oversampling_rejects_invalid_compensation_combo_without_write);
  RUN_TEST(test_humidity_oversampling_writes_ctrl_hum_then_ctrl_meas);
  RUN_TEST(test_humidity_latch_address_nack_after_ctrl_hum_marks_resync_required);
  RUN_TEST(test_config_change_in_normal_mode_sleeps_writes_config_and_restores);
  RUN_TEST(test_config_write_queues_sleep_then_busy_marks_dirty);
  RUN_TEST(test_config_write_measuring_after_sleep_marks_dirty_without_config_write);
  RUN_TEST(test_config_write_timeout_marks_dirty);
  RUN_TEST(test_config_write_data_nack_marks_dirty_without_restore);
  RUN_TEST(test_humidity_quiesce_write_failure_marks_dirty_and_preserves_error);
  RUN_TEST(test_humidity_ctrl_hum_write_failure_marks_dirty_and_preserves_error);
  RUN_TEST(test_staged_apply_wait_after_sleep_times_out_on_poll_cap);
  RUN_TEST(test_staged_apply_wait_after_sleep_times_out_on_deadline);
  RUN_TEST(test_recover_apply_config_first_write_failure_marks_dirty);
  RUN_TEST(test_measurement_time_estimate_uses_oversampling_formula);
  RUN_TEST(test_config_readback_failure_marks_hardware_dirty);
  RUN_TEST(test_synchronous_settings_readback_mismatch_preserves_cache_and_details);
  RUN_TEST(test_settings_readback_ignores_status_and_reserved_bits);
  RUN_TEST(test_staged_apply_verification_is_one_callback_and_keeps_desired_dirty);
  RUN_TEST(test_dirty_state_clears_after_successful_recover_resync);
  RUN_TEST(test_diagnostic_config_write_marks_dirty_after_success_and_recover_clears);
  RUN_TEST(test_diagnostic_config_write_preserves_stale_envelope_but_clears_ready);
  RUN_TEST(test_multi_register_writes_use_exact_pairs_and_reject_malformed_ranges);
  RUN_TEST(test_diagnostic_non_config_write_does_not_mark_dirty);
  RUN_TEST(test_diagnostic_config_write_failure_preserves_error_and_marks_dirty);
  RUN_TEST(test_diagnostic_config_write_address_nack_does_not_mark_dirty);
  RUN_TEST(test_recover_preserves_cached_sample_until_successful_resync_then_invalidates);
  RUN_TEST(test_resync_job_failure_preserves_cached_sample_until_successful_resync);
  RUN_TEST(test_invalid_begin_does_not_clear_existing_dirty_state);
  RUN_TEST(test_apply_config_partial_failure_marks_dirty_and_preserves_error);
  RUN_TEST(test_soft_reset_write_timeout_marks_dirty_and_preserves_error);
  RUN_TEST(test_soft_reset_write_address_nack_preserves_error_without_dirty_state);
  RUN_TEST(test_soft_reset_nvm_im_update_busy_marks_dirty_and_health_failure);
  RUN_TEST(test_begin_nvm_transport_error_preserved);
  RUN_TEST(test_begin_calibration_read_failure_preserves_transport_error);
  RUN_TEST(test_begin_apply_config_failure_marks_dirty_and_stays_uninitialized);
  RUN_TEST(test_soft_reset_nvm_transport_error_preserved_and_marks_dirty);
  RUN_TEST(test_soft_reset_nvm_status_transport_error_preserves_detail);
  RUN_TEST(test_soft_reset_calibration_read_failure_marks_dirty);
  RUN_TEST(test_soft_reset_invalid_calibration_marks_dirty_and_records_health_failure);
  RUN_TEST(test_soft_reset_apply_config_failure_marks_dirty_and_preserves_error);
  RUN_TEST(test_soft_reset_success_reloads_calibration_and_clears_dirty);
  RUN_TEST(test_soft_reset_reapplies_control_registers_the_device_cleared);
  RUN_TEST(test_staged_soft_reset_reapplies_control_registers_and_verifies);
  RUN_TEST(test_soft_reset_success_invalidates_cached_samples);
  RUN_TEST(test_recover_returns_busy_when_nvm_update_in_progress_without_calibration_read);
  RUN_TEST(test_recover_nvm_transport_error_updates_health_and_preserves_error);
  RUN_TEST(test_recover_invalid_calibration_records_health_failure);
  RUN_TEST(test_recover_changed_tp_then_h_failure_invalidates_calibration);
  RUN_TEST(test_recover_changed_candidate_apply_failure_stays_private);
  RUN_TEST(test_set_mode_forced_does_not_trigger_conversion);
  RUN_TEST(test_example_transport_reports_setup_failures_and_allows_retry);
  RUN_TEST(test_example_transport_applies_read_timeout_to_supplied_bus);
  RUN_TEST(test_example_transport_maps_wire_errors_and_applies_callback_timeout);
  RUN_TEST(test_example_transport_validates_params_and_handles_write_read);
  RUN_TEST(test_example_transport_honors_wire_128_byte_capacity_boundary);
  RUN_TEST(test_example_transport_counters_saturate_without_wrapping);
  RUN_TEST(test_recover_reaches_offline_when_threshold_is_one);
  RUN_TEST(test_offline_history_does_not_block_public_register_read);
  RUN_TEST(test_offline_history_does_not_block_typed_config_setters);
  RUN_TEST(test_probe_works_while_offline_without_clearing_latch);
  RUN_TEST(test_successful_recover_from_offline_clears_latch_and_allows_i2c);
  RUN_TEST(test_failed_recover_from_offline_reports_current_health_observation);
  RUN_TEST(test_recovery_job_from_offline_clears_latch_and_allows_i2c);
  RUN_TEST(test_recovery_job_from_offline_failure_reasserts_offline_latch);
  RUN_TEST(test_recovery_job_from_offline_updates_health_before_job_completion);
  RUN_TEST(test_offline_history_does_not_block_staged_measurement_job);
  RUN_TEST(test_forced_measurement_timing_wraparound_reaches_ready);
  RUN_TEST(test_sample_freshness_none_before_capture);
  RUN_TEST(test_sample_freshness_fresh_after_successful_capture);
  RUN_TEST(test_sample_freshness_stale_after_failed_refresh);
  RUN_TEST(test_sample_freshness_stale_when_hardware_config_dirty);
  RUN_TEST(test_sample_fresh_uses_wrap_safe_age_check);
  RUN_TEST(test_normal_mode_request_waits_for_fresh_cycle);
  RUN_TEST(test_normal_mode_reads_completed_sample_during_next_conversion);
  RUN_TEST(test_normal_mode_burst_error_preserves_sample_and_ends_request);
  RUN_TEST(test_normal_freshness_budget_covers_every_standby_tolerance);
  RUN_TEST(test_high_osr_normal_freshness_deadline_is_wrap_safe);
  RUN_TEST(test_forced_measurement_request_while_busy_tracks_completion);
  RUN_TEST(test_ambiguous_high_osr_forced_request_reserves_full_wrap_safe_conversion);
  RUN_TEST(test_tick_raw_read_failure_records_measurement_status);
  RUN_TEST(test_tick_status_and_compensation_failures_are_terminal_until_new_request);
  RUN_TEST(test_tick_stuck_measuring_times_out_without_raw_read);
  RUN_TEST(test_set_mode_sleep_cancels_pending_measurement_request);
  RUN_TEST(test_raw_and_compensated_samples_remain_available_after_measurement_read);
  RUN_TEST(test_forced_measurement_job_budget_and_raw_fixed_outputs);
  RUN_TEST(test_forced_job_allows_full_conversion_after_delayed_trigger);
  RUN_TEST(test_forced_job_delayed_trigger_grace_is_fixed_even_with_late_polls);
  RUN_TEST(test_forced_job_status_poll_limit_with_frozen_clock);
  RUN_TEST(test_forced_measurement_job_reports_in_progress_status);
  RUN_TEST(test_forced_measurement_job_success_clears_last_measurement_status);
  RUN_TEST(test_forced_measurement_job_failure_preserves_last_measurement_status);
  RUN_TEST(test_forced_measurement_job_measuring_status_does_not_read_raw_same_poll);
  RUN_TEST(test_forced_measurement_job_status_failure_clears_pending_state);
  RUN_TEST(test_forced_measurement_job_stuck_measuring_times_out_without_raw_read);
  RUN_TEST(test_recovery_job_budget_and_full_sequence);
  RUN_TEST(test_recovery_job_chip_id_mismatch_records_health_failure);
  RUN_TEST(test_recovery_job_nvm_busy_uses_one_status_read_per_poll);
  RUN_TEST(test_recovery_job_nvm_timeout_records_health_failure);
  RUN_TEST(test_recovery_job_failed_humidity_calibration_keeps_previous_coefficients);
  RUN_TEST(test_staged_init_keeps_candidate_calibration_private_until_config_commit);
  RUN_TEST(test_staged_resync_changed_candidate_failure_keeps_private_bytes_and_stale_sample);
  RUN_TEST(test_staged_resync_partial_or_invalid_calibration_evidence_forces_resync);
  RUN_TEST(test_recovery_job_error_stops_without_extra_instructions);
  RUN_TEST(test_calibration_parses_bosch_synthetic_coefficients);
  RUN_TEST(test_calibration_parses_signed_boundaries_and_humidity_nibbles);
  RUN_TEST(test_invalid_pressure_calibration_is_rejected);
  RUN_TEST(test_read_calibration_raw_uses_register_bytes_and_preserves_error);
  RUN_TEST(test_raw_burst_reconstructs_20_and_16_bit_samples);
  RUN_TEST(test_compensation_matches_datasheet_derived_synthetic_vector);
  RUN_TEST(test_checked_humidity_overflow_preserves_last_good_sample_envelope);
  RUN_TEST(test_humidity_compensation_clamps_low_and_high);
  RUN_TEST(test_skipped_sentinels_are_explicit_validity_flags);
  RUN_TEST(test_enabled_raw_sentinel_is_a_valid_adc_sample);
  RUN_TEST(test_pressure_compensation_divide_by_zero_guard_blocks_sample);
  RUN_TEST(test_config_change_invalidates_cached_samples);
  RUN_TEST(test_enabled_raw_sentinel_commits_a_new_sample_envelope);
  RUN_TEST(test_pressure_divide_by_zero_failure_preserves_committed_sample_envelope);
  RUN_TEST(test_resync_required_blocks_sync_and_staged_measurement_without_i2c);
  RUN_TEST(test_staged_apply_advances_generation_without_freshening_old_sample);
  RUN_TEST(test_invalidate_device_state_is_zero_i2c_and_recovery_reloads_state);
  RUN_TEST(test_erased_humidity_calibration_is_rejected_unless_humidity_skipped);
  RUN_TEST(test_cancel_result_is_zero_i2c_exactly_once_and_blocks_until_retrieved);
  RUN_TEST(test_cancellation_preserves_last_good_state_across_mutating_phases);
  RUN_TEST(test_resync_never_resets_and_soft_reset_has_exact_payload);
  RUN_TEST(test_ambiguous_trigger_reconciles_before_any_new_trigger);
  RUN_TEST(test_staged_ambiguous_high_osr_reconcile_uses_full_readiness_budget);
  RUN_TEST(test_forced_job_wrap_and_conversion_timeout_are_independent);
  RUN_TEST(test_poll_and_tick_use_explicit_health_timestamp_context);
  RUN_TEST(test_staged_jobs_exclusively_own_hardware_operations);
  RUN_TEST(test_end_is_zero_i2c_idempotent_and_rebinds_transport);
  return UNITY_END();
}
