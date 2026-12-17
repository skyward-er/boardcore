/* Copyright (c) 2023 Skyward Experimental Rocketry
 * Author: Aleandro Pagani
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "FDC2214RGHR.h"

#include <drivers/timer/TimestampTimer.h>
#include <miosix.h>

#include <iostream>

namespace Boardcore
{

FDC2214RGHR::FDC2214RGHR(I2C& i2c, I2CDriver::I2CSlaveConfig i2cConfig,
                         const std::array<ChannelConfig, 4>& channelConfig,
                         bool enableAutocalibration)
    : bus(i2c), slaveConfig(i2cConfig), channelConfig(channelConfig),
      enableAutocalibration(enableAutocalibration) {};

bool FDC2214RGHR::selfTest() { return true; }

bool FDC2214RGHR::reset()
{
    // Reset the sensor by writing the RESET_VAL (0x8000) value
    if (!bus.writeRegister16(slaveConfig, RESET_DEV, RESET_VAL))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    return true;
}

bool FDC2214RGHR::calibrate(int channel)
{
    constexpr int MAX_ERRORS = 2;

    constexpr int CALIBRATION_READS = 5;
    // Error flags in the DATA_CHx MSB registers
    constexpr uint16_t ERR_WD = 0b1 << 13;  // Watchdog timeout
    constexpr uint16_t ERR_AW = 0b1 << 12;  // Amplitude warning (high or low)
    uint16_t watchdogErrors   = 0;
    uint16_t amplitudeErrors  = 0;

    // Read STATUS register to remove latch
    getStatus();

    // Perform 3 reads to eliminate initial noise
    for (int i = 0; i < 3; i++)
    {
        sample();
        miosix::Thread::sleep(100);
    }

    for (int i = 0; i < CALIBRATION_READS; i++)
    {
        uint16_t msb;
        uint16_t lsb;
        // MSB must be read before LSB to get a coherent sample
        if (!bus.readRegister16(slaveConfig, DATA_CHANNEL_BASE + channel * 2,
                                msb) ||
            !bus.readRegister16(slaveConfig,
                                DATA_LSB_CHANNEL_BASE + channel * 2, lsb))
        {
            lastError = SensorErrors::BUS_FAULT;
            return false;
        }

        if (msb & ERR_WD)
            watchdogErrors++;
        if (msb & ERR_AW)
            amplitudeErrors++;

        miosix::Thread::sleep(100);
    }

    if (watchdogErrors + amplitudeErrors > MAX_ERRORS)
    {
        std::cout << "Calibration failed (too many errors)" << std::endl;
        return false;
    }

    std::cout << "Calibration passed" << std::endl;
    return true;
}

// The sensor is not moved abruptly, so the IDRIVE needed now is close to the
// one in use: starting from the current value in channelConfig (base), try
// base, then base+1, base-1, base+2, base-2, ... until calibrate() passes.
bool FDC2214RGHR::autocalibration(int channel)
{
    using namespace FDC2214RGHRMask::Config;

    constexpr int IDRIVE_SHIFT = 11;    // IDRIVE is in bits 15:11
    constexpr int IDRIVE_MAX   = 0x1F;  // 5 bits: steps 0..31

    const int base =
        (channelConfig[channel].DriveCurrentConfig >> IDRIVE_SHIFT) &
        IDRIVE_MAX;

    std::cout << "Autocalibration started on channel " << channel
              << " from DRIVE_CURRENT = 0x" << std::hex
              << (base << IDRIVE_SHIFT) << std::dec << std::endl;

    // Put device in sleep mode, write the new current, then awake it
    auto applyDriveCurrent = [&](uint16_t value)
    {
        uint16_t config;
        if (!bus.readRegister16(slaveConfig, SENSOR_CONFIG, config))
        {
            lastError = SensorErrors::BUS_FAULT;
            return false;
        }
        return setSensorConfig(config | SleepMode::SLEEP) &&
               setDriveCurrent(static_cast<FDC2214RGHRChannel>(channel),
                               value) &&
               setSensorConfig((config & ~SleepMode::SLEEP) |
                               SleepMode::ACTIVE);
    };

    // Write the IDRIVE step i (if in range) and calibrate: true if it passes
    auto tryDriveCurrent = [&](int i)
    {
        if (i < 0 || i > IDRIVE_MAX)
            return false;

        uint16_t value = i << IDRIVE_SHIFT;
        std::cout << "        trying DRIVE_CURRENT = 0x" << std::hex << value
                  << std::dec << ": ";

        return applyDriveCurrent(value) && calibrate(channel);
    };

    for (int k = 0; k <= IDRIVE_MAX; k++)
    {
        // base+k first, then base-k (skipped when k == 0: same value)
        if (tryDriveCurrent(base + k))
            return true;
        if (k > 0 && tryDriveCurrent(base - k))
            return true;
    }

    // No value passed: restore the starting one
    applyDriveCurrent(base << IDRIVE_SHIFT);
    return false;
}

bool FDC2214RGHR::init()
{
    if (initialized)
    {
        lastError = SensorErrors::ALREADY_INIT;
        return false;
    }
    if (!checkWhoAmI())
    {
        lastError = SensorErrors::INVALID_WHOAMI;
        return false;
    }
    if (!reset())
    {
        lastError = SensorErrors::COMMAND_FAILED;
        return false;
    }

    // Apply default configurations
    bool valid = true;
    valid &= setErrorConfig(
        FDC2214RGHRMask::ErrorConfig::WatchdogTimeoutOut::REPORT |
        FDC2214RGHRMask::ErrorConfig::AmplitudeHighOutput::REPORT |
        FDC2214RGHRMask::ErrorConfig::AmplitudeLowOutput::REPORT |
        FDC2214RGHRMask::ErrorConfig::WatchdogTimeoutINTB::NO_REPORT |
        FDC2214RGHRMask::ErrorConfig::DataReadyINTB::NO_REPORT);
    valid &= setMuxConfig(FDC2214RGHRMask::MuxConfig::AutoscanMode::CONTINUOUS |
                          FDC2214RGHRMask::MuxConfig::RRSequence::CH_01 |
                          FDC2214RGHRMask::MuxConfig::Deglitch::MHz_10);
    for (int i = 0; i < 4; i++)
    {
        auto channel = static_cast<FDC2214RGHRChannel>(i);
        valid &=
            setReferenceCount(channel, channelConfig[i].ReferenceCountConfig);
        valid &= setSettleCount(channel, channelConfig[i].SettleCountConfig);
        valid &=
            setClockDividers(channel, channelConfig[i].ClockDividersConfig);
        valid &= setDriveCurrent(channel, channelConfig[i].DriveCurrentConfig);
    }
    // Written last: Config takes the device out of sleep mode
    valid &=
        setSensorConfig(FDC2214RGHRMask::Config::ActiveChannel::CH_2 |
                        FDC2214RGHRMask::Config::SleepMode::ACTIVE |
                        FDC2214RGHRMask::Config::ActivateSel::FULL_CURRENT |
                        FDC2214RGHRMask::Config::ClockSource::EXTERNAL |
                        FDC2214RGHRMask::Config::INTB::DISABLE |
                        FDC2214RGHRMask::Config::HighCurrentDrive::NORMAL);
    if (!valid)
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    initialized = true;

    for (int i = FIRST_CHANNEL; i <= LAST_CHANNEL; i++)
    {
        // If enabled, start the autocalibration
        if (enableAutocalibration)
        {
            if (!autocalibration(i))
            {
                initialized = false;
                lastError   = SensorErrors::SELF_TEST_FAIL;
                return false;
            }
        }
        else if (!calibrate(i))
        {
            initialized = false;
            lastError   = SensorErrors::SELF_TEST_FAIL;
            return false;
        }
    }

    return true;
}

bool FDC2214RGHR::checkWhoAmI()
{
    uint16_t manufacturerId = 0;
    uint16_t deviceId       = 0;

    if (!bus.readRegister16(slaveConfig, MANUFACTURER_ID, manufacturerId) ||
        !bus.readRegister16(slaveConfig, DEVICE_ID, deviceId))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    return manufacturerId == MANUFACTURER_ID_VAL && deviceId == DEVICE_ID_VAL;
}

bool FDC2214RGHR::setReferenceCount(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!bus.writeRegister16(
            slaveConfig, RCOUNT_BASE + static_cast<uint8_t>(channel), value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    channelConfig[static_cast<uint8_t>(channel)].ReferenceCountConfig = value;
    return true;
}

bool FDC2214RGHR::setSettleCount(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!bus.writeRegister16(slaveConfig,
                             SETTLECOUNT_BASE + static_cast<uint8_t>(channel),
                             value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    channelConfig[static_cast<uint8_t>(channel)].SettleCountConfig = value;
    return true;
}

bool FDC2214RGHR::setClockDividers(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!bus.writeRegister16(
            slaveConfig, CLOCK_DIVIDERS_BASE + static_cast<uint8_t>(channel),
            value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    channelConfig[static_cast<uint8_t>(channel)].ClockDividersConfig = value;
    return true;
}

bool FDC2214RGHR::setDriveCurrent(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!bus.writeRegister16(slaveConfig,
                             DRIVE_CURRENT_BASE + static_cast<uint8_t>(channel),
                             value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    channelConfig[static_cast<uint8_t>(channel)].DriveCurrentConfig = value;
    return true;
}

bool FDC2214RGHR::setErrorConfig(uint16_t value)
{
    if (!bus.writeRegister16(slaveConfig, ERROR_CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    return true;
}

bool FDC2214RGHR::setSensorConfig(uint16_t value)
{
    if (!bus.writeRegister16(slaveConfig, SENSOR_CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    return true;
}

bool FDC2214RGHR::setMuxConfig(uint16_t value)
{
    if (!bus.writeRegister16(slaveConfig, MUX_CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    return true;
}

uint16_t FDC2214RGHR::getStatus()
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return 0;
    }
    uint16_t ret;
    if (bus.readRegister16(slaveConfig, STATUS, ret))
    {
        return ret;
    }
    else
    {
        lastError = SensorErrors::BUS_FAULT;
        return 0;
    }
}

CapacityData FDC2214RGHR::sampleImpl()
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return lastSample;
    }
    CapacityData data;
    data.capacityTimestamp = TimestampTimer::getTimestamp();
    uint16_t currentMSB;
    uint16_t currentLSB;
    for (int i = FIRST_CHANNEL; i <= LAST_CHANNEL; i++)
    {
        if (!bus.readRegister16(slaveConfig, DATA_CHANNEL_BASE + i * 2,
                                currentMSB) ||
            !bus.readRegister16(slaveConfig, DATA_LSB_CHANNEL_BASE + i * 2,
                                currentLSB))
        {
            lastError = SensorErrors::BUS_FAULT;
            return lastSample;
        }
        data.capacityChannel[i] = readCapacity(i, currentMSB, currentLSB) *
                                  1e12;  // data in pico farad

        if (currentMSB & 0xF000)
            data.error = true;
    }
    return data;
}

float FDC2214RGHR::readCapacity(uint8_t channel, uint16_t msb, uint16_t lsb)
{
    const uint16_t clkDiv = channelConfig[channel].ClockDividersConfig;
    const uint8_t finSel  = (clkDiv >> FDC2214RGHRMath::FIN_SEL_SHIFT) &
                           FDC2214RGHRMath::FIN_SEL_MASK;
    const uint16_t refDiv = clkDiv & FDC2214RGHRMath::FREF_DIV_MASK;

    if (refDiv == 0 || finSel == 0)  // Invalid configuration
        return 0.0f;
    const float fRef =
        static_cast<float>(FDC2214RGHRMath::CLOCK_FREQUENCY) / refDiv;
    const float fSensor = FDC2214RGHRMath::sensorFrequency(
        FDC2214RGHRMath::rawData(msb, lsb), finSel, fRef);
    return FDC2214RGHRMath::capacityFromFrequency(fSensor, inductance,
                                                  capacity);
}

}  // namespace Boardcore

