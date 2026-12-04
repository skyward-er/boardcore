/* Copyright (c) 2023 Skyward Experimental Rocketry
 * Author: Alberto Nidasio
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

#include <iostream>

namespace Boardcore
{

FDC2214RGHR::FDC2214RGHR(I2C& i2c, I2CDriver::I2CSlaveConfig i2cConfig,
                         Config config)
    : bus(i2c), slaveConfig(i2cConfig), config(config) {};

bool FDC2214RGHR::selfTest() { return true; }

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
    if (!applyConfig(config))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    initialized = true;
    return true;
}

bool FDC2214RGHR::checkWhoAmI()
{
    uint16_t whoAmIValue;

    if (bus.readRegister16(slaveConfig, DEVICE_ID, whoAmIValue))
    {
        return whoAmIValue == DEVICE_ID_VAL;
    }
    else
    {
        std::cout << "Diocan";
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
}

bool FDC2214RGHR::applyConfig(Config config)
{
    bool ok = true;

    ok &= setErrorConfig(config.FDCerrorConfig);
    ok &= setMuxConfig(config.muxConfig);

    for (int i = 0; i < 4; i++)
    {
        auto channel = static_cast<FDC2214RGHRChannel>(i);
        ok &= setReferenceCount(channel,
                                config.channelsConfig[i].ReferenceCountConfig);
        ok &=
            setSettleCount(channel, config.channelsConfig[i].SettleCountConfig);
        ok &= setClockDividers(channel,
                               config.channelsConfig[i].ClockDividersConfig);
        ok &= setDriveCurrent(channel,
                              config.channelsConfig[i].DriveCurrentConfig);
    }

    // Written last: SENSOR_CONFIG takes the device out of sleep mode
    ok &= setSensorConfig(config.sensorConfig);

    return ok;
}

bool FDC2214RGHR::setReferenceCount(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(
            slaveConfig, RCOUNT_BASE + static_cast<uint8_t>(channel), value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    config.channelsConfig[static_cast<uint8_t>(channel)].ReferenceCountConfig =
        value;

    return true;
}

bool FDC2214RGHR::setSettleCount(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(slaveConfig,
                             SETTLECOUNT_BASE + static_cast<uint8_t>(channel),
                             value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    config.channelsConfig[static_cast<uint8_t>(channel)].SettleCountConfig =
        value;

    return true;
}

bool FDC2214RGHR::setClockDividers(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(
            slaveConfig, CLOCK_DIVIDERS_BASE + static_cast<uint8_t>(channel),
            value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    config.channelsConfig[static_cast<uint8_t>(channel)].ClockDividersConfig =
        value;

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

bool FDC2214RGHR::setErrorConfig(uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(slaveConfig, ERROR_CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    return true;
}

bool FDC2214RGHR::setSensorConfig(uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(slaveConfig, CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    return true;
}

bool FDC2214RGHR::setMuxConfig(uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(slaveConfig, MUX_CONFIG, value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    return true;
}

bool FDC2214RGHR::reset()
{
    // Resetta il sensore e lo fa partire da uno stato  noto. 0x8000 e' la
    // configurazione richiesta
    // TODO: levare numero magico
    if (!bus.writeRegister16(slaveConfig, RESET_DEV, 0x8000))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
    return true;
}

bool FDC2214RGHR::setDriveCurrent(FDC2214RGHRChannel channel, uint16_t value)
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return false;
    }

    if (!bus.writeRegister16(slaveConfig,
                             DRIVE_CURRENT_BASE + static_cast<uint8_t>(channel),
                             value))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    return true;
}

CapacityData FDC2214RGHR::sampleImpl()
{
    if (!initialized)
    {
        lastError = SensorErrors::NOT_INIT;
        return lastSample;
    }
    // TODO: faccio il controllo initialized?
    CapacityData data;
    data.capacityTimestamp = TimestampTimer::getTimestamp();
    uint16_t currentMSB;
    uint16_t currentLSB;
    for (int i = 0; i < 4; i++)
    {
        if (!bus.readRegister16(slaveConfig, DATA_CHANNEL_BASE + i * 2,
                                currentMSB) ||
            !bus.readRegister16(slaveConfig, DATA_LSB_CHANNEL_BASE + i * 2,
                                currentLSB))
        {
            lastError = SensorErrors::BUS_FAULT;
            return lastSample;
        }

        data.capacityChannel[i] = convertRawSample(currentMSB, currentLSB, i);
    }
    return data;
}

float FDC2214RGHR::convertRawSample(uint16_t currentMSB, uint16_t currentLSB,
                                    uint8_t channel)
{
    // TODO se chiamo prima di configurate config, rischio divisione per 0
    uint32_t data = ((uint32_t)(currentMSB & 0x0FFF) << 16) | currentLSB;
    uint8_t finSel =
        (config.channelsConfig[channel].ClockDividersConfig >> 12) & 0x3;
    uint8_t frefDivider =
        config.channelsConfig[channel].ClockDividersConfig & 0x3FF;
    return static_cast<float>(
        (finSel * ((double)config.fClk / frefDivider) * data) / (pow(2, 28)));
}
}  // namespace Boardcore
