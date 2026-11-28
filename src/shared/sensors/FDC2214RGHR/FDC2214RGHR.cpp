#include "FDC2214RGHR.h"

#include <drivers/timer/TimestampTimer.h>

namespace Boardcore
{

FDC2214RGHR::FDC2214RGHR(I2C& i2c, I2CDriver::I2CSlaveConfig i2cConfig)
    : bus(i2c), slaveConfig(i2cConfig) {};

bool FDC2214RGHR::init()
{
    if (initialized)
    {
        lastError = SensorErrors::ALREADY_INIT;
        return false;
    }

    // Resetta il sensore e lo fa partire da uno stato  noto. 0x8000 e' la
    // configurazione richiesta
    // TODO: levare numero magico
    if (!bus.writeRegister16(slaveConfig, RESET_DEV, 0x8000))
    {
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }

    if (!checkWhoAmI())
    {
        lastError = SensorErrors::INVALID_WHOAMI;
        return false;
    }

    initialized = true;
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
        lastError = SensorErrors::BUS_FAULT;
        return false;
    }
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

    config.channelsConfig[static_cast<uint8_t>(channel)].FinSel =
        (value >> 12) & 0x3;
    config.channelsConfig[static_cast<uint8_t>(channel)].FrefDivider =
        value & 0x3FF;

    return true;
}

CapacityData FDC2214RGHR::sampleImpl()
{
    CapacityData data;
    data.capacityTimestamp = TimestampTimer::getTimestamp();
    uint16_t currentMSB;
    uint16_t currentLSB;
    for (int i = 0; i < 4; i++)
    {
        bus.readRegister16(slaveConfig, DATA_CHANNEL_BASE + i * 2, currentMSB);
        bus.readRegister16(slaveConfig, DATA_LSB_CHANNEL_BASE + i * 2,
                           currentLSB);
        data.capacityChannel[i] = convertRawSample(currentMSB, currentLSB, i);
    }
    return data;
}

float FDC2214RGHR::convertRawSample(uint16_t currentMSB, uint16_t currentLSB,
                                    uint8_t channel)
{
    uint32_t data       = ((uint32_t)(currentMSB & 0x0FFF) << 16) | currentLSB;
    uint8_t finSel      = config.channelsConfig[channel].FinSel;
    uint8_t frefDivider = config.channelsConfig[channel].FrefDivider;
    return (finSel * (config.fClk / frefDivider) * data) / (2 ^ 28);
}

}  // namespace Boardcore
