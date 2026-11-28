#include "FDC2214RGHR.h"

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

    return true;
}

CapacityData FDC2214RGHR::sampleImpl()
{
    uint16_t currentMSB;
    uint16_t currentLSB;
    bus.readRegister16(slaveConfig, DATA_CHANNEL_BASE, currentMSB);
    bus.readRegister16(slaveConfig, DATA_LSB_CHANNEL_BASE, currentLSB);
    convertRawSample(currentMSB, currentLSB);
}

float convertRawSample(uint16_t currentMSB, uint16_t currentLSB)
{
    // TODO: DATA (MSB+LSB) sono il rapporto tra le frequenze: DATA=(fSensor *
    // 2^28)/(fRef). Per ritornare un valore in picoFarad mi servono fSensor ed
    // fRef. Invece che leggerle ad ogni sample sarebbe meglio avere una
    // struttura dati contente questi valori per ogni canale. Però spreca spazio
    // se si usa solo 1ch Chiedere a Siro: quanti canali servono? ha senso
    // creare overhead di memoria per questo?

    // TODO: guardare capitolo 7 per configurazioni
}

}  // namespace Boardcore
