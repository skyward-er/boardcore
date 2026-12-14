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

#include <drivers/i2c/I2C.h>
#include <sensors/Sensor.h>

#include "FDC2214RGHRDefs.h"

namespace Boardcore
{
class FDC2214RGHR : public Sensor<CapacityData>
{
public:
    enum class FDC2214RGHRChannel : uint8_t
    {
        CHANNEL_0 = 0,
        CHANNEL_1 = 1,
        CHANNEL_2 = 2,
        CHANNEL_3 = 3,
    };
    struct ChannelConfig
    {
        uint16_t ReferenceCountConfig = 0xFFFF;
        uint16_t SettleCountConfig    = 0x0400;
        uint16_t ClockDividersConfig  = 0x1001;  // FrefDivider must not be 0
        uint16_t DriveCurrentConfig =
            0x5000;  // Default value (in air) to have Amplitude not too high
                     // and not too low
    };
    std::array<ChannelConfig, 4> channelConfig{};

    FDC2214RGHR(I2C& i2c, I2CDriver::I2CSlaveConfig i2cConfig,
                std::array<ChannelConfig, 4>& channelConfig,
                bool enableAutocalibration = false);
    bool selfTest() override;
    bool reset();
    bool calibrate();
    bool autocalibration(FDC2214RGHRChannel channel);
    bool init() override;
    bool setReferenceCount(FDC2214RGHRChannel channel, uint16_t value);
    bool setSettleCount(FDC2214RGHRChannel channel, uint16_t value);
    bool setClockDividers(FDC2214RGHRChannel channel, uint16_t value);
    bool setDriveCurrent(FDC2214RGHRChannel channel, uint16_t value);
    bool setErrorConfig(uint16_t value);
    bool setSensorConfig(uint16_t value);
    bool setMuxConfig(uint16_t value);
    uint16_t getStatus();

private:
    static constexpr uint16_t MANUFACTURER_ID_VAL =
        0x5449;                                        // Manufacturer value
    static constexpr uint16_t DEVICE_ID_VAL = 0x3055;  // Who am I value
    static constexpr uint16_t RESET_VAL =
        FDC2214RGHRMask::ResetDevice::Reset::RESET_DEVICE |
        FDC2214RGHRMask::ResetDevice::OutputGain::GAIN_1;
    static constexpr double inductance   = 22e-6;
    static constexpr double capacity     = 18e-12;
    static constexpr int ACTIVE_CHANNELS = 1;
    bool initialized                     = false;
    bool enableAutocalibration;
    enum Registers : uint8_t
    {
        DATA_CHANNEL_BASE     = 0x00,
        DATA_LSB_CHANNEL_BASE = 0x01,
        RCOUNT_BASE           = 0x08,  // 4 registri 0x08-0x0B
        SETTLECOUNT_BASE      = 0x10,  // 4 registri 0x10-0x13
        CLOCK_DIVIDERS_BASE   = 0x14,  // 4 registri 0x14-0x17
        STATUS                = 0x18,
        ERROR_CONFIG          = 0x19,
        SENSOR_CONFIG         = 0x1A,
        MUX_CONFIG            = 0x1B,
        RESET_DEV             = 0x1C,
        DRIVE_CURRENT_BASE    = 0x1E,  // 4 registri 0x1E-0x21
        MANUFACTURER_ID       = 0x7E,
        DEVICE_ID             = 0x7F,
    };

    I2C& bus;
    I2CDriver::I2CSlaveConfig slaveConfig;

    bool checkWhoAmI();
    CapacityData sampleImpl() override;
    float readCapacity(uint8_t channel, uint16_t msb, uint16_t lsb);
};

}  // namespace Boardcore
