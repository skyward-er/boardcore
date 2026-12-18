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

#pragma once

#include <stdint.h>

#include "utils/Constants.h"

// TODO: calibrazione automatica

namespace Boardcore
{
// Contains the returned struct: timestamp and the four readings (in pico farad)
struct CapacityData
{
    uint64_t capacityTimestamp = 0;
    bool error                 = false;
    float capacityChannel[4]   = {0};
    static constexpr auto reflect()
    {
        return STRUCT_DEF(CapacityData, FIELD_DEF(capacityTimestamp) FIELD_DEF(
                                            capacityChannel) FIELD_DEF(error));
    }
};

struct LevelSensorCalibrationData
{
    uint64_t timestamp    = 0;
    uint16_t driveCurrent = 0;  // IDRIVE code (0-31), not mA
    bool success          = false;

    static constexpr auto reflect()
    {
        return STRUCT_DEF(LevelSensorCalibrationData,
                          FIELD_DEF(timestamp) FIELD_DEF(driveCurrent)
                              FIELD_DEF(success));
    }
};

// Contains the settable flags in each register
namespace FDC2214RGHRMask
{
namespace ErrorConfig
{
namespace WatchdogTimeoutOut
{
constexpr uint16_t NO_REPORT = 0b0 << 13;
constexpr uint16_t REPORT    = 0b1 << 13;
}  // namespace WatchdogTimeoutOut
namespace AmplitudeHighOutput
{
constexpr uint16_t NO_REPORT = 0b0 << 12;
constexpr uint16_t REPORT    = 0b1 << 12;
}  // namespace AmplitudeHighOutput
namespace AmplitudeLowOutput
{
constexpr uint16_t NO_REPORT = 0b0 << 11;
constexpr uint16_t REPORT    = 0b1 << 11;
}  // namespace AmplitudeLowOutput
namespace WatchdogTimeoutINTB
{
constexpr uint16_t NO_REPORT = 0b0 << 5;
constexpr uint16_t REPORT    = 0b1 << 5;
}  // namespace WatchdogTimeoutINTB
namespace DataReadyINTB
{
constexpr uint16_t NO_REPORT = 0b0;
constexpr uint16_t REPORT    = 0b1;
}  // namespace DataReadyINTB
}  // namespace ErrorConfig

namespace Config
{
namespace ActiveChannel
{
constexpr uint16_t CH_0 = 0b00 << 14;
constexpr uint16_t CH_1 = 0b01 << 14;
constexpr uint16_t CH_2 = 0b10 << 14;
constexpr uint16_t CH_3 = 0b11 << 14;
}  // namespace ActiveChannel
namespace SleepMode  // Note: the lower bit is always set to b1 because it
                     // imposed by the RESERVED register
{
constexpr uint16_t ACTIVE = 0b0'1 << 12;
constexpr uint16_t SLEEP  = 0b1'1 << 12;
}  // namespace SleepMode
namespace ActivateSel  // Note: the lower bit is always set to b1 because it
                       // imposed by the RESERVED register
{
constexpr uint16_t FULL_CURRENT = 0b0'1 << 10;
constexpr uint16_t LOW_POWER    = 0b1'1 << 10;
}  // namespace ActivateSel
namespace ClockSource
{
constexpr uint16_t INTERNAL = 0b0 << 9;
constexpr uint16_t EXTERNAL = 0b1 << 9;
}  // namespace ClockSource
namespace INTB
{
constexpr uint16_t ENABLE  = 0b0 << 7;
constexpr uint16_t DISABLE = 0b1 << 7;
}  // namespace INTB
namespace HighCurrentDrive  // Note: the lower bit is always set to b1 because
                            // it imposed by the RESERVED register
{
constexpr uint16_t NORMAL    = 0b0'000001;
constexpr uint16_t CHANNEL_0 = 0b1'000001;
}  // namespace HighCurrentDrive
}  // namespace Config

namespace MuxConfig
{
namespace AutoscanMode
{
constexpr uint16_t CONTINUOUS = 0b0 << 15;
constexpr uint16_t AUTO_SCAN  = 0b1 << 15;
}  // namespace AutoscanMode
namespace RRSequence  // Note: the lower bit is always set to b1 because it
                      // imposed by the RESERVED register
{
constexpr uint16_t CH_01   = 0b00'0001000001 << 3;
constexpr uint16_t CH_012  = 0b01'0001000001 << 3;
constexpr uint16_t CH_0123 = 0b10'0001000001 << 3;
// constexpr uint16_t CH_01   = 0b11 << 13;
}  // namespace RRSequence
namespace Deglitch
{
constexpr uint16_t MHz_1   = 0b001;
constexpr uint16_t MHz_3_3 = 0b100;
constexpr uint16_t MHz_10  = 0b101;
constexpr uint16_t MHz_33  = 0b111;
}  // namespace Deglitch
}  // namespace MuxConfig

namespace ResetDevice
{
namespace Reset
{
constexpr uint16_t RESET_DEVICE = 0b1 << 15;
}  // namespace Reset
namespace OutputGain
{
constexpr uint16_t GAIN_1  = 0b00 << 9;
constexpr uint16_t GAIN_4  = 0b01 << 9;
constexpr uint16_t GAIN_8  = 0b10 << 9;
constexpr uint16_t GAIN_16 = 0b11 << 9;
}  // namespace OutputGain
}  // namespace ResetDevice
}  // namespace FDC2214RGHRMask

// Contains the constants and functions to convert the read data to capacity
namespace FDC2214RGHRMath
{
constexpr uint32_t CLOCK_FREQUENCY = 32'000'000;
constexpr uint16_t MSB_DATA_MASK   = 0x0FFF;
constexpr uint8_t FIN_SEL_SHIFT    = 12;
constexpr uint16_t FIN_SEL_MASK    = 0x3;
constexpr uint16_t FREF_DIV_MASK   = 0x3FF;
constexpr float DATA_FULL_SCALE    = 268435456.0f;  // 2^28
constexpr float TWO_PI             = Constants::PI * 2;
// Compose full data
inline uint32_t rawData(uint16_t msb, uint16_t lsb)
{
    return (static_cast<uint32_t>(msb & MSB_DATA_MASK) << 16) | lsb;
}
// Convert to frequency fSensor
inline float sensorFrequency(uint32_t data, uint8_t finSel, float fRef)
{
    return finSel * fRef * (data / DATA_FULL_SCALE);
}
// Convert to capacity
inline float capacityFromFrequency(float fSensor, float inductance,
                                   float parasiticCap)
{
    const float omega = TWO_PI * fSensor;
    return 1.0f / (inductance * omega * omega) - parasiticCap;
}
}  // namespace FDC2214RGHRMath
}  // namespace Boardcore
