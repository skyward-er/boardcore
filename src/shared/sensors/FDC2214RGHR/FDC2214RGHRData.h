/* Copyright (c) 2022 Skyward Experimental Rocketry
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

#pragma once

namespace Boardcore
{

struct CapacityData
{
    uint64_t capacityTimestamp = 0;
    float capacityChannel[4]   = {0};
};

namespace FDC2214RGHRMath
{
constexpr uint32_t CLOCK_FREQUENCY = 32'000'000;
constexpr uint16_t MSB_DATA_MASK   = 0x0FFF;
constexpr uint8_t FIN_SEL_SHIFT    = 12;
constexpr uint16_t FIN_SEL_MASK    = 0x3;
constexpr uint16_t FREF_DIV_MASK   = 0x3FF;
constexpr float DATA_FULL_SCALE    = 268435456.0f;  // 2^28
constexpr float TWO_PI             = 6.2831853f;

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
