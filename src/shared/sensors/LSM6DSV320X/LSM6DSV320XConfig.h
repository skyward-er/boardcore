/* Copyright (c) 2026 Skyward Experimental Rocketry
 * Author: Davide Basso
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

#include <cstdint>

namespace Boardcore
{

/**
 * @brief Configuration structure for the LSM6DSV320X sensor driver.
 */
struct LSM6DSV320XConfig
{
    /**
     * @brief Low-g accelerometer output data rate (CTRL1[3:0]).
     */
    enum class LOW_G_ODR : uint8_t
    {
        POWER_DOWN = 0,   ///< Power-down mode
        HZ_1_875   = 1,   ///< 1.875 Hz (low-power mode only)
        HZ_7_5     = 2,   ///< 7.5 Hz
        HZ_15      = 3,   ///< 15 Hz
        HZ_30      = 4,   ///< 30 Hz
        HZ_60      = 5,   ///< 60 Hz
        HZ_120     = 6,   ///< 120 Hz
        HZ_240     = 7,   ///< 240 Hz
        HZ_480     = 8,   ///< 480 Hz
        HZ_960     = 9,   ///< 960 Hz
        HZ_1920    = 10,  ///< 1.92 kHz
        HZ_3840    = 11,  ///< 3.84 kHz
        HZ_7680    = 12   ///< 7.68 kHz
    };

    /**
     * @brief Low-g accelerometer full-scale range (CTRL8[1:0]).
     */
    enum class LOW_G_FULLSCALE : uint8_t
    {
        G2  = 0b00,  ///< +/- 2 g
        G4  = 0b01,  ///< +/- 4 g
        G8  = 0b10,  ///< +/- 8 g
        G16 = 0b11   ///< +/- 16 g
    };

    /**
     * @brief Low-g accelerometer operating mode (CTRL1[6:4]).
     */
    enum class LOW_G_OPERATING_MODE : uint8_t
    {
        HIGH_PERFORMANCE = 0b000,  ///< High-performance mode
        HIGH_ACCURACY    = 0b001,  ///< High-accuracy ODR mode
        ODR_TRIGGERED    = 0b011,  ///< ODR-triggered mode
        LOW_POWER_1      = 0b100,  ///< Low-power mode 1 (2-mean)
        LOW_POWER_2      = 0b101,  ///< Low-power mode 2 (4-mean)
        LOW_POWER_3      = 0b110,  ///< Low-power mode 3 (8-mean)
        NORMAL           = 0b111   ///< Normal mode
    };

    /**
     * @brief High-g accelerometer output data rate (CTRL1_XL_HG[5:3]).
     */
    enum class HIGH_G_ODR : uint8_t
    {
        POWER_DOWN = 0b000,  ///< Power-down mode
        HZ_480     = 0b011,  ///< 480 Hz
        HZ_960     = 0b100,  ///< 960 Hz
        HZ_1920    = 0b101,  ///< 1.92 kHz
        HZ_3840    = 0b110,  ///< 3.84 kHz
        HZ_7680    = 0b111   ///< 7.68 kHz
    };

    /**
     * @brief High-g accelerometer full-scale range (CTRL1_XL_HG[2:0]).
     */
    enum class HIGH_G_FULLSCALE : uint8_t
    {
        G32  = 0b000,  ///< +/- 32 g
        G64  = 0b001,  ///< +/- 64 g
        G128 = 0b010,  ///< +/- 128 g
        G256 = 0b011,  ///< +/- 256 g
        G320 = 0b100   ///< +/- 320 g
    };

    /**
     * @brief Gyroscope output data rate (CTRL2[3:0]).
     */
    enum class GYR_ODR : uint8_t
    {
        POWER_DOWN = 0b0000,  ///< Power-down mode
        HZ_7_5     = 0b0010,  ///< 7.5 Hz
        HZ_15      = 0b0011,  ///< 15 Hz
        HZ_30      = 0b0100,  ///< 30 Hz
        HZ_60      = 0b0101,  ///< 60 Hz
        HZ_120     = 0b0110,  ///< 120 Hz
        HZ_240     = 0b0111,  ///< 240 Hz
        HZ_480     = 0b1000,  ///< 480 Hz
        HZ_960     = 0b1001,  ///< 960 Hz
        HZ_1920    = 0b1010,  ///< 1.92 kHz
        HZ_3840    = 0b1011,  ///< 3.84 kHz
        HZ_7680    = 0b1100   ///< 7.68 kHz
    };

    /**
     * @brief Gyroscope full-scale range (CTRL6[3:0]).
     */
    enum class GYR_FULLSCALE : uint8_t
    {
        DPS_125  = 0b0000,  ///< +/- 125 dps
        DPS_250  = 0b0001,  ///< +/- 250 dps
        DPS_500  = 0b0010,  ///< +/- 500 dps
        DPS_1000 = 0b0011,  ///< +/- 1000 dps
        DPS_2000 = 0b0100,  ///< +/- 2000 dps
        DPS_4000 = 0b1100   ///< +/- 4000 dps
    };

    /**
     * @brief Gyroscope operating mode (CTRL2[6:4]).
     */
    enum class GYR_OPERATING_MODE : uint8_t
    {
        HIGH_PERFORMANCE = 0b000,  ///< High-performance mode
        HIGH_ACCURACY    = 0b001,  ///< High-accuracy ODR mode
        ODR_TRIGGERED    = 0b011,  ///< ODR-triggered mode
        SLEEP            = 0b100,  ///< Sleep mode
        LOW_POWER        = 0b101   ///< Low-power mode
    };

    /**
     * @brief Block Data Update policy (CTRL3[6]).
     */
    enum class BDU : uint8_t
    {
        CONTINUOUS_UPDATE = 0,  ///< Output registers updated continuously
        UPDATE_AFTER_READ =
            1  ///< Output registers not updated until MSB and LSB are read
    };

    /**
     * @brief Hardware FIFO operating mode (FIFO_CTRL4[2:0]).
     */
    enum class FIFO_MODE : uint8_t
    {
        BYPASS = 0b000,  ///< FIFO disabled
        FIFO   = 0b001,  ///< Stops collecting data when FIFO is full
        CONTINUOUS_WTM_TO_FULL =
            0b010,  ///< Continuous mode until trigger, then FIFO mode
        CONTINUOUS_TO_FIFO =
            0b011,  ///< Continuous mode until trigger, then FIFO mode
        BYPASS_TO_CONTINUOUS =
            0b100,  ///< Bypass mode until trigger, then continuous mode
        CONTINUOUS =
            0b110,  ///< Continuous mode: new data overwrites older data
        BYPASS_TO_FIFO = 0b111  ///< Bypass mode until trigger, then FIFO mode
    };

    /**
     * @brief FIFO batching data rate for low-g accelerometer and gyroscope
     * (FIFO_CTRL3).
     */
    enum class FIFO_BDR : uint8_t
    {
        DISABLED = 0,   ///< Sensor not batched in FIFO
        HZ_1_875 = 1,   ///< 1.875 Hz (low-g accelerometer only)
        HZ_7_5   = 2,   ///< 7.5 Hz
        HZ_15    = 3,   ///< 15 Hz
        HZ_30    = 4,   ///< 30 Hz
        HZ_60    = 5,   ///< 60 Hz
        HZ_120   = 6,   ///< 120 Hz
        HZ_240   = 7,   ///< 240 Hz
        HZ_480   = 8,   ///< 480 Hz
        HZ_960   = 9,   ///< 960 Hz
        HZ_1920  = 10,  ///< 1.92 kHz
        HZ_3840  = 11,  ///< 3.84 kHz
        HZ_7680  = 12   ///< 7.68 kHz
    };

    /**
     * @brief FIFO timestamp decimation factor (FIFO_CTRL4[7:6]).
     */
    enum class FIFO_TIMESTAMP_DECIMATION : uint8_t
    {
        DISABLED = 0b00,  ///< Timestamp batching disabled
        DEC_1    = 0b01,  ///< Decimation 1 (every batch event)
        DEC_8    = 0b10,  ///< Decimation 8
        DEC_32   = 0b11   ///< Decimation 32
    };

    /**
     * @brief FIFO temperature batching data rate (FIFO_CTRL4[5:4]).
     */
    enum class FIFO_TEMPERATURE_BDR : uint8_t
    {
        DISABLED = 0b00,  ///< Temperature not batched in FIFO
        HZ_1_875 = 0b01,  ///< 1.875 Hz
        HZ_15    = 0b10,  ///< 15 Hz
        HZ_60    = 0b11   ///< 60 Hz
    };

    /**
     * @brief Interrupt sources routable to INT1 and INT2 pins (INT1_CTRL /
     * INT2_CTRL).
     */
    enum class INTERRUPT : uint8_t
    {
        NOTHING        = 0,     ///< No interrupt routed
        ACC_DRDY       = 0x01,  ///< Low-g accelerometer data-ready
        GYR_DRDY       = 0x02,  ///< Gyroscope data-ready
        FIFO_THRESHOLD = 0x08,  ///< FIFO threshold reached
        FIFO_OVERRUN   = 0x10,  ///< FIFO overrun flag
        FIFO_FULL      = 0x20,  ///< FIFO full flag
        COUNTER_BDR    = 0x40   ///< Batch data rate counter threshold reached
    };

    /**
     * @brief Bitwise OR operator to combine multiple interrupt sources.
     *
     * @param lhs Left-hand side interrupt flag.
     * @param rhs Right-hand side interrupt flag.
     * @return Combined interrupt bitmask.
     */
    constexpr friend INTERRUPT operator|(INTERRUPT lhs, INTERRUPT rhs)
    {
        return static_cast<INTERRUPT>(static_cast<uint8_t>(lhs) |
                                      static_cast<uint8_t>(rhs));
    }

    // General sensor configuration
    BDU bdu;  ///< Block data update policy

    // Low-g accelerometer configuration
    LOW_G_ODR odrLowG;                ///< Low-g accelerometer output data rate
    LOW_G_OPERATING_MODE opModeLowG;  ///< Low-g accelerometer operating mode
    LOW_G_FULLSCALE fsLowG;           ///< Low-g accelerometer full-scale range

    // High-g accelerometer configuration
    HIGH_G_ODR odrHighG;       ///< High-g accelerometer output data rate
    HIGH_G_FULLSCALE fsHighG;  ///< High-g accelerometer full-scale range

    // Gyroscope configuration
    GYR_ODR odrGyr;                ///< Gyroscope output data rate
    GYR_OPERATING_MODE opModeGyr;  ///< Gyroscope operating mode
    GYR_FULLSCALE fsGyr;           ///< Gyroscope full-scale range

    // FIFO configuration
    FIFO_MODE fifoMode;          ///< Hardware FIFO operating mode
    FIFO_BDR fifoBdrLowG;        ///< Low-g accelerometer FIFO batch data rate
    FIFO_BDR fifoBdrGyr;         ///< Gyroscope FIFO batch data rate
    bool fifoHighGBatchEnabled;  ///< Enable high-g accelerometer FIFO batching
    FIFO_TIMESTAMP_DECIMATION
    fifoTimestampDecimation;  ///< FIFO timestamp decimation
    FIFO_TEMPERATURE_BDR
    fifoTemperatureBdr;  ///< Temperature FIFO batch data rate

    /**
     * @brief FIFO watermark threshold in words (1 word = 7 bytes).
     * @note Capped to 255 in the constructor to fit the 8-bit WTM register.
     */
    uint16_t fifoWatermark;

    // Interrupt routing
    INTERRUPT int1InterruptSelection;  ///< Interrupt sources routed to INT1
    INTERRUPT int2InterruptSelection;  ///< Interrupt sources routed to INT2
};

}  // namespace Boardcore
