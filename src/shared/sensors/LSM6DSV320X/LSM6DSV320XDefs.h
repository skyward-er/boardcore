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

#include "LSM6DSV320XData.h"

namespace Boardcore
{

namespace LSM6DSV320XDefs
{

// General constants
constexpr uint8_t WHO_AM_I_VALUE = 0x73;  ///< Expected WHO_AM_I register value
constexpr uint16_t FIFO_SIZE =
    200;  ///< Driver software FIFO capacity in samples
constexpr uint16_t SENSOR_FIFO_SIZE =
    512;  ///< Hardware FIFO capacity in 7-byte words
constexpr uint8_t FIFO_WORD_SIZE =
    7;  ///< Size of a single FIFO record (1 tag + 6 data bytes)
constexpr uint8_t FIFO_TIMESLOT_NUMBER =
    4;  ///< Number of hardware tag counter slots (0..3)

// Self-test acceptance bounds (mg for accelerometer, dps for gyroscope)
constexpr float LOW_G_SELF_TEST_MIN =
    40.0f;  ///< Minimum low-g accelerometer self-test delta [mg]
constexpr float LOW_G_SELF_TEST_MAX =
    1700.0f;  ///< Maximum low-g accelerometer self-test delta [mg]
constexpr float GYR_SELF_TEST_MIN =
    150.0f;  ///< Minimum gyroscope self-test delta [dps]
constexpr float GYR_SELF_TEST_MAX =
    700.0f;  ///< Maximum gyroscope self-test delta [dps]

// FIFO tag bitmasks (bits [7:3] = TAG_SENSOR, bits [2:1] = TAG_CNT, bit 0 =
// PARITY)
constexpr uint8_t FIFO_TAG_MASK =
    0xF8;  ///< Mask for sensor source tag bits [7:3]
constexpr uint8_t FIFO_TAG_SHIFT = 3;  ///< Bit shift for sensor source tag
constexpr uint8_t FIFO_TAG_COUNTER_MASK =
    0x06;  ///< Mask for timeslot counter bits [2:1]
constexpr uint8_t FIFO_TAG_COUNTER_SHIFT =
    1;  ///< Bit shift for timeslot counter

/**
 * @brief Internal register addresses.
 */
enum Registers : uint8_t
{
    // FIFO configuration
    FIFO_CTRL1 = 0x07,  ///< FIFO watermark threshold (lower 8 bits)
    FIFO_CTRL2 = 0x08,  ///< FIFO watermark MSB and FIFO control options
    FIFO_CTRL3 =
        0x09,  ///< Low-g accelerometer and gyroscope batching data rates
    FIFO_CTRL4 =
        0x0A,  ///< FIFO mode, timestamp decimation, and temperature batching

    // FIFO counter and interrupt configuration
    COUNTER_BDR_REG1 =
        0x0B,  ///< High-g batching enable and BDR counter control
    COUNTER_BDR_REG2 = 0x0C,  ///< BDR counter threshold configuration
    INT1_CTRL        = 0x0D,  ///< Interrupt routing to INT1 pin
    INT2_CTRL        = 0x0E,  ///< Interrupt routing to INT2 pin

    // Identification
    WHO_AM_I = 0x0F,  ///< Device identification register

    // Sensor configuration
    CTRL1  = 0x10,  ///< Low-g accelerometer ODR and operating mode
    CTRL2  = 0x11,  ///< Gyroscope ODR and operating mode
    CTRL3  = 0x12,  ///< BDU, SPI mode, and register address auto-increment
    CTRL4  = 0x13,  ///< Interrupt and sensor configuration
    CTRL5  = 0x14,  ///< Sensor configuration
    CTRL6  = 0x15,  ///< Gyroscope full-scale and LPF1 bandwidth
    CTRL7  = 0x16,  ///< Gyroscope and high-g interrupt configuration
    CTRL8  = 0x17,  ///< Low-g accelerometer full-scale and filtering
    CTRL9  = 0x18,  ///< Low-g accelerometer configuration
    CTRL10 = 0x19,  ///< Self-test and hardware timestamp counter enable

    // Status registers
    CTRL_STATUS  = 0x1A,  ///< Internal configuration status
    FIFO_STATUS1 = 0x1B,  ///< Number of unread FIFO words (bits [7:0])
    FIFO_STATUS2 = 0x1C,  ///< Unread FIFO words MSB and FIFO status flags
    ALL_INT_SRC  = 0x1D,  ///< Global interrupt source status
    STATUS_REG   = 0x1E,  ///< Accelerometer and gyroscope data-ready status

    // Temperature output
    OUT_TEMP_L = 0x20,  ///< Temperature output: low byte
    OUT_TEMP_H = 0x21,  ///< Temperature output: high byte

    // Gyroscope output
    OUTX_L_G = 0x22,  ///< Gyroscope X-axis: low byte
    OUTX_H_G = 0x23,  ///< Gyroscope X-axis: high byte
    OUTY_L_G = 0x24,  ///< Gyroscope Y-axis: low byte
    OUTY_H_G = 0x25,  ///< Gyroscope Y-axis: high byte
    OUTZ_L_G = 0x26,  ///< Gyroscope Z-axis: low byte
    OUTZ_H_G = 0x27,  ///< Gyroscope Z-axis: high byte

    // Low-g accelerometer output
    OUTX_L_A = 0x28,  ///< Low-g accelerometer X-axis: low byte
    OUTX_H_A = 0x29,  ///< Low-g accelerometer X-axis: high byte
    OUTY_L_A = 0x2A,  ///< Low-g accelerometer Y-axis: low byte
    OUTY_H_A = 0x2B,  ///< Low-g accelerometer Y-axis: high byte
    OUTZ_L_A = 0x2C,  ///< Low-g accelerometer Z-axis: low byte
    OUTZ_H_A = 0x2D,  ///< Low-g accelerometer Z-axis: high byte

    // High-g accelerometer output
    UI_OUTX_L_A_OIS_HG = 0x34,  ///< High-g accelerometer X-axis: low byte
    UI_OUTX_H_A_OIS_HG = 0x35,  ///< High-g accelerometer X-axis: high byte
    UI_OUTY_L_A_OIS_HG = 0x36,  ///< High-g accelerometer Y-axis: low byte
    UI_OUTY_H_A_OIS_HG = 0x37,  ///< High-g accelerometer Y-axis: high byte
    UI_OUTZ_L_A_OIS_HG = 0x38,  ///< High-g accelerometer Z-axis: low byte
    UI_OUTZ_H_A_OIS_HG = 0x39,  ///< High-g accelerometer Z-axis: high byte

    // Timestamp
    TIMESTAMP0 = 0x40,  ///< Hardware timestamp counter: byte 0 (LSB)
    TIMESTAMP1 = 0x41,  ///< Hardware timestamp counter: byte 1
    TIMESTAMP2 = 0x42,  ///< Hardware timestamp counter: byte 2
    TIMESTAMP3 = 0x43,  ///< Hardware timestamp counter: byte 3 (MSB)

    // High-g accelerometer configuration
    CTRL2_XL_HG = 0x4D,  ///< High-g self-test configuration
    CTRL1_XL_HG =
        0x4E,  ///< High-g ODR, full-scale, and register readout enable

    // Internal frequency
    INTERNAL_FREQ_FINE = 0x4F,  ///< Internal oscillator frequency fine trim

    // FIFO output
    FIFO_DATA_OUT_TAG = 0x78,  ///< FIFO word tag byte
    FIFO_DATA_OUT_X_L = 0x79,  ///< FIFO sample X-axis: low byte
    FIFO_DATA_OUT_X_H = 0x7A,  ///< FIFO sample X-axis: high byte
    FIFO_DATA_OUT_Y_L = 0x7B,  ///< FIFO sample Y-axis: low byte
    FIFO_DATA_OUT_Y_H = 0x7C,  ///< FIFO sample Y-axis: high byte
    FIFO_DATA_OUT_Z_L = 0x7D,  ///< FIFO sample Z-axis: low byte
    FIFO_DATA_OUT_Z_H = 0x7E   ///< FIFO sample Z-axis: high byte
};

/**
 * @brief Sensor source identifiers carried in FIFO word tags.
 */
enum class FifoTag : uint8_t
{
    EMPTY                = 0x00,  ///< Empty FIFO word
    GYROSCOPE            = 0x01,  ///< Gyroscope sample
    LOW_G_ACCELEROMETER  = 0x02,  ///< Low-g accelerometer sample
    TEMPERATURE          = 0x03,  ///< Temperature sample
    TIMESTAMP            = 0x04,  ///< Hardware timestamp record
    CONFIG_CHANGE        = 0x05,  ///< Sensor configuration change event
    HIGH_G_PEAK          = 0x18,  ///< High-g accelerometer peak sample
    HIGH_G_ACCELEROMETER = 0x1D   ///< High-g accelerometer sample
};

/**
 * @brief Raw 7-byte word read from the hardware FIFO.
 */
struct RawFifoData
{
    uint8_t tag;   ///< Tag byte containing sensor source, timeslot counter, and
                   ///< parity
    uint8_t xLow;  ///< X-axis data: low byte
    uint8_t xHigh;  ///< X-axis data: high byte
    uint8_t yLow;   ///< Y-axis data: low byte
    uint8_t yHigh;  ///< Y-axis data: high byte
    uint8_t zLow;   ///< Z-axis data: low byte
    uint8_t zHigh;  ///< Z-axis data: high byte
};

/**
 * @brief Temporary accumulator used to group FIFO records belonging to
 * the same hardware timeslot before pushing a unified sample to `lastFifo`.
 */
struct FifoTimeslotData
{
    LSM6DSV320XData data;  ///< Assembled sensor readings for this timeslot
    uint64_t slotTimestamp = 0;  ///< Converted TimestampTimer timestamp [us]
    bool lowGPresent =
        false;  ///< True if low-g accelerometer data was received in this slot
    bool highGPresent =
        false;  ///< True if high-g accelerometer data was received in this slot
    bool gyrPresent =
        false;  ///< True if gyroscope data was received in this slot
    bool tempPresent =
        false;  ///< True if temperature data was received in this slot
};

}  // namespace LSM6DSV320XDefs

}  // namespace Boardcore
