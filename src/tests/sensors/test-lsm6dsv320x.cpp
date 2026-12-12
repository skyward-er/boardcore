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

#include <drivers/spi/SPIDriver.h>
#include <drivers/timer/TimestampTimer.h>
#include <miosix.h>
#include <sensors/LSM6DSV320X/LSM6DSV320X.h>
#include <utils/Debug.h>

#include <iostream>
#include <memory>

using namespace Boardcore;
using namespace miosix;

/**
 * @brief Test how much time it takes to fill the FIFO up to watermark.
 */
void testFifoFillingTime(SPIBusInterface& bus, miosix::GpioPin csPin,
                         SPIBusConfig busConfiguration,
                         LSM6DSV320XConfig& config, miosix::GpioPin intPin);

/**
 * @brief Test the execution time of sample().
 */
void testSampleTime(SPIBusInterface& bus, miosix::GpioPin csPin,
                    SPIBusConfig busConfiguration, LSM6DSV320XConfig& config);

/**
 * @brief Test FIFO read and timestamp ordering across all channels.
 */
void testFifoRead(SPIBusInterface& bus, miosix::GpioPin csPin,
                  SPIBusConfig busConfiguration, LSM6DSV320XConfig& config,
                  miosix::GpioPin intPin);

/**
 * @brief Print all sensor channels to std::cout.
 */
void printData(const LSM6DSV320XData& data)
{
    std::cout << "LowG:  " << data.lowG.accelerationTimestamp << ","
              << data.lowG.accelerationX << "," << data.lowG.accelerationY
              << "," << data.lowG.accelerationZ << "\n"
              << "HighG: " << data.highG.accelerationTimestamp << ","
              << data.highG.accelerationX << "," << data.highG.accelerationY
              << "," << data.highG.accelerationZ << "\n"
              << "Gyr:   " << data.gyroscope.angularSpeedTimestamp << ","
              << data.gyroscope.angularSpeedX << ","
              << data.gyroscope.angularSpeedY << ","
              << data.gyroscope.angularSpeedZ << "\n"
              << "Temp:  " << data.temperature.temperatureTimestamp << ","
              << data.temperature.temperature << "\n";
}

int main()
{
    SPIBus bus(SPI3);

    GpioPin csPin(GPIOE_BASE, 3);  // PE3 CS
    csPin.mode(Mode::OUTPUT);

    GpioPin clockPin(GPIOB_BASE, 3);  // PB3 CK (SCL)
    clockPin.mode(Mode::ALTERNATE);
    clockPin.alternateFunction(6);
    GpioPin misoPin(GPIOB_BASE, 4);  // PB4 MISO (SDO)
    misoPin.alternateFunction(6);
    misoPin.mode(Mode::ALTERNATE);
    GpioPin mosiPin(GPIOB_BASE, 5);  // PB5 MOSI (SDA)
    mosiPin.alternateFunction(6);
    mosiPin.mode(Mode::ALTERNATE);

    GpioPin int1Pin(GPIOC_BASE, 15);  // PC15 interrupt pin 1
    int1Pin.mode(Mode::INPUT);
    GpioPin int2Pin(GPIOC_BASE, 13);  // PC13 interrupt pin 2
    int2Pin.mode(Mode::INPUT);

    SPIBusConfig busConfiguration;
    busConfiguration.clockDivider = SPI::ClockDivider::DIV_64;
    busConfiguration.mode         = SPI::Mode::MODE_0;

    LSM6DSV320XConfig sensConfig;
    sensConfig.bdu = LSM6DSV320XConfig::BDU::UPDATE_AFTER_READ;

    // Low-g accelerometer
    sensConfig.fsLowG  = LSM6DSV320XConfig::LOW_G_FULLSCALE::G2;
    sensConfig.odrLowG = LSM6DSV320XConfig::LOW_G_ODR::HZ_60;
    sensConfig.opModeLowG =
        LSM6DSV320XConfig::LOW_G_OPERATING_MODE::HIGH_PERFORMANCE;

    // High-g accelerometer (minimum active ODR is 480 Hz)
    sensConfig.fsHighG  = LSM6DSV320XConfig::HIGH_G_FULLSCALE::G32;
    sensConfig.odrHighG = LSM6DSV320XConfig::HIGH_G_ODR::HZ_480;

    // Gyroscope
    sensConfig.fsGyr  = LSM6DSV320XConfig::GYR_FULLSCALE::DPS_125;
    sensConfig.odrGyr = LSM6DSV320XConfig::GYR_ODR::HZ_60;
    sensConfig.opModeGyr =
        LSM6DSV320XConfig::GYR_OPERATING_MODE::HIGH_PERFORMANCE;

    // FIFO
    sensConfig.fifoMode              = LSM6DSV320XConfig::FIFO_MODE::CONTINUOUS;
    sensConfig.fifoBdrLowG           = LSM6DSV320XConfig::FIFO_BDR::HZ_60;
    sensConfig.fifoBdrGyr            = LSM6DSV320XConfig::FIFO_BDR::HZ_60;
    sensConfig.fifoHighGBatchEnabled = true;
    sensConfig.fifoTimestampDecimation =
        LSM6DSV320XConfig::FIFO_TIMESTAMP_DECIMATION::DEC_1;
    sensConfig.fifoTemperatureBdr =
        LSM6DSV320XConfig::FIFO_TEMPERATURE_BDR::HZ_60;

    // Interrupts
    sensConfig.int1InterruptSelection = LSM6DSV320XConfig::INTERRUPT::NOTHING;
    sensConfig.int2InterruptSelection =
        LSM6DSV320XConfig::INTERRUPT::FIFO_THRESHOLD;
    sensConfig.fifoWatermark = 170;

    testFifoRead(bus, csPin, busConfiguration, sensConfig, int2Pin);

    // testSampleTime(bus, csPin, busConfiguration, sensConfig);

    // testFifoFillingTime(bus, csPin, busConfiguration, sensConfig, int2Pin);

    while (true)
        Thread::sleep(5000);

    return 0;
}

void testFifoFillingTime(SPIBusInterface& bus, miosix::GpioPin csPin,
                         SPIBusConfig busConfiguration,
                         LSM6DSV320XConfig& sensConfig, miosix::GpioPin intPin)
{
    struct OdrConfig
    {
        LSM6DSV320XConfig::LOW_G_ODR lowG;
        LSM6DSV320XConfig::GYR_ODR gyr;
        LSM6DSV320XConfig::FIFO_BDR bdr;
    };

    const OdrConfig arr[] = {
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_15, LSM6DSV320XConfig::GYR_ODR::HZ_15,
         LSM6DSV320XConfig::FIFO_BDR::HZ_15},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_30, LSM6DSV320XConfig::GYR_ODR::HZ_30,
         LSM6DSV320XConfig::FIFO_BDR::HZ_30},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_60, LSM6DSV320XConfig::GYR_ODR::HZ_60,
         LSM6DSV320XConfig::FIFO_BDR::HZ_60},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_120,
         LSM6DSV320XConfig::GYR_ODR::HZ_120,
         LSM6DSV320XConfig::FIFO_BDR::HZ_120},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_240,
         LSM6DSV320XConfig::GYR_ODR::HZ_240,
         LSM6DSV320XConfig::FIFO_BDR::HZ_240},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_480,
         LSM6DSV320XConfig::GYR_ODR::HZ_480,
         LSM6DSV320XConfig::FIFO_BDR::HZ_480},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_960,
         LSM6DSV320XConfig::GYR_ODR::HZ_960,
         LSM6DSV320XConfig::FIFO_BDR::HZ_960},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_1920,
         LSM6DSV320XConfig::GYR_ODR::HZ_1920,
         LSM6DSV320XConfig::FIFO_BDR::HZ_1920},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_3840,
         LSM6DSV320XConfig::GYR_ODR::HZ_3840,
         LSM6DSV320XConfig::FIFO_BDR::HZ_3840},
        {LSM6DSV320XConfig::LOW_G_ODR::HZ_7680,
         LSM6DSV320XConfig::GYR_ODR::HZ_7680,
         LSM6DSV320XConfig::FIFO_BDR::HZ_7680},
    };

    // Disable High-G batching so filling time reflects Low-G + Gyr BDRs
    sensConfig.fifoHighGBatchEnabled = false;
    sensConfig.odrHighG = LSM6DSV320XConfig::HIGH_G_ODR::POWER_DOWN;

    for (unsigned int odrIdx = 0; odrIdx < sizeof(arr) / sizeof(OdrConfig);
         ++odrIdx)
    {
        sensConfig.odrLowG     = arr[odrIdx].lowG;
        sensConfig.odrGyr      = arr[odrIdx].gyr;
        sensConfig.fifoBdrLowG = arr[odrIdx].bdr;
        sensConfig.fifoBdrGyr  = arr[odrIdx].bdr;

        std::unique_ptr<LSM6DSV320X> sens = std::make_unique<LSM6DSV320X>(
            bus, csPin, busConfiguration, sensConfig);
        if (!sens->init())
        {
            while (true)
            {
                TRACE("Error, sensor not initialized at index %u\n\n", odrIdx);
                Thread::sleep(2000);
            }
        }

        // Empty the FIFO
        sens->sample();

        // Measure time needed to reach FIFO watermark
        uint64_t t0   = TimestampTimer::getTimestamp();
        int dataReady = intPin.value();
        while (dataReady != 1)
        {
            Thread::sleep(1);
            dataReady = intPin.value();
        }
        uint64_t t1 = TimestampTimer::getTimestamp();

        uint64_t diff = t1 - t0;

        std::cout << odrIdx << ") Filling time(us): " << diff << "\n\n";
    }
}

void testSampleTime(SPIBusInterface& bus, miosix::GpioPin csPin,
                    SPIBusConfig busConfiguration,
                    LSM6DSV320XConfig& sensConfig)
{
    std::unique_ptr<LSM6DSV320X> sens =
        std::make_unique<LSM6DSV320X>(bus, csPin, busConfiguration, sensConfig);

    if (!sens->init())
    {
        while (true)
        {
            TRACE("Error, sensor not initialized\n\n");
            Thread::sleep(2000);
        }
    }

    if (sens->selfTest())
    {
        TRACE("Self test successful\n\n");
        Thread::sleep(2000);
    }
    else
    {
        TRACE("Self test failed\n\n");
        while (true)
            Thread::sleep(2000);
    }

    std::cout << "Sensor initialized\n";
    while (true)
    {
        uint64_t t0 = TimestampTimer::getTimestamp();

        sens->sample();

        uint64_t t1 = TimestampTimer::getTimestamp();

        auto d = sens->getLastSample();

        uint64_t diff = t1 - t0;

        std::cout << "sample() execution time(us): " << diff << "\n";
        std::cout << "Last FIFO sample:\n";
        printData(d);
        std::cout << "\n\n";

        miosix::Thread::sleep(1000);
    }
}

void testFifoRead(SPIBusInterface& bus, miosix::GpioPin csPin,
                  SPIBusConfig busConfiguration, LSM6DSV320XConfig& config,
                  miosix::GpioPin intPin)
{
    std::unique_ptr<LSM6DSV320X> sens =
        std::make_unique<LSM6DSV320X>(bus, csPin, busConfiguration, config);

    if (!sens->init())
    {
        while (true)
        {
            std::cout << "Error, sensor not initialized\n\n";
            Thread::sleep(2000);
        }
    }

    if (sens->selfTest())
    {
        std::cout << "Self test successful\n\n";
        Thread::sleep(2000);
    }
    else
    {
        std::cout << "Self test failed\n\n";
        while (true)
            Thread::sleep(2000);
    }

    while (true)
    {
        // Wait for FIFO threshold interrupt
        int dataReady = intPin.value();
        while (dataReady != 1)
        {
            Thread::sleep(20);
            dataReady = intPin.value();
        }

        sens->sample();
        uint16_t fifoSize = 0;
        const auto buf    = sens->getLastFifo(fifoSize);

        if (fifoSize > 0)
        {
            std::cout << "Last FIFO element:\n";
            printData(buf[fifoSize - 1]);
            std::cout << "Last FIFO size: " << fifoSize << "\n";
        }

        // Check FIFO timestamp ordering (channels can run at different ODRs,
        // so un-updated channels retain their previous valid timestamp)
        for (uint16_t i = 1; i < fifoSize; ++i)
        {
            if (buf[i].lowG.accelerationTimestamp <
                buf[i - 1].lowG.accelerationTimestamp)
            {
                std::cout << "Error, Low-G accelerometer data not ordered\n\n";
            }

            if (buf[i].highG.accelerationTimestamp <
                buf[i - 1].highG.accelerationTimestamp)
            {
                std::cout << "Error, High-G accelerometer data not ordered\n\n";
            }

            if (buf[i].gyroscope.angularSpeedTimestamp <
                buf[i - 1].gyroscope.angularSpeedTimestamp)
            {
                std::cout << "Error, gyroscope data not ordered\n\n";
            }
        }

        std::cout << "Extraction completed\n\n" << std::endl;
        Thread::sleep(1000);
    }
}
