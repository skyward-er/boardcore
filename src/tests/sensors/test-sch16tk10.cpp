/* Copyright (c) 2026 Skyward Experimental Rocketry
 * Author: Tommaso Lamon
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
#include <miosix.h>
#include <sensors/SCH16T-K10/SCH16TK10.h>

using namespace miosix;
using namespace Boardcore;
using namespace SCH16TK10Defs;
using namespace SCH16TK10Frames;

// Set SPI Pins for sensor-MCU communications
GpioPin cs(GPIOA_BASE, 0);
GpioPin sck(GPIOB_BASE, 3);
GpioPin miso(GPIOB_BASE, 4);
GpioPin mosi(GPIOD_BASE, 6);

/* Static asserts to verify encoding/decoding methods */

// Read / Write
static_assert(SPIFrame32::encode(Register::CTRL_MODE, SCH16TK10Defs::Mode::WRITE,
                                 static_cast<uint32_t>(0x1)) == 0x0D60000A);
static_assert(SPIFrame32::encode(Register::RATE_X1, SCH16TK10Defs::Mode::READ,
                                 static_cast<uint32_t>(0x0)) == 0x00400001);

static_assert(SPIFrame48::encode(Register::CTRL_MODE, SCH16TK10Defs::Mode::WRITE,
                                 static_cast<uint32_t>(0x1)) == 0x0D68000001D3);
static_assert(SPIFrame48::encode(Register::RATE_X1, SCH16TK10Defs::Mode::READ,
                                 static_cast<uint32_t>(0x0)) == 0x0048000000AC);

// To float
static_assert(SPIFrame32::toFloat(0xFFE0) == -32.0f);
static_assert(SPIFrame48::toFloat(0xFFE00) == -512.0f);

int main()
{
    // Set up SPI pins
    cs.mode(miosix::Mode::OUTPUT);
    cs.high();

    sck.alternateFunction(6);
    sck.mode(miosix::Mode::ALTERNATE);

    miso.alternateFunction(6);
    miso.mode(miosix::Mode::ALTERNATE_PULL_DOWN);

    mosi.alternateFunction(5);
    mosi.mode(miosix::Mode::ALTERNATE);

    SPIBus spi(SPI3);

    // Test with 32 bit frames -> Change to 48 to test 48 bits.
    SCH16TK10<SPIFrame32> sensor{spi, cs};

    printf("Starting Testing!\n");

    sensor.init();

    if (!sensor.checkWhoAmI() || !sensor.selfTest())
        printf("Failed sensor init!\n");

    while (true)
    {
        auto data = sensor.sampleImpl();
        printf(
            "Accelerometer data: %f %f %f\n \
                Gyro data: %f %f %f \
                Temp data: %f\n",
            data.accelerationX, data.accelerationY, data.accelerationZ,
            data.angularSpeedX, data.angularSpeedY, data.angularSpeedZ,
            data.temperature);

        Thread::sleep(500);
    }

    return 0;
}
