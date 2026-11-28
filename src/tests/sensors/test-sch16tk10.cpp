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

#include <sensors/SCH16T-K10/SCH16TK10.h>

using namespace miosix;
using namespace Boardcore;
using namespace SCH16TK10Defs;
using namespace SCH16TK10Frames;

int main()
{
    GpioPin cs(GPIOA_BASE, 0);
    GpioPin sck(GPIOB_BASE, 3);
    GpioPin miso(GPIOB_BASE, 4);
    GpioPin mosi(GPIOD_BASE, 6);

    cs.mode(miosix::Mode::OUTPUT);
    cs.high();

    sck.alternateFunction(6);
    sck.mode(miosix::Mode::ALTERNATE);

    miso.alternateFunction(6);
    miso.mode(miosix::Mode::ALTERNATE_PULL_DOWN);

    mosi.alternateFunction(5);
    mosi.mode(miosix::Mode::ALTERNATE);

    SPIBus spi(SPI3);

    SCH16TK10<SPIFrame32> sch32(spi, cs);
    SCH16TK10<SPIFrame32> sch48(spi, cs);

    return 0;
}
