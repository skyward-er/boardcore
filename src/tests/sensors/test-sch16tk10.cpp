#include <sensors/SCH16T-K10/SC H16TK10.h>

using namespace miosix;
using namespace Boardcore;
using namespace SCH16TK10Defs;
using namespace SCH16TK10Frames;

int main() {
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