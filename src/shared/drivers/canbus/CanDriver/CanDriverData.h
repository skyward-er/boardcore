/* Copyright (c) 2018 Skyward Experimental Rocketry
 * Author: Luca Erbetta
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
#include <reflect.hpp>

namespace Boardcore
{

namespace Canbus
{

/**
 * @brief Bits of an extended-ID frame on the bus, bit stuffing excluded: 67 of
 * overhead (3-bit intermission included) plus the data. CanProtocol sends
 * only extended IDs.
 */
constexpr uint32_t frameBits(uint8_t dlc)
{
    return 67 + 8 * (dlc > 8 ? 8 : dlc);
}

struct CanTXResult
{
    uint32_t seq;
    uint8_t mailbox;
    uint8_t txStatus;
    uint8_t tme;
    uint8_t errCode;
};

struct CanRXStatus
{
    uint8_t rxStatus;
    uint8_t fifo;
    uint8_t rxErrCounter = 0;
    uint8_t errCode;
    bool fifoOverrun;
    bool fifoFull;
};

struct CanPacket
{
    uint32_t timestamp = 0;

    uint32_t id;
    bool ext = false;  ///< Whether to use extended packet id

    bool rtr = false;

    uint8_t length = 0;

    uint8_t data[8];
};

struct CanRXPacket
{
    CanPacket packet;
    CanRXStatus status;
};

struct CanDriverStats
{
    uint64_t timestamp         = 0;  ///< Set by whoever logs the struct
    uint32_t rxFrames          = 0;  ///< Frames read from the hardware FIFOs
    uint32_t rxBufferOverwrite = 0;  ///< Frames lost: software RX buffer full
    uint32_t rxFifoOverrun     = 0;  ///< Hardware FIFO overrun events
    uint32_t txFrames          = 0;  ///< Frames loaded into the TX mailboxes
    uint32_t txAbortRequests   = 0;  ///< Expired frames aborted in a mailbox
    uint32_t txMailboxWaits    = 0;  ///< Waits for a free TX mailbox
    uint32_t rxBits            = 0;  ///< Bits of the frames received
    uint32_t txBits            = 0;  ///< Bits of the frames sent (TXOK)
    float busLoad              = 0;  ///< rx + tx bits since the last read [%]
    uint8_t txErrorCounter     = 0;  ///< TEC
    uint8_t rxErrorCounter     = 0;  ///< REC
    uint8_t lastErrorCode      = 0;  ///< LEC
    bool errorWarning          = false;
    bool errorPassive          = false;
    bool busOff                = false;

    static constexpr auto reflect()
    {
        return STRUCT_DEF(
            CanDriverStats,
            FIELD_DEF(timestamp) FIELD_DEF(rxFrames) FIELD_DEF(
                rxBufferOverwrite) FIELD_DEF(rxFifoOverrun) FIELD_DEF(txFrames)
                FIELD_DEF(txAbortRequests) FIELD_DEF(txMailboxWaits)
                    FIELD_DEF(rxBits) FIELD_DEF(txBits) FIELD_DEF(busLoad)
                        FIELD_DEF(txErrorCounter) FIELD_DEF(rxErrorCounter)
                            FIELD_DEF(lastErrorCode) FIELD_DEF(errorWarning)
                                FIELD_DEF(errorPassive) FIELD_DEF(busOff));
    }
};

}  // namespace Canbus

}  // namespace Boardcore
