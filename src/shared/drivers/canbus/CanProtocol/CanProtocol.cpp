/* Copyright (c) 2022 Skyward Experimental Rocketry
 * Author: Federico Mandelli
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

#include "CanProtocol.h"

using namespace miosix;

namespace Boardcore
{

namespace Canbus
{

CanProtocol::CanProtocol(CanbusDriver* can, MsgHandler onReceive,
                         miosix::Priority threadPriority)
    : can(can), onReceive(std::move(onReceive)), threadPriority(threadPriority)
{
}

bool CanProtocol::start()
{
    stopFlag = false;

    if (can == nullptr)
        return false;

    // Start sender (joinable thread)
    if (!sndStarted)
    {
        sndThread = miosix::Thread::create(
            sndLauncher, skywardStack(4 * 1024), threadPriority,
            reinterpret_cast<void*>(this), miosix::Thread::JOINABLE);

        if (sndThread != nullptr)
            sndStarted = true;
        else
            LOG_ERR(logger, "Could not start sender!");
    }

    // Start receiver
    if (!rcvStarted)
    {
        rcvThread = miosix::Thread::create(
            rcvLauncher, skywardStack(4 * 1024), threadPriority,
            reinterpret_cast<void*>(this), miosix::Thread::DETACHED);

        if (rcvThread != nullptr)
            rcvStarted = true;
        else
            LOG_ERR(logger, "Could not start receiver!");
    }

    if (sndStarted && rcvStarted)
        LOG_DEBUG(logger, "Sender and receiver started");

    return sndStarted && rcvStarted;
}

bool CanProtocol::isStarted() { return sndStarted && rcvStarted; }

void CanProtocol::stop()
{
    {
        miosix::Lock<miosix::Mutex> lock(outMutex);
        stopFlag = true;
        outCv.broadcast();  // Wake the sender if it is waiting for messages
    }

    // Wait for sender to stop
    sndThread->join();
}

bool CanProtocol::enqueueMsg(const CanMessage& msg)
{
    miosix::Lock<miosix::Mutex> lock(outMutex);

    if (msg.length == 0 || msg.length > MAX_FRAMES)
    {
        stats.txInvalidLength++;
        return false;
    }

    uint8_t level = std::min<uint8_t>(msg.getPriority(), NUM_QUEUES - 1);

    // When the buffer is full the new message is refused, the queued ones are
    // kept
    if (outQueues[level].isFull())
    {
        stats.txQueueFull++;
        return false;
    }

    outQueues[level].put(
        TxEntry{msg, miosix::getTime() + TX_TIMEOUT_NS[level]});
    stats.txQueueMaxDepth =
        std::max<uint32_t>(stats.txQueueMaxDepth, outQueues[level].count());
    outCv.signal();

    return true;
}

bool CanProtocol::addFilter(uint8_t src, uint64_t dst)
{
    if (src > 0xF || dst > 0xF)
        return false;

    // The filter mask will cover only the source and destination bits
    uint32_t mask = static_cast<uint32_t>(CanProtocolIdMask::SOURCE) |
                    static_cast<uint32_t>(CanProtocolIdMask::DESTINATION);

    uint32_t id =
        src << static_cast<uint8_t>(CanProtocolShiftInformation::SOURCE) |
        dst << static_cast<uint8_t>(CanProtocolShiftInformation::DESTINATION);

    Mask32FilterBank filterBank(id, mask, 1, 1, 0, 0, 0);

    if (can == nullptr)
        return false;
    else
        return can->addFilter(filterBank);
}

bool CanProtocol::sendMessage(const CanMessage& msg, long long deadlineNs)
{
    CanPacket packet    = {};
    uint32_t leftToSend = msg.length - 1;

    // Create the id for the first packet
    packet.ext = true;

    packet.id     = static_cast<uint32_t>(msg.id) |
                    ((static_cast<uint32_t>(0x3F) - leftToSend) &
                     static_cast<uint32_t>(CanProtocolIdMask::LEFT_TO_SEND));
    packet.length = byteForUint64(msg.payload[0]);

    // Splits payload[0] in the right number of bytes
    for (int i = 0; i < packet.length; i++)
        packet.data[i] = msg.payload[0] >> (8 * i);

    // Send the first packet
    if (can->send(packet, deadlineNs) == 0)
        return false;
    leftToSend--;

    // Prepare the remaining packets
    for (int i = 1; i < msg.length; i++)
    {
        packet.id =
            static_cast<uint32_t>(msg.id) |
            static_cast<uint32_t>(CanProtocolIdMask::FIRST_PACKET_FLAG) |
            ((static_cast<uint32_t>(0x3F) - leftToSend) &
             static_cast<uint32_t>(CanProtocolIdMask::LEFT_TO_SEND));
        packet.length = byteForUint64(msg.payload[i]);

        for (int k = 0; k < packet.length; k++)
            packet.data[k] = msg.payload[i] >> (8 * k);

        if (can->send(packet, deadlineNs) == 0)
            return false;
        leftToSend--;
    }

    return true;
}

bool CanProtocol::enqueueEvent(uint8_t priority, uint8_t primaryType,
                               uint8_t source, uint8_t destination,
                               uint8_t secondaryType, uint8_t eventId)
{
    return enqueueSimplePacket(priority, primaryType, source, destination,
                               secondaryType, eventId);
}

bool CanProtocol::enqueueSimplePacket(uint8_t priority, uint8_t primaryType,
                                      uint8_t source, uint8_t destination,
                                      uint8_t secondaryType, uint64_t payload)
{
    if (priority > 0xF || primaryType > 0x3F || source > 0xF ||
        destination > 0xF || secondaryType > 0xF)
    {
        return false;
    }

    CanMessage msg{};

    // Length set to a minumum of 1 even if there is no payload
    msg.length     = 1;
    msg.payload[0] = payload;

    // clang-format off
    msg.id =  priority      << static_cast<uint32_t>(CanProtocolShiftInformation::PRIORITY);
    msg.id |= primaryType   << static_cast<uint32_t>(CanProtocolShiftInformation::PRIMARY_TYPE);
    msg.id |= source        << static_cast<uint32_t>(CanProtocolShiftInformation::SOURCE);
    msg.id |= destination   << static_cast<uint32_t>(CanProtocolShiftInformation::DESTINATION);
    msg.id |= secondaryType << static_cast<uint32_t>(CanProtocolShiftInformation::SECONDARY_TYPE);
    // clang-format on

    return enqueueMsg(msg);
}

const CanMessage* CanProtocol::processPacket(const CanPacket& pkt)
{
    RxSlot& slot =
        rxSlots[(pkt.id & static_cast<uint32_t>(CanProtocolIdMask::SOURCE)) >>
                CanProtocolShiftInformation::SOURCE];
    CanMessage& msg = slot.msg;

    uint32_t info =
        pkt.id & static_cast<uint32_t>(CanProtocolIdMask::MESSAGE_INFORMATION);
    uint8_t left =
        0x3F -
        (pkt.id & static_cast<uint32_t>(CanProtocolIdMask::LEFT_TO_SEND));
    bool isFirst = (pkt.id & static_cast<uint32_t>(
                                 CanProtocolIdMask::FIRST_PACKET_FLAG)) == 0;

    uint64_t payload = 0;
    for (uint8_t i = 0; i < pkt.length && i < 8; i++)
        payload |= static_cast<uint64_t>(pkt.data[i]) << (i * 8);

    auto closeSlot = [&slot]()
    {
        slot.msg.id     = -1;
        slot.msg.length = 0;
        slot.nReceived  = 0;
    };

    // A message left open too long cannot be completed by later frames
    if (msg.id != -1 && pkt.timestamp - slot.lastTs > RX_SLOT_TIMEOUT_MS)
    {
        stats.rxTimeouts++;
        closeSlot();
    }

    if (isFirst)
    {
        // The message being reassembled will never be completed
        if (msg.id != -1)
            stats.rxIncomplete++;

        msg.id         = info;
        msg.length     = left + 1;
        slot.nReceived = 0;

        if (msg.length > MAX_FRAMES)
        {
            stats.rxInvalidLength++;
            closeSlot();
            return nullptr;
        }
    }
    else if (msg.id == -1)
    {
        stats.rxOrphanFrames++;
        return nullptr;
    }
    else if (info != static_cast<uint32_t>(msg.id))
    {
        // Frames of one source arrive in order: the open message is lost
        stats.rxOutOfSequence++;
        closeSlot();
        return nullptr;
    }

    uint8_t expected = msg.length - slot.nReceived - 1;
    if (left != expected)
    {
        // A CAN retransmission is identical to the last accepted frame
        if (slot.nReceived > 0 && left == expected + 1 &&
            payload == msg.payload[slot.nReceived - 1])
        {
            stats.rxDuplicates++;
            return nullptr;
        }

        stats.rxOutOfSequence++;
        closeSlot();
        return nullptr;
    }

    msg.payload[slot.nReceived++] = payload;
    slot.lastTs                   = pkt.timestamp;

    if (slot.nReceived < msg.length)
        return nullptr;

    rxCompleted = msg;
    closeSlot();
    return &rxCompleted;
}

CanProtocolStats CanProtocol::getStats()
{
    miosix::Lock<miosix::Mutex> lock(outMutex);
    return stats;
}

bool CanProtocol::popHighestPriority(TxEntry& entry)
{
    long long now = miosix::getTime();

    for (auto& queue : outQueues)
    {
        while (!queue.isEmpty())
        {
            entry = queue.pop();

            if (now < entry.deadlineNs)
                return true;

            // Too old: the bus was not available in time
            stats.txExpired++;
        }
    }

    return false;
}

void CanProtocol::runReceiver()
{
    while (!stopFlag)
    {
        // Wait for the next packet
        can->getRXBuffer().waitUntilNotEmpty();

        stats.rxBacklogMax =
            std::max<uint32_t>(stats.rxBacklogMax, can->getRXBuffer().count());

        if (can->getRXBuffer().isEmpty())
            continue;

        CanPacket pkt = can->getRXBuffer().pop().packet;

        const CanMessage* msg = processPacket(pkt);
        if (msg == nullptr)
            continue;

        long long start = miosix::getTime();
        onReceive(*msg);
        uint32_t elapsedUs =
            static_cast<uint32_t>((miosix::getTime() - start) / 1000);

        stats.rxHandlerMaxUs = std::max(stats.rxHandlerMaxUs, elapsedUs);
        stats.rxMessages++;
    }
}

void CanProtocol::runSender()
{
    TxEntry entry;

    while (!stopFlag)
    {
        {
            miosix::Lock<miosix::Mutex> lock(outMutex);

            while (!stopFlag && !popHighestPriority(entry))
            {
                // Frames that expire in the mailboxes are aborted, so that
                // they are not sent late when the bus comes back
                long long nextDeadline = can->abortExpiredTx();

                if (nextDeadline == CanbusDriver::NO_DEADLINE)
                    outCv.wait(lock);
                else
                    outCv.timedWait(lock, nextDeadline);
            }
        }

        if (stopFlag)
            break;

        if (sendMessage(entry.msg, entry.deadlineNs))
            stats.txMessages++;
        else
            stats.txExpired++;
    }
}

void CanProtocol::rcvLauncher(void* arg)
{
    reinterpret_cast<CanProtocol*>(arg)->runReceiver();
}

void CanProtocol::sndLauncher(void* arg)
{
    reinterpret_cast<CanProtocol*>(arg)->runSender();
}

uint8_t CanProtocol::byteForUint64(uint64_t number)
{
    uint8_t i;

    for (i = 1; i <= 8; i++)
    {
        number >>= 8;
        if (number == 0)
            return i;
    }

    return i;
}

}  // namespace Canbus

}  // namespace Boardcore
