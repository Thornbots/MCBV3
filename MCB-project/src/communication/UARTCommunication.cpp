#include "UARTCommunication.hpp"

#include "tap/architecture/clock.hpp"
#include <cstring>

namespace communication {
UARTCommunication::UARTCommunication(tap::Drivers* drivers, tap::communication::serial::Uart::UartPort _port, bool isRxCRCEnforcementEnabled)
    : DJISerial(drivers, _port, isRxCRCEnforcementEnabled),
      hasNewData(false),
      port(_port) {
    // Good practice
    memset(&mostRecentMessage, 0, sizeof(uartMsg));
    // Initial time
    lastReceivedTime = getCurrentTime();
}

UARTCommunication::outgoingDataFrame::outgoingDataFrame(uint16_t len, uint16_t msgType, const uint8_t* dataToBeSent) {
    head = SERIAL_HEAD_BYTE;
    dataLen = len;
    messageType = msgType;
    seqNumber = 0;

    if (dataLen != 0) std::memcpy(data, dataToBeSent, dataLen);

    // CRC8 covers fixed header fields only
    crc8 = tap::algorithms::calculateCRC8(reinterpret_cast<uint8_t*>(this), CRC8_COVERAGE);

    // CRC16 covers header + payload
    const size_t crc16Coverage = HEADER_SIZE + dataLen;

    uint16_t crc16 = tap::algorithms::calculateCRC16(reinterpret_cast<uint8_t*>(this), crc16Coverage);

    data[dataLen] = crc16 & 0xFF;
    data[dataLen + 1] = crc16 >> 8;
}

void UARTCommunication::messageReceiveCallback(const ReceivedSerialMessage& completeMessage) {
    if (completeMessage.header.dataLength == 0 || completeMessage.header.dataLength > SERIAL_RX_BUFF_SIZE) return;
    if (messageHandler != nullptr &&
        messageHandler(messageContext, completeMessage.messageType, completeMessage.data,
                       completeMessage.header.dataLength, getCurrentTime())) {
        lastReceivedTime = getCurrentTime();
        return;
    }
    if (completeMessage.messageType == 5 && pingHandler != nullptr) {
        if (completeMessage.header.dataLength == 1)
            pingHandler(pingContext, completeMessage.data[0], getCurrentTime());
        lastReceivedTime = getCurrentTime();
        return;
    }
    mostRecentMessage.messageType = completeMessage.messageType;
    mailboxReceivedTime = getCurrentTime();
    mostRecentMessage.dataLength = completeMessage.header.dataLength;
    memcpy((void*)mostRecentMessage.data, completeMessage.data, completeMessage.header.dataLength);
    hasNewData = true;
    lastReceivedTime = getCurrentTime();
}

// Will we constantly receive data in a stream?
void UARTCommunication::update() {
    updateSerial();

    if ((getCurrentTime() - lastReceivedTime) > CONNECTION_TIMEOUT) {
        hasNewData = false;
    }
}

const UARTCommunication::uartMsg UARTCommunication::getLastMsg() { return mostRecentMessage; }

bool UARTCommunication::sendMsg(uint8_t* dataToBeSent, uint16_t messageType, uint16_t dataLen) {
    // Update the timestamp before sending.
    // output.timestamp = getCurrentTime();
    if (dataLen > SERIAL_RX_BUFF_SIZE) {
        // RAISE_ERROR(drivers, "received message length longer than allowed max");
        return false;
    }
    outgoingDataFrame msg(dataLen, messageType, dataToBeSent);

    const size_t frameLen = HEADER_SIZE +        // everything before data
                            dataLen +            // payload
                            CRC16_TRAILER_SIZE;  // CRC16

    frameStartUs = tap::arch::clock::getTimeMicroseconds();
    lastFrameBytes = frameLen;  // Also guard partial/failed writes conservatively.
    int bytesWritten = drivers->uart.write(port, reinterpret_cast<uint8_t*>(&msg), frameLen);

    return bytesWritten == static_cast<int>(frameLen);
}

bool UARTCommunication::isWireIdle() {
    if (!isFinishedWriting()) return false;
    const uint32_t now = tap::arch::clock::getTimeMicroseconds();
    if (static_cast<uint32_t>(now - frameStartUs) < wireTimeUs(lastFrameBytes)) return false;
#ifdef PLATFORM_HOSTED
    return true; // Hosted UART has no shift register; model its full wire airtime above.
#else
    using namespace modm::platform;
    switch (port) {
        case tap::communication::serial::Uart::UartPort::Uart1:
            return UsartHal1::getInterruptFlags().any(UsartHal1::InterruptFlag::TxComplete);
        case tap::communication::serial::Uart::UartPort::Uart3:
            return UsartHal3::getInterruptFlags().any(UsartHal3::InterruptFlag::TxComplete);
        case tap::communication::serial::Uart::UartPort::Uart6:
            return UsartHal6::getInterruptFlags().any(UsartHal6::InterruptFlag::TxComplete);
        default: return false;
    }
#endif
}

bool UARTCommunication::isConnected() const { return ((getCurrentTime() - lastReceivedTime) <= CONNECTION_TIMEOUT); }

void UARTCommunication::clearNewDataFlag() { hasNewData = false; }

uint32_t UARTCommunication::getCurrentTime() const {
    return tap::arch::clock::getTimeMilliseconds();
}

tap::communication::serial::Uart::UartPort UARTCommunication::getPort() const { return port; }
}  // namespace communication
