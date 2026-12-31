#pragma once

#include <cstdint>
#include <cstring>

#include "tap/algorithms/crc.hpp"
#include "tap/communication/serial/dji_serial.hpp"
#include "tap/communication/serial/uart.hpp"
#include "tap/drivers.hpp"

namespace communication {

class UARTCommunication : public tap::communication::serial::DJISerial {
public:
    struct uartMsg {
        uint16_t messageType;
        uint16_t dataLength;
        uint8_t data[SERIAL_RX_BUFF_SIZE];
    } modm_packed;

    struct outgoingDataFrame {
        uint8_t head;
        uint16_t dataLen;
        uint8_t seqNumber;
        uint8_t crc8;
        uint16_t messageType;
        uint8_t data[SERIAL_RX_BUFF_SIZE + 2];
        
        outgoingDataFrame(uint16_t len, uint16_t msgType, const uint8_t* dataToBeSent);
    } modm_packed;
    

    UARTCommunication(tap::Drivers* drivers, tap::communication::serial::Uart::UartPort port, bool isRxCRCEnforcementEnabled);

    virtual ~UARTCommunication() = default;

    virtual void messageReceiveCallback(const ReceivedSerialMessage& completeMessage) override;

    void update();

    const uartMsg getLastMsg();

    void clearNewDataFlag();

    bool sendMsg(uint8_t* dataToBeSent, uint16_t messageType, uint16_t dataLen);

    bool isConnected() const;

    bool isWireIdle();
    static constexpr uint32_t wireTimeUs(size_t bytes) {
        return (bytes * 10ULL * 1000000U + UART_BAUD_RATE - 1U) / UART_BAUD_RATE;
    }

    bool isFinishedWriting() const { return drivers->uart.isWriteFinished(port); }

    inline bool hasNewMessage() { return hasNewData; }

    using PingHandler = void (*)(void*, uint8_t, uint32_t);
    // (context, message type, payload, length, receipt ms); returns true if it owns the type.
    using MessageHandler = bool (*)(void*, uint16_t, const uint8_t*, uint16_t, uint32_t);
    void setMessageHandler(void* context, MessageHandler handler) {
        messageContext = context;
        messageHandler = handler;
    }
    void setPingHandler(void* context, PingHandler handler) {
        pingContext = context;
        pingHandler = handler;
    }

    // ms since boot, wrapping at 2^32
    uint32_t getCurrentTime() const;

    uint32_t getLastReceivedTime() const { return mailboxReceivedTime; }

    tap::communication::serial::Uart::UartPort getPort() const;

private:
    void* pingContext = nullptr;
    PingHandler pingHandler = nullptr;
    void* messageContext = nullptr;
    MessageHandler messageHandler = nullptr;
    uint32_t frameStartUs = 0;
    size_t lastFrameBytes = 0;
    bool hasNewData;
    uint32_t lastReceivedTime;
    uint32_t mailboxReceivedTime = 0;

    uartMsg mostRecentMessage;

    const tap::communication::serial::Uart::UartPort port;

    static constexpr uint32_t CONNECTION_TIMEOUT = 1000;  // ms
    
    static constexpr size_t HEADER_SIZE = offsetof(outgoingDataFrame, data);
    static constexpr size_t CRC8_COVERAGE = offsetof(outgoingDataFrame, crc8);
    static constexpr size_t CRC16_TRAILER_SIZE = sizeof(uint16_t);
};

}  // namespace communication
