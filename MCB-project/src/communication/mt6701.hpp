#pragma once

#include "tap/architecture/clock.hpp"

#include "modm/architecture/interface/i2c_device.hpp"
#include "modm/math/geometry/angle.hpp"
#include "modm/processing/protothread/protothread.hpp"

#include "I2cTimeouts.hpp"

namespace communication {
template <class I2cMaster>
class MT6701 : public modm::I2cDevice<I2cMaster, 1>, public modm::pt::Protothread {
public:
    MT6701() : modm::I2cDevice<I2cMaster, 1>(ADDRESS) {};

    bool run() {
        PT_BEGIN();
        while (true) {
            // modm refuses to attach an Error transaction until explicitly reset.
            this->transaction.resetState();
            buffer[0] = uint8_t(ANGLE_ADDR);
            waitSinceMs = tap::arch::clock::getTimeMilliseconds();
            PT_WAIT_UNTIL(this->startWriteRead(buffer, 1, buffer, 1) || expired());
            if (expired()) {
                requestRecovery();
                PT_RESTART();
            }
            PT_WAIT_UNTIL(!this->isTransactionRunning() || expired());
            if (this->isTransactionRunning()) {
                requestRecovery();
                PT_RESTART();
            }

            if (this->wasTransactionSuccessful()) {
                pendingHighBits = static_cast<uint16_t>(buffer[0]) << 6;

                this->transaction.resetState();
                buffer[0] = uint8_t(ANGLE_ADDR) + 1;
                waitSinceMs = tap::arch::clock::getTimeMilliseconds();
                PT_WAIT_UNTIL(this->startWriteRead(buffer, 1, buffer, 1) || expired());
                if (expired()) {
                    requestRecovery();
                    PT_RESTART();
                }
                PT_WAIT_UNTIL(!this->isTransactionRunning() || expired());
                if (this->isTransactionRunning()) {
                    requestRecovery();
                    PT_RESTART();
                }

                if (this->wasTransactionSuccessful()) {
                    angle = pendingHighBits | (static_cast<uint16_t>(buffer[0]) >> 2);
                }
            }
        }
        PT_END();
    }
    // i dont like this but it kinda works for old read. NEED TO CHANGE
    // float getAngle() { return 0.0000457891f * angle * angle - 0.0361289286f * angle + 3.4231706783f; }
    float getAngle() {
        return getRawAngle() * (2.0f * static_cast<float>(M_PI)) / 16384.0f;
    }

    uint16_t getRawAngle() {
        if (angleInverted)
            return 16383 - angle; //range is 0-16383
        else
            return angle;
    }

    void setAngleInvertedTrue() { angleInverted = true; }
    void setAngleInvertedFalse() { angleInverted = false; }

    static constexpr uint32_t TRANSACTION_TIMEOUT_MS = ENCODER_READ_TIMEOUT_MS;

private:
    uint32_t waitSinceMs = 0;
    bool expired() const {
        return static_cast<uint32_t>(tap::arch::clock::getTimeMilliseconds() - waitSinceMs) >=
               TRANSACTION_TIMEOUT_MS;
    }
    void requestRecovery() { I2cMaster::needsReinit = true; }

    uint16_t angle = 0;
    uint16_t pendingHighBits = 0;

    static const uint8_t ADDRESS = 0x06;
    static const uint8_t ANGLE_ADDR = 0x03;

    uint8_t buffer[2];
    bool online = false;
    bool angleInverted = false;
};
}  // namespace communication