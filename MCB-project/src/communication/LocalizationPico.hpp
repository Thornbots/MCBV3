#pragma once

#include "tap/architecture/clock.hpp"

#include "modm/architecture/interface/i2c_device.hpp"
#include "modm/math/geometry/angle.hpp"
#include "modm/processing/protothread/protothread.hpp"

#include "I2cTimeouts.hpp"

namespace communication {
template <class I2cMaster>
class LocalizationPico : public modm::I2cDevice<I2cMaster, 1>, public modm::pt::Protothread {
public:
    LocalizationPico() : modm::I2cDevice<I2cMaster, 1>(ADDRESS) {};

    bool run() {
        PT_BEGIN();
        while (true) {
            // modm refuses to attach an Error transaction until explicitly reset.
            this->transaction.resetState();
            buffer2[0] = uint8_t(static_cast<uint8_t>(odom_x));

            waitSinceMs = tap::arch::clock::getTimeMilliseconds();
            PT_WAIT_UNTIL(this->startWriteRead(buffer2, 1, (uint8_t*)buffer, sizeof(float)*4) || expired());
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
                lastSuccessMs = tap::arch::clock::getTimeMilliseconds();
                everSucceeded = true;

                odom_x = buffer[0]; 
                odom_y = buffer[1];
                odom_x_vel = buffer[2];
                odom_y_vel = buffer[3];
                

            
            }
        }
        PT_END();
    }
    float getX() { return (odom_x + offsetX); }
    float getY() { return (odom_y + offsetY); }  
    float getXVel() { return odom_x_vel; }  
    float getYVel() { return odom_y_vel; }  
    
    bool isFresh(uint32_t nowMs, uint32_t maxAgeMs) const {
        return everSucceeded && static_cast<uint32_t>(nowMs - lastSuccessMs) < maxAgeMs;
    }

    float offsetX = 0;
    float offsetY = 0;

    static constexpr uint32_t TRANSACTION_TIMEOUT_MS = PICO_READ_TIMEOUT_MS;

private:
    uint32_t waitSinceMs = 0;
    bool expired() const {
        return tap::arch::clock::getTimeMilliseconds() - waitSinceMs >= TRANSACTION_TIMEOUT_MS;
    }
    void requestRecovery() { I2cMaster::needsReinit = true; }
    uint32_t lastSuccessMs = 0;
    bool everSucceeded = false;
    float odom_x = 0;
    float odom_y = 0;
    float odom_x_vel = 0;
    float odom_y_vel = 0;

    static const uint8_t ADDRESS = 0x55;
    static const uint8_t ANGLE_ADDR = 0x55;

    float buffer[4]{};

    uint8_t buffer2[4];
    bool online = false;
};
}  // namespace communication