#pragma once
#ifdef MCB_HOSTED
#include "hosted/sensors.hpp"
namespace communication {
class I2CCommunication {
public:
    void initialize() {}
    void refresh() {}
    hosted::Encoder encoder;
    hosted::Pods odom;
};
}
#else
#include "tap/board/board.hpp"

#include "modm/architecture/interface/delay.hpp"
#include "modm/architecture/interface/i2c_device.hpp"
#include "modm/architecture/interface/register.hpp"
#include "modm/math/utils.hpp"
#include "modm/processing/protothread.hpp"
#include "modm/processing/resumable.hpp"

#include "mt6701.hpp"
#include "LocalizationPico.hpp"
#include "I2cRecovery.hpp"

#include <modm/math/units.hpp>

namespace communication {

class I2CCommunication {
public:
    inline void initialize() {
        releaseAndConnectBus();
    }

    void refresh() {
        recoveryGate.refresh(
            tap::arch::clock::getTimeMilliseconds(),
            []() {
                I2cMaster2::reset();
                releaseAndConnectBus();
            },
            [this]() { encoder.run(); },
            [this]() {
                #if defined(SENTRY)
                odom.run();
                #endif
            });
    }

    MT6701<I2cMaster2> encoder{};
    LocalizationPico<I2cMaster2> odom{};

private:
    static inline bool releaseAndConnectBus() {
        using Connector = modm::platform::GpioConnector<
            modm::platform::Peripheral::I2c2,
            Board::DigitalInPinPF0::Sda,
            Board::DigitalInPinPF1::Scl>;
        using Scl = Connector::GetSignal<modm::platform::Gpio::Signal::Scl>;
        using Sda = Connector::GetSignal<modm::platform::Gpio::Signal::Sda>;

        Connector::disconnect();
        Scl::configure(modm::platform::Gpio::InputType::PullUp);
        Sda::configure(modm::platform::Gpio::InputType::PullUp);
        // Preset ODR=1 before open-drain output so SDA stays released during clocks.
        Scl::set();
        Sda::set();
        Scl::setOutput(modm::platform::Gpio::OutputType::OpenDrain);
        Sda::setOutput(modm::platform::Gpio::OutputType::OpenDrain);

        auto waitSclHigh = []() -> bool {
            for (int w = 0; w < 5 && !Scl::read(); ++w) {
                modm::delay_us(5);
            }
            return Scl::read();
        };

        for (int i = 0; i < 9 && !Sda::read(); ++i) {
            Scl::reset();
            modm::delay_us(5);
            Scl::set();
            if (!waitSclHigh()) {
                break;
            }
            modm::delay_us(5);
        }
        // Emit explicit STOP before handing pins back to AF4; require SCL high before releasing SDA.
        Scl::reset();
        modm::delay_us(5);
        Sda::reset();
        modm::delay_us(5);
        Scl::set();
        const bool sclHigh = waitSclHigh();
        if (sclHigh) {
            modm::delay_us(5);
        }
        Sda::set();
        modm::delay_us(5);
        bool sdaHigh = Sda::read();
        for (int w = 0; w < 5 && !sdaHigh; ++w) {
            modm::delay_us(5);
            sdaHigh = Sda::read();
        }
        if (!sclHigh || !sdaHigh || !Scl::read()) {
            I2cMaster2::needsReinit = true;
            return false;
        }

        Connector::connect();
        I2cMaster2::sclSet_ = []() { Scl::set(); };
        I2cMaster2::sclReset_ = []() { Scl::reset(); };
        I2cMaster2::sdaSet_ = []() { Sda::set(); };
        I2cMaster2::sdaReset_ = []() { Sda::reset(); };
        I2cMaster2::readSda_ = []() -> bool { return Sda::read(); };
        I2cMaster2::initialize<Board::SystemClock, 400'000>();
        return true;
    }

    I2cRecoveryGate<I2cMaster2> recoveryGate{};
};
};  // namespace communication
#endif
