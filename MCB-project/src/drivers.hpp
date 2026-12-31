
/*
 * Copyright (c) 2020-2021 Thornbots
 *
 * This file is part of MCB.
 *
 * MCB is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * MCB is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with MCB.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef DRIVERS_HPP_
#define DRIVERS_HPP_

#include "tap/drivers.hpp"
#ifdef MCB_HOSTED
#include <cmath>
#include "hosted/sensors.hpp"
#endif

#include "communication/I2CCommunication.hpp"
#include "communication/UARTCommunication.hpp"

#include "util/RefWrapper.hpp"
#include "util/SentryBuzzer.hpp"
#include "util/HitTracker.hpp"
#include "util/ImuRecalibration.hpp"
#include "util/MappingMachine.hpp"
#ifdef MCB_CAN_BUS_HEALTH
#include "util/CanBusHealth.hpp"
#endif

#define PRINT(msg_to_send ...) ({\
    char str[BUFSIZ]; \
    sprintf(str, msg_to_send); \
    drivers->uart.sendMsg((uint8_t*)str, 2, strlen(str)); \
})

namespace src {
    
class Drivers : public tap::Drivers {
public:
    Drivers() : tap::Drivers(), uart(this, tap::communication::serial::Uart::Uart1, true) {
#ifdef SENTRY
        uart.setPingHandler(&mapping, [](void* context, uint8_t number, uint32_t now) {
            static_cast<MappingMachine*>(context)->receivePing(number, now);
        });
#endif
    }

    communication::I2CCommunication i2c;
    communication::UARTCommunication uart;
    ImuRecalibration recal;
    RefWrapper refWrapper{this};
    MappingMachine mapping;
#ifdef MCB_CAN_BUS_HEALTH
    CanBusHealth canHealth;
#endif
#ifdef SENTRY
    SentryBuzzer buzzer{&pwm};
    HitTracker hitTracker{this, &buzzer};
#else
    HitTracker hitTracker{this};
#endif

    
    void executeCalibration() {
        this->bmi088.requestCalibration();
    }


    
    void adc1_pa6_init() {
#ifndef PLATFORM_HOSTED
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
        RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;

        GPIOA->MODER |= (3U << (6 * 2));
        GPIOA->PUPDR &= ~(3U << (6 * 2));

        ADC->CCR &= ~(3U << 16);
        ADC->CCR |=  (1U << 16); // PCLK2 / 4

        ADC1->CR1 = 0;
        ADC1->CR2 = 0;

        ADC1->CR2 &= ~ADC_CR2_ALIGN;

        ADC1->CR2 &= ~ADC_CR2_CONT;

        ADC1->SMPR2 &= ~(7U << (6 * 3));
        ADC1->SMPR2 |=  (7U << (6 * 3));

        ADC1->SQR1 &= ~(0xF << 20);

        ADC1->SQR3 = 6;

        ADC1->CR2 |= ADC_CR2_ADON;

        // The ADC needs this delay and one discarded conversion after power-on.
        for (volatile int i = 0; i < 10000; i++);

        ADC1->CR2 |= ADC_CR2_SWSTART;
        while (!(ADC1->SR & ADC_SR_EOC));
        (void)ADC1->DR;
#endif
    }

    uint16_t adc1_pa6_read() {
#ifdef PLATFORM_HOSTED
        const float turns = -hosted::sensors.jointYaw / (2 * static_cast<float>(M_PI));
        return static_cast<uint16_t>(std::lround((turns - std::floor(turns)) * 4096)) % 4096;
#else
        ADC1->CR2 |= ADC_CR2_SWSTART;

        while (!(ADC1->SR & ADC_SR_EOC));

        return (uint16_t)ADC1->DR;
#endif
    }

};




}  // namespace src

#endif  // DRIVERS_HPP_
