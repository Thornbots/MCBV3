#pragma once
#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/communication/serial/ref_serial_transmitter.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"

#include "modm/processing/protothread/protothread.hpp"
#include "util/ui/GraphicsContainer.hpp"

#include "drivers.hpp"

namespace subsystems {
using namespace tap::communication::serial;

class UISubsystem : public tap::control::Subsystem, ::modm::pt::Protothread {
public:
    using Color = RefSerialData::Tx::GraphicColor;
    static constexpr uint16_t SCREEN_WIDTH = 1920;                     // pixels, x=0 is left
    static constexpr uint16_t SCREEN_HEIGHT = 1080;                    // pixels, y=0 is bottom
    static constexpr uint16_t HALF_SCREEN_WIDTH = SCREEN_WIDTH / 2;
    static constexpr uint16_t HALF_SCREEN_HEIGHT = SCREEN_HEIGHT / 2;

private:
    src::Drivers* drivers;
    RefSerialTransmitter refSerialTransmitter;
    tap::arch::MilliTimeout delayTimeout;

    static uint32_t currGraphicName;
    static int8_t currLayer;

    bool needToClearAllLayers = true;
    int8_t timesResetIteration = 0;
    static constexpr int TARGET_NUM_OBJECTS = 7;  // the referee's largest message: do not raise
    GraphicsObject* objectsToSend[TARGET_NUM_OBJECTS];
    int8_t graphicsIndex = 0;
    int8_t innerGraphicsIndex = 0;
    int8_t numToSend = 0;
    int8_t layerToClear = 0;
    GraphicsObject* nextGraphicsObject = nullptr;
    RefSerialData::Tx::DeleteGraphicLayerMessage messageDel;
    RefSerialData::Tx::Graphic1Message message1;
    RefSerialData::Tx::Graphic2Message message2;
    RefSerialData::Tx::Graphic5Message message5;
    RefSerialData::Tx::Graphic7Message message7;
    RefSerialData::Tx::GraphicCharacterMessage messageCharacter;

    GraphicsContainer* topLevelContainer = nullptr;

    static constexpr int NUM_LAYERS = 10;
    int layersState[NUM_LAYERS]; // 0 clear, 1 not clear, 2 needs clearing

public:
    UISubsystem(src::Drivers* drivers);
    ~UISubsystem() {}

    void initialize();

    void refresh() override;

    static uint32_t getUnusedGraphicName();

    // -1 if no layer is free.
    static int8_t getUnusedLayer();

    static void clearAndHideLayer(int8_t layer);

    static uint8_t* formatGraphicName(uint8_t array[3], uint32_t name);

    void setTopLevelContainer(GraphicsContainer* container);

    static void fixAngle(uint16_t* a) {
        *a %= 360;
    }

private:
    bool run();
};
}  // namespace subsystems