#pragma once

#include "tap/communication/serial/ref_serial_transmitter.hpp"

using namespace tap::communication::serial;

class GraphicsObject {
public:
    virtual int countNeedRedrawn() = 0;

    // Walks the container tree so each message takes the next 7 graphics and none starves.
    // Returns nullptr at the end, until resetIteration().
    virtual GraphicsObject* getNext() = 0;

    virtual void resetIteration() = 0;

    virtual int size() = 0;

    virtual void configGraphicData(RefSerialData::Tx::GraphicData*) {}
    virtual void configCharacterData(RefSerialData::Tx::GraphicCharacterMessage*) {}

    // After a clear, objects must send GRAPHIC_ADD, not GRAPHIC_MODIFY.
    virtual void layerHasBeenCleared(int8_t) = 0;
    virtual void allLayersCleared() = 0;

    // Strings go alone in a CharacterMessage, never in a group of 7.
    virtual bool isStringGraphic() { return false; }

    virtual void hide() = 0;

    virtual void show() = 0;

    void setHidden(bool hidden) {
        hidden ? hide() : show();
    }

    virtual void resetDrawMarks() = 0;
    virtual void markToDraw() {};

protected:
    u_int16_t countIndex = 0;
};