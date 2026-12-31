#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsObject.hpp"

using namespace tap::communication::serial;
using namespace subsystems;

class AtomicGraphicsObject : public GraphicsObject {
public:
    AtomicGraphicsObject(RefSerialData::Tx::GraphicColor color) : color(color) { UISubsystem::formatGraphicName(graphicNameArray, UISubsystem::getUnusedGraphicName()); }

    int countNeedRedrawn() final { return needsRedrawn(); }

    virtual bool needsRedrawn() = 0;

    GraphicsObject* getNext() final {
        if (countIndex == 0 && !markedToDraw && (isHidden!=wasHidden || layer!=prevLayer || needsRedrawn())) {
            countIndex = 1;
            return this;
        }
        return nullptr;
    }

    int size() final {
        return 1;
    }

    virtual void finishConfigGraphicData(RefSerialData::Tx::GraphicData* graphicData) = 0;

    void configGraphicData(RefSerialData::Tx::GraphicData* graphicData) final {
        RefSerialTransmitter::configGraphicGenerics(
            graphicData,
            graphicNameArray,
            getNextOperation(),
            layer<0 ? 0 : layer, // getUnusedLayer() may return -1
            color);
        wasHidden = isHidden;
        prevLayer = layer;
        finishConfigGraphicData(graphicData);
    }

    void resetIteration() final { countIndex = 0; }

    void layerHasBeenCleared(int8_t clearedLayer) final {
        if(clearedLayer==layer)
            wasHidden = true;
    }

    void allLayersCleared() final {
        wasHidden = true;
    }

    RefSerialData::Tx::GraphicColor color;

    void hide() final {
        isHidden = true;
    }

    void show() final {
        isHidden = false;
    }

    void resetDrawMarks() final {
        markedToDraw = false;
    }

    void markToDraw() final {
        markedToDraw = true;
    }

private:
    RefSerialData::Tx::GraphicOperation getNextOperation() {
        if(isHidden){
            return RefSerialData::Tx::GraphicOperation::GRAPHIC_DELETE;
        } else {
            if(wasHidden)
                return RefSerialData::Tx::GraphicOperation::GRAPHIC_ADD;
            else
                return RefSerialData::Tx::GraphicOperation::GRAPHIC_MODIFY;
        }
    }

protected:
    bool isHidden = false;
    bool wasHidden = true;
    bool markedToDraw = false;

    uint8_t graphicNameArray[3];
    int8_t layer = 0;

private:
    int8_t prevLayer = -2;
};