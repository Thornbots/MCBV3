#include "UISubsystem.hpp"

namespace subsystems {

uint32_t UISubsystem::currGraphicName = 0;
int8_t UISubsystem::currLayer = 1;

UISubsystem::UISubsystem(src::Drivers* drivers) : tap::control::Subsystem(drivers), drivers(drivers), refSerialTransmitter(drivers) {
    for(int i=0; i<NUM_LAYERS; i++)
        layersState[i] = 2;

    graphicsIndex=0;
}

uint32_t UISubsystem::getUnusedGraphicName() {
    if (currGraphicName > 0xffffff) {
        return currGraphicName;
    } else {
        return currGraphicName++;
    }
}

int8_t UISubsystem::getUnusedLayer() {
    if (currLayer > 9) {
        return -1;
    } else {
        return currLayer++;
    }
}

uint8_t* UISubsystem::formatGraphicName(uint8_t array[3], uint32_t name) {
    array[0] = static_cast<uint8_t>((name >> 16) & 0xff);
    array[1] = static_cast<uint8_t>((name >> 8) & 0xff);
    array[2] = static_cast<uint8_t>(name & 0xff);
    return array;
}

void UISubsystem::initialize() {
    drivers->commandScheduler.registerSubsystem(this);
}

void UISubsystem::refresh() {
    run();
}

bool UISubsystem::run() {
    if (!this->isRunning()) {
        restart();
    }

    // PT_WAIT_UNTIL, not PT_CALL, which would jump into a GNU statement expression.
    PT_BEGIN();
    // No new locals below: a protothread resumes by jumping past them. Use members.


    PT_WAIT_UNTIL(drivers->refSerial.getRefSerialReceivingData());

    needToClearAllLayers = true;
    layerToClear = -1;
    for (innerGraphicsIndex = 0; innerGraphicsIndex < NUM_LAYERS; innerGraphicsIndex++) {
        if(layersState[innerGraphicsIndex]==2){
            layerToClear = innerGraphicsIndex;
        }
        if(layersState[innerGraphicsIndex]==1){
            needToClearAllLayers = false;
        }
    }

    if(needToClearAllLayers){
        PT_WAIT_UNTIL(refSerialTransmitter.deleteGraphicLayer(RefSerialTransmitter::Tx::DELETE_ALL, 0).getState() <= modm::rf::NestingError);
        for (innerGraphicsIndex = 0; innerGraphicsIndex < NUM_LAYERS; innerGraphicsIndex++) {
            layersState[innerGraphicsIndex]=0;
        }
        if (topLevelContainer){
            topLevelContainer->allLayersCleared();
        }
    } else if(layerToClear!=-1){
        PT_WAIT_UNTIL(refSerialTransmitter.deleteGraphicLayer(RefSerialTransmitter::Tx::DELETE_GRAPHIC_LAYER, layerToClear).getState() <= modm::rf::NestingError);
        layersState[layerToClear]=0;
        if (topLevelContainer){
            topLevelContainer->layerHasBeenCleared(layerToClear);
        }
        needToClearAllLayers = true;
    }

    if(needToClearAllLayers){
         delayTimeout.restart(2 * RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&messageDel));
        PT_WAIT_UNTIL(delayTimeout.execute());

        graphicsIndex=0;
    }

    // Referee data can arrive before a draw command installs a container.
    PT_WAIT_UNTIL(topLevelContainer != nullptr);
    timesResetIteration = 0;
    topLevelContainer->resetDrawMarks();
    while (timesResetIteration<2) {
        nextGraphicsObject = topLevelContainer->getNext();

        if(!nextGraphicsObject){
            topLevelContainer->resetIteration();
            timesResetIteration++;
            continue;
        }

        if (nextGraphicsObject->isStringGraphic()) {
            nextGraphicsObject->configCharacterData(&messageCharacter);
            if(layersState[messageCharacter.graphicData.layer]==0) layersState[messageCharacter.graphicData.layer]=1;
            PT_WAIT_UNTIL(refSerialTransmitter.sendGraphic(&messageCharacter).getState() <= modm::rf::NestingError);
            delayTimeout.restart(2 * RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&messageCharacter));
            PT_WAIT_UNTIL(delayTimeout.execute());
        } else {
            nextGraphicsObject->markToDraw();
            objectsToSend[graphicsIndex++] = nextGraphicsObject;
            if (graphicsIndex == TARGET_NUM_OBJECTS) break;
        }
    }


    numToSend = graphicsIndex;
    if(numToSend==3 || numToSend==4){
        // A message holds 1, 2, 5 or 7 graphics: send that many and save the rest.
        numToSend=2;
    }
    if(numToSend==6){
        numToSend=5;
    }

    if (numToSend == 1) {
        objectsToSend[0]->configGraphicData(&message1.graphicData);
        if(layersState[message1.graphicData.layer]==0) layersState[message1.graphicData.layer]=1;
        PT_WAIT_UNTIL(refSerialTransmitter.sendGraphic(&message1).getState() <= modm::rf::NestingError);
        delayTimeout.restart(RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&message1));
    } else if (numToSend == 2) {
        for (innerGraphicsIndex = 0; innerGraphicsIndex < numToSend; innerGraphicsIndex++) {
            objectsToSend[innerGraphicsIndex]->configGraphicData(&message2.graphicData[innerGraphicsIndex]);
            if(layersState[message2.graphicData[innerGraphicsIndex].layer]==0) layersState[message2.graphicData[innerGraphicsIndex].layer]=1;
        }
        PT_WAIT_UNTIL(refSerialTransmitter.sendGraphic(&message2).getState() <= modm::rf::NestingError);
        delayTimeout.restart(RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&message2));
    } else if (numToSend == 5) {
        for (innerGraphicsIndex = 0; innerGraphicsIndex < numToSend; innerGraphicsIndex++) {
            objectsToSend[innerGraphicsIndex]->configGraphicData(&message5.graphicData[innerGraphicsIndex]);
            if(layersState[message5.graphicData[innerGraphicsIndex].layer]==0) layersState[message5.graphicData[innerGraphicsIndex].layer]=1;
        }
        PT_WAIT_UNTIL(refSerialTransmitter.sendGraphic(&message5).getState() <= modm::rf::NestingError);
        delayTimeout.restart(RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&message5));
    } else if (numToSend == 7) {
        for (innerGraphicsIndex = 0; innerGraphicsIndex < numToSend; innerGraphicsIndex++) {
            objectsToSend[innerGraphicsIndex]->configGraphicData(&message7.graphicData[innerGraphicsIndex]);
            if(layersState[message7.graphicData[innerGraphicsIndex].layer]==0) layersState[message7.graphicData[innerGraphicsIndex].layer]=1;
        }
        PT_WAIT_UNTIL(refSerialTransmitter.sendGraphic(&message7).getState() <= modm::rf::NestingError);
        delayTimeout.restart(RefSerialData::Tx::getWaitTimeAfterGraphicSendMs(&message7));
    }

    if (graphicsIndex == 4) {
        objectsToSend[0] = objectsToSend[2];
        objectsToSend[1] = objectsToSend[3];
        graphicsIndex = 2;
    } else if (graphicsIndex == 3 || graphicsIndex == 6) {
        objectsToSend[0] = objectsToSend[graphicsIndex-1];
        graphicsIndex = 1;
    } else {
        graphicsIndex = 0;
    }



    // Sending faster loses packets.
    if(numToSend>0)
        PT_WAIT_UNTIL(delayTimeout.execute());

    PT_END();
    restart();
}

void UISubsystem::setTopLevelContainer(GraphicsContainer* container) {

    if (container) {
        container->resetIteration();
    }
    topLevelContainer = container;

    for (innerGraphicsIndex = 0; innerGraphicsIndex < NUM_LAYERS; innerGraphicsIndex++) {
        layersState[innerGraphicsIndex]=2;
    }
}
}  // namespace subsystems
