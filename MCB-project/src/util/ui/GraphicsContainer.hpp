#pragma once

#include <vector>

#include "util/ui/GraphicsObject.hpp"

class GraphicsContainer : public GraphicsObject {
public:
    int countNeedRedrawn() final {
        int r = 0;
        for (GraphicsObject* p : objects) {
            r += p->countNeedRedrawn();
        }
        return r;
    }

    GraphicsObject* getNext() final {
        GraphicsObject* r = nullptr;

        for (; countIndex < objects.size(); countIndex++) {
            if (r) break;
            r = objects.at(countIndex)->getNext();
            if(r) countIndex--;
        }

        return r;
    }

    int size() final {
        int r = 0;
        for (GraphicsObject* p : objects) {
            r += p->size();
        }
        return r;
    }

    void resetIteration() final {
        countIndex = 0;
        for (GraphicsObject* p : objects) {
            p->resetIteration();
        }
    }

    // The object must outlive this container.
    void addGraphicsObject(GraphicsObject* obj) { objects.push_back(obj); }

    void layerHasBeenCleared(int8_t layer) final {
        for (GraphicsObject* p : objects) {
            p->layerHasBeenCleared(layer);
        }
    }

    void allLayersCleared() final {
        for (GraphicsObject* p : objects) {
            p->allLayersCleared();
        }
    }

    void hide() final {
        for (GraphicsObject* p : objects) {
            p->hide();
        }
    }

    void show() final {
        for (GraphicsObject* p : objects) {
            p->show();
        }
    }

    void resetDrawMarks() final {
        for (GraphicsObject* p : objects) {
            p->resetDrawMarks();
        }
    }


private:
    std::vector<GraphicsObject*> objects;
};