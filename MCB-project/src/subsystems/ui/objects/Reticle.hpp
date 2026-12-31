#pragma once

#include <limits>

#include "tap/algorithms/math_user_utils.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/indexer/IndexerSubsystem.hpp"
#include "subsystems/jetson/JetsonSubsystemConstants.hpp"
#include "subsystems/ui/Projections.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "util/Vector2d.hpp"
#include "util/Vector3d.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"
#include "util/ui/GraphicsContainer.hpp"

using namespace tap::communication::serial;
using namespace subsystems;

class Reticle : public GraphicsContainer {
public:
    static constexpr float PANEL_WIDTH = 0.135;               // m; the wide panel is 0.230
    static constexpr float PANEL_HEIGHT = 0.05;              // m, lit strip only; the plate is 0.125 across its surface
    static constexpr float PANEL_ANGLE = 15 * PI / 180;       // rad from vertical
    static constexpr float AVERAGE_HEIGHT_OFF_GROUND = 0.18;  // m, panel centre

    // FOR_DISTANCE needs at least one entry.
    static constexpr int NUM_THINGS = 9;

#if defined(HERO)
    static constexpr float DISTANCES[NUM_THINGS] = {1, 2, 3, 5, 7, 9, 11, 12, 13};  // m, robot centre to panel centre
#else
    static constexpr float DISTANCES[NUM_THINGS] = {1, 2, 3, 5, 7, 9, 11, 12, 13};  // m, robot centre to panel centre
#endif

    static constexpr int NUM_COLORS = 1;
    static constexpr UISubsystem::Color COLORS[NUM_COLORS] = {UISubsystem::Color::GREEN};

    enum class ReticleDrawMode : uint8_t {
        RECTANGLES = 0,
        HORIZ_LINES = 1,
        VERT_LINES = 2,
        TRAPEZOIDS = 3,
        BOTH_LINES = 4,
    };

    enum class ReticleSolveMode : uint8_t {
        FOR_HEIGHT_OFF_GROUND = 0,  // pitch and DISTANCES to height
        FOR_PITCH = 1,              // AVERAGE_HEIGHT_OFF_GROUND and DISTANCES to pitch
        FOR_DISTANCE = 2,           // AVERAGE_HEIGHT_OFF_GROUND and pitch to distance
    };

    enum class ReticleSidedMode : uint8_t {
        LEFT = 0,
        RIGHT = 1,
        BOTH = 2,
        ALT = 3,
    };

private:
    ReticleDrawMode drawMode = ReticleDrawMode::VERT_LINES;
    ReticleSolveMode solveMode = ReticleSolveMode::FOR_DISTANCE; // B switches modes
    ReticleSidedMode sidedMode = ReticleSidedMode::BOTH;

    static constexpr int DIAGONAL_OFFSET = 50;

public:
    Reticle(tap::Drivers* drivers, GimbalSubsystem* gimbal, IndexerSubsystem* index) : drivers(drivers), gimbal(gimbal), index(index) {
        for (int i = 0; i < NUM_THINGS; i++) {
            rects[i].color = COLORS[i % NUM_COLORS];
            rectsContainer.addGraphicsObject(rects + i);
            for (int j = 0; j < NUM_LINES; j++) {
                lines[i][j].color = COLORS[i % NUM_COLORS];
                linesContainer.addGraphicsObject(&lines[i][j]);
            }
            forPitchLandingSpotsSolved[i] = false;
        }
        verticalLine.x1 = UISubsystem::HALF_SCREEN_WIDTH;
        verticalLine.x2 = UISubsystem::HALF_SCREEN_WIDTH;

        addGraphicsObject(&rectsContainer);
        addGraphicsObject(&linesContainer);
        addGraphicsObject(&verticalLine);
    }

    void setVerticalLineColor(UISubsystem::Color color){
        if(solveMode == ReticleSolveMode::FOR_DISTANCE){
            rects[0].color = color;
            for(int i=0; i<NUM_LINES; i++){
                lines[0][i].color = color;
            }
        } else {
            verticalLine.color = color;
        }
    }
    void setVerticalLineThickness(uint16_t thickness){
        if(solveMode == ReticleSolveMode::FOR_DISTANCE){
            rects[0].thickness = thickness;
            for(int i=0; i<NUM_LINES; i++){
                lines[0][i].thickness = thickness;
            }
        } else {
            verticalLine.thickness = thickness;
        }
    }

    void update() {
        bool b = drivers->remote.keyPressed(Remote::Key::B);
        if(prev && !b) {
            prev=false;
        }
        if(!prev && b){
            prev=true;
            solveMode = solveMode == ReticleSolveMode::FOR_DISTANCE ? ReticleSolveMode::FOR_PITCH : ReticleSolveMode::FOR_DISTANCE;
        }


        float pitch = gimbal->getPitchEncoderValue();

        #if defined(HERO)
            pitchValue._float = -pitch*100 + 100;
            pitchValue.calculateNumbers();
            pitchValue.x = UISubsystem::HALF_SCREEN_WIDTH - pitchValue.width/2;
        #endif

        ReticleSidedMode adjustedSidedMode = drawMode == ReticleDrawMode::TRAPEZOIDS ? ReticleSidedMode::BOTH : sidedMode;

        auto poweredColor = solveMode == ReticleSolveMode::FOR_DISTANCE ? COLORS[0] : UISubsystem::Color::WHITE;
        setVerticalLineColor(index->refPoweringIndex() ? poweredColor : UISubsystem::Color::PINK);
        bool canShoot = true;

        if (!index->isIndexOnline()) {
            setVerticalLineColor(UISubsystem::Color::PINK);
            canShoot = false;
        }

        if (!index->isProjectileAtBeam()) {
            setVerticalLineColor(UISubsystem::Color::BLACK);
            canShoot = false;
        }

        if (!index->heatAllowsShooting()) {
            setVerticalLineColor(UISubsystem::Color::YELLOW);
        }

        verticalLine.x1 = UISubsystem::HALF_SCREEN_WIDTH;
        verticalLine.x2 = UISubsystem::HALF_SCREEN_WIDTH;
        if (canShoot) {
            setVerticalLineThickness(1);
        } else {
            setVerticalLineThickness(10);
            verticalLine.x1 += DIAGONAL_OFFSET;
            verticalLine.x2 -= DIAGONAL_OFFSET;
        }

        for (int i = 0; i < NUM_THINGS; i++) {
            for (int j = 0; j < NUM_LINES; j++) {
                lines[i][j].hide();
            }
            rects[i].setHidden(drawMode == ReticleDrawMode::RECTANGLES);
        }
        verticalLine.setHidden(solveMode == ReticleSolveMode::FOR_DISTANCE);

        solvedForPitchLandingSpotThisCycle = false;
        int numThings = solveMode == ReticleSolveMode::FOR_DISTANCE ? 1 : NUM_THINGS;
        for (int i = 0; i < numThings; i++) {
            Vector3d landingSpot = calculateLandingSpot(&pitch, i, solveMode, AVERAGE_HEIGHT_OFF_GROUND);

            Vector2d r = project(landingSpot + panelEdges[0], pitch);
            Vector2d l = project(landingSpot + panelEdges[1], pitch);
            Vector2d t = project(landingSpot + panelEdges[2], pitch);
            Vector2d b = project(landingSpot + panelEdges[3], pitch);

            Vector2d rt = project(landingSpot + panelCorners[0], pitch);
            Vector2d rb = project(landingSpot + panelCorners[1], pitch);
            Vector2d lt = project(landingSpot + panelCorners[2], pitch);
            Vector2d lb = project(landingSpot + panelCorners[3], pitch);

            if (drawMode == ReticleDrawMode::RECTANGLES) {
                rects[i].x = l.getX();
                rects[i].width = r.getX() - l.getX();
                rects[i].y = b.getY();
                rects[i].height = t.getY() - b.getY();
            }
            if (drawMode == ReticleDrawMode::HORIZ_LINES || drawMode == ReticleDrawMode::BOTH_LINES) {
                lines[i][2].x1 = l.getX();
                lines[i][2].x2 = r.getX();
                lines[i][2].y1 = l.getY();
                lines[i][2].y2 = r.getY();

                lines[i][2].show();
            }
            bool drawVertLines = drawMode == ReticleDrawMode::VERT_LINES || drawMode == ReticleDrawMode::BOTH_LINES || drawMode == ReticleDrawMode::TRAPEZOIDS;
            if (drawVertLines) {
                lines[i][0].x1 = rt.getX();
                lines[i][0].y1 = rt.getY();
                lines[i][0].x2 = rb.getX();
                lines[i][0].y2 = rb.getY();

                lines[i][1].x1 = lt.getX();
                lines[i][1].y1 = lt.getY();
                lines[i][1].x2 = lb.getX();
                lines[i][1].y2 = lb.getY();

                bool showRight =
                    drawVertLines && (adjustedSidedMode == ReticleSidedMode::BOTH || adjustedSidedMode == ReticleSidedMode::RIGHT || (adjustedSidedMode == ReticleSidedMode::ALT && (i % 2)));
                bool showLeft =
                    drawVertLines && (adjustedSidedMode == ReticleSidedMode::BOTH || adjustedSidedMode == ReticleSidedMode::LEFT || (adjustedSidedMode == ReticleSidedMode::ALT && !(i % 2)));

                lines[i][0].setHidden(!showRight);
                lines[i][1].setHidden(!showLeft);
            }
            if (drawMode == ReticleDrawMode::TRAPEZOIDS) {
                lines[i][2].x1 = rt.getX();
                lines[i][2].y1 = rt.getY();
                lines[i][2].x2 = lt.getX();
                lines[i][2].y2 = lt.getY();

                lines[i][3].x1 = lb.getX();
                lines[i][3].y1 = lb.getY();
                lines[i][3].x2 = rb.getX();
                lines[i][3].y2 = rb.getY();

                lines[i][2].show();
                lines[i][3].show();
            }

            if (solvedForPitchLandingSpotThisCycle) {
                break;
            }
        }

        verticalLine.y1 = lines[0][0].y1;
        verticalLine.y2 = lines[numThings - 1][0].y2;
    }

private:
    tap::Drivers* drivers;
    GimbalSubsystem* gimbal;
    IndexerSubsystem* index;

    bool prev = false;

    Vector3d panelEdges[4] = {
        {PANEL_WIDTH / 2, 0, 0},                                                                     // right
        {-PANEL_WIDTH / 2, 0, 0},                                                                    // left
        {0, std::sin(PANEL_ANGLE) * PANEL_HEIGHT / 2, std::cos(PANEL_ANGLE) * PANEL_HEIGHT / 2},     // top
        {0, -std::sin(PANEL_ANGLE) * PANEL_HEIGHT / 2, -std::cos(PANEL_ANGLE) * PANEL_HEIGHT / 2}};  // bottom

    Vector3d panelCorners[4] = {
        panelEdges[0] + panelEdges[2],   // right top
        panelEdges[0] + panelEdges[3],   // right bottom
        panelEdges[1] + panelEdges[2],   // left top
        panelEdges[1] + panelEdges[3]};  // left bottom

    GraphicsContainer rectsContainer{};
    GraphicsContainer linesContainer{};

    static constexpr int NUM_LINES = 4;
    Line lines[NUM_THINGS][NUM_LINES];
    UnfilledRectangle rects[NUM_THINGS];
    Line verticalLine;

    #if defined(HERO)
        FloatGraphic pitchValue{UISubsystem::Color::PURPLISH_RED, 0.0f, UISubsystem::HALF_SCREEN_WIDTH, 630, 50, 6};
    #endif

    bool forPitchLandingSpotsSolved[NUM_THINGS];
    Vector3d forPitchLandingSpots[NUM_THINGS];
    float forPitchPitches[NUM_THINGS];
    bool solvedForPitchLandingSpotThisCycle = false;  // one solve per update(), to bound its time

    Vector2d project(Vector3d in, float pitch) {
        Vector3d temp;
        Vector3d temp2;

        temp = in.rotatePitch(pitch);
        temp2 = Projections::pivotSpaceToVtmSpace(temp);
        return Projections::vtmSpaceToScreenSpace(temp2);
    }


    // Pivot space, level with the ground.
    static void getInitials(Vector3d* initialPos, Vector3d* initialVelo, float pitch) {
        Vector3d temp{0, initialShotVelocity, 0};
        *initialVelo = temp.rotatePitch(-(pitch + Projections::SHOT_PITCH_DOWN_BIAS));
        *initialPos = {0, 0, 0};
        temp = Projections::barrelSpaceToPivotSpace(*initialPos);
        *initialPos = temp.rotatePitch(-pitch);
    }

    Vector3d calculateLandingSpot(float* pitch, int i, ReticleSolveMode inputSolveMode, float targetZ) {

        if (inputSolveMode == ReticleSolveMode::FOR_HEIGHT_OFF_GROUND) {
            return calculateLandingSpotForHeightOffGround(DISTANCES[i], *pitch);
        } else if (inputSolveMode == ReticleSolveMode::FOR_DISTANCE) {
            Vector3d initialPos;
            Vector3d initialVelo;
            getInitials(&initialPos, &initialVelo, *pitch);
            float changeInZ = targetZ - Projections::OFFSET_Z_ROBOT_TO_PITCH_PIVOT - initialPos.getZ();
            float distance = initialVelo.getY() * (initialVelo.getZ() + std::sqrt(-2 * tap::algorithms::ACCELERATION_GRAVITY * changeInZ + initialVelo.getZ() * initialVelo.getZ())) /
                             tap::algorithms::ACCELERATION_GRAVITY;
            return Vector3d{initialPos.getX(), distance, changeInZ};
        } else {
            if (forPitchLandingSpotsSolved[i]) {
                *pitch = forPitchPitches[i];
                return forPitchLandingSpots[i];
            }

            forPitchPitches[i] = solveForPitch(DISTANCES[i], targetZ);
            forPitchLandingSpots[i] = calculateLandingSpotForHeightOffGround(DISTANCES[i], forPitchPitches[i]);
            forPitchLandingSpotsSolved[i] = true;
            solvedForPitchLandingSpotThisCycle = true;
            *pitch = forPitchPitches[i];
            return forPitchLandingSpots[i];
        }
    }

    static Vector3d calculateLandingSpotForHeightOffGround(float distanceDownRange, float pitch) {
        const auto sample = aim::ballistic_height(distanceDownRange, pitch,
                                                  Projections::ballisticModel(initialShotVelocity));
        return {Projections::OFFSET_X_PITCH_PIVOT_TO_BARREL, distanceDownRange,
                sample ? sample->height : std::numeric_limits<float>::quiet_NaN()};
    }

public:
    static float solveForPitch(float distanceDownRange, float targetZ) {
        const auto solution = aim::solve_ballistic(distanceDownRange, targetZ,
                                                   Projections::ballisticModel(initialShotVelocity));
        return solution ? solution->pitch : std::numeric_limits<float>::quiet_NaN();
    }
};
