#pragma once
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/control/subsystem.hpp"

#include "drivers.hpp"
#include "LauncherHeat.hpp"

namespace subsystems
{

    
class IndexerSubsystem : public tap::control::Subsystem
{
    
private:
uint32_t lastShotTime = 0;
#if defined(SENTRY)
static constexpr uint32_t MIN_SHOT_INTERVAL_MS = kSentryShotIntervalMs;
#else
static constexpr uint32_t MIN_SHOT_INTERVAL_MS = 50;
#endif

int numShotsRemaining = 0; // -1 while indexing without a count
float shotsPerSecond = 0;
tap::arch::PeriodicMilliTimer timer;


bool autoUnjamTrigger(tap::motor::DjiMotor* unjamMotor);


protected:  
src::Drivers* drivers;
tap::motor::DjiMotor* motorIndexer;

bool isManualUnjamming = false;

bool isStopped = true;

virtual void finishInitialize() = 0;
virtual void finishRefresh() = 0;

void doAutoUnjam(tap::motor::DjiMotor* unjamMotor, tap::arch::MilliTimeout& timeoutUnjam, bool& isAutoUnjamming);


public:

IndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* index);

~IndexerSubsystem() {}

virtual void initialize();

virtual void refresh();

// These two return true if they shot immediately.
bool indexAtRate(float inputShotsPerSecond);

bool indexNShotsAtRate(float inputShotsPerSecond, int numShots);

void stopIndexingAtRate();

bool isDoneIndexingAtRate();

void stopIndex();


virtual void finishStopIndex() = 0; 


void idle();

void manualUnjam();



virtual bool tryShootOnce() = 0;

// Ignores heat: check heatAllowsShooting() first.
virtual void forceShootOnce() = 0; 


virtual bool isProjectileAtBeam();

bool refPoweringIndex();

bool isIndexOnline();

virtual float getEstHeatRatio() = 0;

virtual float getTotalNumBallsShot() = 0;

virtual bool heatAllowsShooting() = 0;

virtual bool canShoot();


int getMeasurement();


protected:

// Starts canShoot()'s cooldown; call it on every shot.
void justShot();

};
} //namespace subsystems
