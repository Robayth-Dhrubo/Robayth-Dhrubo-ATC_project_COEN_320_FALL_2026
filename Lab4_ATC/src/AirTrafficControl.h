/*
 * ============================================================================
 *  AirTrafficControl.h  --  loads the flight plan and owns the aircraft tasks
 * ----------------------------------------------------------------------------
 *  Each line of the input file is one aircraft:
 *      Time  ID  X  Y  Z  SpeedX  SpeedY  SpeedZ
 *  as specified in section 4 of the project description.
 * ============================================================================
 */
#ifndef AIRTRAFFICCONTROL_H
#define AIRTRAFFICCONTROL_H

#include "Aircraft.h"

#include <vector>
#include <string>

struct PlaneData {
    int    arrivaTime;
    int    id;
    double posX, posY, posZ;
    double speedX, speedY, speedZ;
};

class AirTrafficControl {
public:
    AirTrafficControl();
    ~AirTrafficControl();

    AirTrafficControl(const AirTrafficControl&)            = delete;
    AirTrafficControl& operator=(const AirTrafficControl&) = delete;

    /* Parse the flight plan. Returns the number of valid entries accepted.
     * Malformed lines, duplicate IDs and entries outside the sector are
     * reported and skipped rather than silently corrupting the simulation. */
    std::size_t readPlanesFromFile(const std::string& fileName);

    /* Create one Aircraft per entry and block until every aircraft thread has
     * terminated, i.e. until the sector is empty and no arrivals remain. */
    void startPlanes();

    bool areAllPlanesFinished() const;

    /* Ask every aircraft to retire, so startPlanes() returns promptly. */
    void requestShutdown();

    std::size_t plannedCount() const { return planeData.size(); }

    /* Worst observed position-update execution time across all aircraft. */
    double worstAircraftUpdateMs() const;

private:
    std::vector<Aircraft*> planes;
    std::vector<PlaneData> planeData;
    bool allPlanesFinished = false;
};

#endif /* AIRTRAFFICCONTROL_H */
