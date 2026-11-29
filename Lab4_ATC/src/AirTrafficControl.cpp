/* AirTrafficControl.cpp -- flight-plan ingest and aircraft task lifecycle. */
#include "AirTrafficControl.h"
#include "ATCConfig.h"

#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <set>

AirTrafficControl::AirTrafficControl()  {}

AirTrafficControl::~AirTrafficControl()
{
    for (Aircraft* p : planes) delete p;
    planes.clear();
}

std::size_t AirTrafficControl::readPlanesFromFile(const std::string& fileName)
{
    std::ifstream file(fileName);
    if (!file.is_open()) {
        std::cerr << "Error opening file: " << fileName << std::endl;
        return 0;
    }

    std::set<int> seenIds;
    std::string   line;
    std::size_t   lineNo = 0;

    while (std::getline(file, line)) {
        ++lineNo;

        /* Skip blank lines and '#' comments so the sample data sets can be
         * self-documenting. */
        const std::size_t firstNonSpace = line.find_first_not_of(" \t\r\n");
        if (firstNonSpace == std::string::npos)      continue;
        if (line[firstNonSpace] == '#')              continue;

        std::stringstream ss(line);
        PlaneData data{};
        ss >> data.arrivaTime >> data.id >> data.posX >> data.posY >> data.posZ
           >> data.speedX >> data.speedY >> data.speedZ;

        if (ss.fail()) {
            std::cerr << "Error parsing line " << lineNo << ": " << line << std::endl;
            continue;
        }
        if (data.arrivaTime < 0) {
            std::cerr << "Line " << lineNo << ": negative entry time, skipped\n";
            continue;
        }
        if (!seenIds.insert(data.id).second) {
            /* Two aircraft sharing an ID would also share an SSR channel name,
             * so the radar could never tell them apart. */
            std::cerr << "Line " << lineNo << ": duplicate aircraft ID "
                      << data.id << ", skipped\n";
            continue;
        }
        if (data.posX < AIRSPACE_X_MIN || data.posX > AIRSPACE_X_MAX ||
            data.posY < AIRSPACE_Y_MIN || data.posY > AIRSPACE_Y_MAX ||
            data.posZ < AIRSPACE_Z_MIN || data.posZ > AIRSPACE_Z_MAX) {
            std::cerr << "Line " << lineNo << ": aircraft " << data.id
                      << " starts outside the sector, skipped\n";
            continue;
        }
        if (data.speedX == 0.0 && data.speedY == 0.0 && data.speedZ == 0.0) {
            std::cerr << "Line " << lineNo << ": aircraft " << data.id
                      << " is stationary and would never leave, skipped\n";
            continue;
        }

        planeData.push_back(data);
    }
    file.close();

    std::cout << "\nFlight plan loaded from " << fileName << " ("
              << planeData.size() << " aircraft)\n";
    std::cout << std::left
              << std::setw(7) << "ENTRY" << std::setw(6)  << "ID"
              << std::setw(9) << "X"     << std::setw(9)  << "Y"
              << std::setw(9) << "Z"     << std::setw(8)  << "VX"
              << std::setw(8) << "VY"    << std::setw(8)  << "VZ" << "\n";
    std::cout << std::string(64, '-') << "\n";

    return planeData.size();
}

void AirTrafficControl::startPlanes()
{
    for (const auto& data : planeData) {
        Aircraft* plane = new Aircraft(data.id, data.posX, data.posY, data.posZ,
                                       data.speedX, data.speedY, data.speedZ,
                                       data.arrivaTime);
        plane->printInitialAircraftData();
        planes.push_back(plane);
    }
    std::cout << std::string(64, '-') << "\n\n";

    /* Block until every aircraft has left the sector. */
    for (Aircraft* plane : planes) {
        if (pthread_join(plane->thread_id, nullptr) != 0) {
            std::cerr << "Error: pthread_join failed for Aircraft "
                      << plane->getID() << std::endl;
            /* A join failure is reported but does not abort the process: the
             * remaining aircraft still have to be drained and the shared
             * memory still has to be released. The template called exit(1)
             * here, which skipped every destructor and left the shared-memory
             * object and the registered channels behind on the target. */
            continue;
        }
    }
    allPlanesFinished = true;
    std::cout << "\nAll aircraft have finished their tasks and are no longer active.\n";
}

bool AirTrafficControl::areAllPlanesFinished() const { return allPlanesFinished; }

void AirTrafficControl::requestShutdown()
{
    for (Aircraft* p : planes) p->requestStop();
}

double AirTrafficControl::worstAircraftUpdateMs() const
{
    double worst = 0.0;
    for (const Aircraft* p : planes)
        if (p->worstCaseUpdateMs() > worst) worst = p->worstCaseUpdateMs();
    return worst;
}
