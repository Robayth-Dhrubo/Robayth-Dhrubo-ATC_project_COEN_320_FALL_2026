/*
 * ============================================================================
 *  Radar.h  --  primary and secondary surveillance radar
 * ----------------------------------------------------------------------------
 *  The Radar is the only writer of the shared airspace picture. It runs two
 *  threads:
 *
 *    Arrival_Departure  blocks in MsgReceive() on the Radar's named channel
 *                       and records ENTER_AIRSPACE / EXIT_AIRSPACE handoffs.
 *                       This is the PSR function: it learns which objects are
 *                       illuminated.
 *
 *    UpdatePosition      a periodic task released once per second. On each
 *                       sweep it interrogates every tracked aircraft and
 *                       republishes the picture into shared memory. This is
 *                       the SSR function: the transponders answer with flight
 *                       ID, flight level, speed and position.
 *
 *  Corrections to the supplied template, all exercised by the tests in the
 *  report:
 *
 *    - the member initialiser list now sets Radar_channel before either thread
 *      is created. The template assigned `Radar_channel = NULL` in the
 *      constructor BODY, i.e. after std::thread had already started
 *      ListenAirspaceArrivalAndDeparture(), so a name_attach() that had
 *      already succeeded was overwritten with NULL and shutdown then skipped
 *      name_detach();
 *    - the shared-memory segment is created before clearSharedMemory() is
 *      called, instead of dereferencing an uninitialised sharedMemPtr;
 *    - the double-buffer index is swapped once per sweep, after the sweep has
 *      been assembled. The template swapped it inside the per-aircraft loop,
 *      which published a buffer that was still being filled;
 *    - one connection per aircraft is cached for the lifetime of the track
 *      rather than opened and closed on every interrogation, which removes
 *      N connection setups per second from the sweep's execution time.
 * ============================================================================
 */
#ifndef RADAR_H
#define RADAR_H

#include <atomic>
#include <iostream>
#include <unordered_set>
#include <unordered_map>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <vector>
#include <sys/mman.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cstring>

#include "Aircraft.h"
#include "Msg_structs.h"
#include "ATCTimer.h"
#include "ATCConfig.h"

#define SHARED_MEMORY_SIZE sizeof(SharedMemory)

class Radar {
public:
    explicit Radar(const std::atomic<std::uint64_t>& tick_counter);
    ~Radar();

    Radar(const Radar&)            = delete;
    Radar& operator=(const Radar&) = delete;

    void ListenAirspaceArrivalAndDeparture();
    void ListenUpdatePosition();

    /* Shared-memory lifecycle (lab tasks 2.1 and 2.2). */
    void writeToSharedMemory();
    void clearSharedMemory();

    /* Called by main() once every aircraft thread has been joined, so the
     * downstream processes can terminate instead of polling for ever. */
    void markSimulationOver();

    /* Release both threads and tear the channel down. */
    void shutdown();

    /* Execution-time statistics for one radar sweep, for the report. */
    double bestSweepMs()  const { return sweepSamples ? bestMs  : 0.0; }
    double worstSweepMs() const { return worstMs; }
    double avgSweepMs()   const { return sweepSamples ? totalMs / sweepSamples : 0.0; }
    std::uint64_t sweeps() const { return sweepSamples; }
    std::uint64_t sweepOverruns() const { return overruns; }

private:
    void           addPlaneToAirspace(Message msg);
    void           removePlaneFromAirspace(int ID);
    void           pollAirspace();
    msg_plane_info getAircraftData(int id);

    /* Cached connection to one aircraft's SSR channel. */
    int  connectionFor(int planeID);
    void dropConnection(int planeID);

    bool initSharedMemory();

    std::vector<msg_plane_info>& getActiveBuffer();

    const std::atomic<std::uint64_t>& tick_counter_ref;
    std::unordered_set<int> planesInAirspace;

    std::thread Arrival_Departure;
    std::thread UpdatePosition;

    name_attach_t* Radar_channel;

    std::mutex airspaceMutex;
    std::mutex bufferSwitchMutex;

    std::vector<msg_plane_info> planesInAirspaceData[2];
    std::atomic<int>            activeBufferIndex;

    /* Connection cache, guarded by connMutex. */
    std::unordered_map<int, int> planeConnections;
    std::mutex                   connMutex;

    ATCTimer timer;

    SharedMemory* sharedMemPtr;
    bool          wasAirspaceEmpty;
    int           shm_fd;
    std::atomic<bool> stopThreads;

    int totalEntered;
    int totalExited;

    /* Sweep execution-time accumulators. */
    std::uint64_t sweepSamples;
    double        bestMs, worstMs, totalMs;
    std::uint64_t overruns;
};

#endif /* RADAR_H */
