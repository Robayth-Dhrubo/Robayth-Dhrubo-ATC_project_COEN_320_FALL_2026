/*
 * ============================================================================
 *  ComputerSystem.h  --  collision prediction, alarms and logging
 * ----------------------------------------------------------------------------
 *  "Computer System: It is responsible for periodic computations to determine
 *   if there is any violation of the airspace separation constraint. It is
 *   also responsible for the alert/notification of such event to the operator.
 *   [...] Moreover, it will send to the Data Display the ID and position of the
 *   aircraft to be shown on the screen of the controller."
 *
 *  Three periodic tasks run in this process:
 *
 *    monitorThread         T = 1 s   reads the radar picture out of shared
 *                                    memory and predicts losses of separation
 *                                    over the operator's look-ahead window
 *    monitorOperatorInput  event     serves the operator console channel
 *                                    (look-ahead changes, augmented-info
 *                                    requests, orders to aircraft)
 *    historyThread         T = 30 s  appends the airspace to the history file
 *
 *  Reading shared memory uses the seqlock published by the Radar, so a sweep
 *  is never observed half-written and the Radar -- a hard periodic task --
 *  never blocks behind this process.
 * ============================================================================
 */
#ifndef COMPUTER_SYSTEM_H
#define COMPUTER_SYSTEM_H

#include <iostream>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <string>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ATCPlatform.h"
#include "ATCConfig.h"
#include "Msg_structs.h"
#include "CommunicationsSystem.h"

/* Separation minima, in the names the lab template used. */
const double CONSTRAINT_X = SEPARATION_X;
const double CONSTRAINT_Y = SEPARATION_Y;
const double CONSTRAINT_Z = SEPARATION_Z;

/* Outcome of examining one pair of aircraft. */
struct PairPrediction {
    bool   willViolate   = false;
    double timeToViolation = 0.0;   /* s from now; 0 == already violating   */
    double horizontalGap = 0.0;     /* max(|dx|,|dy|) at that instant       */
    double verticalGap   = 0.0;     /* |dz| at that instant                 */
};

class ComputerSystem {
public:
    ComputerSystem();
    ~ComputerSystem();

    ComputerSystem(const ComputerSystem&)            = delete;
    ComputerSystem& operator=(const ComputerSystem&) = delete;

    bool startMonitoring();
    void joinThread();
    void stop();

    /* Current look-ahead window, in seconds. */
    int  lookahead() const { return timeConstraintCollisionFreq.load(); }

    /* Execution-time statistics of the prediction task, for the report. */
    double bestCheckMs()  const { return checkSamples ? bestMs : 0.0; }
    double worstCheckMs() const { return worstMs; }
    double avgCheckMs()   const { return checkSamples ? totalMs / checkSamples : 0.0; }
    std::uint64_t checks() const { return checkSamples; }
    std::uint64_t alarmsRaised() const { return alarmCount; }

private:
    /* ---- periodic task bodies ------------------------------------------ */
    void monitorAirspace();
    void processMessage();          /* operator console server              */
    void historyLogger();           /* 30 s airspace history                */

    /* ---- shared memory ------------------------------------------------- */
    bool initializeSharedMemory();
    void cleanupSharedMemory();
    /* Tear-free snapshot of the current sweep. Returns false if no sweep has
     * been published yet. */
    bool readSnapshot(std::vector<msg_plane_info>& out, std::uint64_t& timestamp);

    /* ---- collision detection ------------------------------------------- */
    void checkCollision(std::uint64_t currentTime, std::vector<msg_plane_info> planes);
    /* True when these two aircraft lose separation inside the look-ahead. */
    bool checkAxes(msg_plane_info plane1, msg_plane_info plane2);
    /* The same test, reporting WHEN and by how much. */
    PairPrediction predictPair(const msg_plane_info& a, const msg_plane_info& b) const;
    bool sameSpeed(double speed1, double speed2);

    /* ---- outputs -------------------------------------------------------- */
    void sendCollisionToDisplay(const Message_inter_process& msg);
    void sendEventToDisplay(const std::string& text, int severity);
    void publishLookahead();
    /* These two take Message_inter_process rather than the template's
     * Message: an order relayed to an aircraft and a look-ahead change both
     * originate in another process (the operator console), so they must travel
     * in the layout whose payload is an inline buffer rather than a pointer. */
    void sendMessagesToComms(const Message_inter_process& msg);
    void handleTimeConstraintChange(const Message_inter_process& msg);

    /* Operator look-ahead n, changeable at run time: "The controller must be
     * able to change the parameter n at runtime to react to the degree of
     * congestion in the space." */
    std::atomic<int> timeConstraintCollisionFreq{DEFAULT_LOOKAHEAD_S};

    int           shm_fd;
    SharedMemory* shared_mem;

    std::thread monitorThread;
    std::thread monitorOperatorInput;
    std::thread historyThread;

    std::atomic<bool> running;
    std::atomic<bool> listen;

    name_attach_t* operatorChannel;

    CommunicationsSystem comms;

    /* Cached connection to the Display's alert channel. */
    int        displayConn;
    std::mutex displayMutex;

    /* Aircraft the operator asked to see in detail; -1 means none. */
    std::atomic<int> augmentedTarget{-1};

    /* Prediction-task execution-time accumulators. */
    std::uint64_t checkSamples;
    double        bestMs, worstMs, totalMs;
    std::uint64_t alarmCount;
};

#endif /* COMPUTER_SYSTEM_H */
