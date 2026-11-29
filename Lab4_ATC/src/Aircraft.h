/*
 * ============================================================================
 *  Aircraft.h  --  one aircraft under en-route control
 * ----------------------------------------------------------------------------
 *  Each aircraft is an independent periodic task, as the project requires:
 *  "Each aircraft shall be implemented as a periodic task (process or thread).
 *   It shall update its location every second, from its speed and previous
 *   location. It shall implement a function that will answer the radar
 *   requests by sending its ID, speed, and position every time the radar
 *   requests them."
 *
 *  Those are two different timing requirements, so the aircraft runs TWO
 *  threads:
 *
 *    thread_id        the periodic task proper. Released once per second by an
 *                     ATCTimer pulse, it integrates the position and performs
 *                     the sector boundary test.
 *
 *    transponder_id   the SSR transponder. It blocks in MsgReceive() on this
 *                     aircraft's own named channel and answers interrogations
 *                     from the Radar and orders from the Communication System
 *                     the moment they arrive.
 *
 *  The lab template served interrogations from inside the 1 Hz loop. That
 *  cannot work once there is more than one aircraft: the Radar blocks in
 *  MsgSend() until the aircraft happens to come round to its next receive, so
 *  a sequential sweep of N aircraft takes up to N seconds and the radar period
 *  is missed from the second aircraft onwards. Splitting the transponder into
 *  its own thread bounds the interrogation latency by a mutex hold time
 *  instead of by the aircraft's period, which is what makes the sweep time
 *  independent of the traffic load and the overload tests in the report
 *  meaningful.
 * ============================================================================
 */
#ifndef AIRCRAFT_H_
#define AIRCRAFT_H_

#include <iostream>
#include <atomic>
#include <mutex>
#include <pthread.h>

#include "ATCPlatform.h"
#include "ATCConfig.h"
#include "Msg_structs.h"

/* Boundaries of the controlled sector. */
typedef struct {
    int lower_x_boundary;
    int upper_x_boundary;
    int lower_y_boundary;
    int upper_y_boundary;
    int lower_z_boundary;
    int upper_z_boundary;
} airspace_struct;

class Aircraft {
public:
    Aircraft(int id, double x, double y, double z,
             double sx, double sy, double sz, int Arrivalt);
    ~Aircraft();

    Aircraft(const Aircraft&)            = delete;
    Aircraft& operator=(const Aircraft&) = delete;

    /* One tabular line of the initial flight plan. */
    void printInitialAircraftData() const;

    /* Current state, for debugging. */
    void printAircraft() const;

    /* Body of the periodic position-update task (runs on thread_id). */
    int updatePosition();

    int getArrivalTime();
    int getID();

    /* ---- controller orders, applied by the transponder thread ----------- */
    void changeHeading (double Vx, double Vy, double Vz);
    void changeAltitude(double z);
    void changePosition(double x, double y, double z);

    /* Atomic snapshot of the SSR reply payload. */
    msg_plane_info snapshot() const;

    /* True once the aircraft has left the sector and its threads have ended. */
    bool hasDeparted() const { return departed.load(); }

    /* Ask this aircraft to retire at its next period boundary. Used for an
     * orderly shutdown on SIGINT/SIGTERM: without it the process would sit in
     * pthread_join() until every aircraft had flown out of the sector. */
    void requestStop() { running.store(false); }

    /* Worst-case observed execution time of one position update, in ms. */
    double worstCaseUpdateMs() const { return worstUpdateMs; }

    pthread_t thread_id;          /* periodic position-update task          */

private:
    /* Body of the SSR transponder server (runs on transponder_id). */
    int transponderLoop();
    static void* transponderEntry(void* arg);

    /* Integrate one period of flight. Caller must hold stateMutex. */
    void integrate();

    /* True when the aircraft has left the controlled volume. */
    bool outOfBounds() const;

    /* ---- message factories (lab tasks 2, 3, 4) ------------------------- */
    Message createEnterAirspaceMessage (int planeID);
    Message createExitAirspaceMessage  (int planeID);
    Message createPositionUpdateMessage(int planeID, const msg_plane_info& info);

    int    id;
    double posX, posY, posZ;
    double speedX, speedY, speedZ;
    int    arrivalTime;
    int    message_id;
    bool   inAirspace;
    int    Radar_id;                   /* connection to the Radar channel   */
    airspace_struct airspace;

    name_attach_t*    Plane_channel;   /* this aircraft's own SSR channel   */
    pthread_t         transponder_id;
    std::atomic<bool> running;         /* clears to stop the transponder    */
    std::atomic<bool> departed;
    std::atomic<bool> transponderStarted;

    /* Guards position and velocity: written by the periodic task and by
     * controller orders, read by the transponder. Held only for the few
     * assignments below, so it never delays an interrogation measurably. */
    mutable std::mutex stateMutex;

    std::uint32_t updateCount;
    double        worstUpdateMs;
};

#endif /* AIRCRAFT_H_ */
