/*
 * ============================================================================
 *  Msg_structs.h  --  IPC message formats and the radar shared-memory layout
 * ----------------------------------------------------------------------------
 *  Shared verbatim by all three processes (Lab4_ATC, ATC_Computer, Display).
 *  Keep the three copies in the project src/ folders identical; the helper
 *  scripts/sync_common.sh refreshes them from common/.
 * ============================================================================
 */
#pragma once

#include <atomic>
#include <array>
#include <cstdint>
#include <cstddef>

/* ===========================================================================
 * Message taxonomy
 * ---------------------------------------------------------------------------
 * ENTER_AIRSPACE / EXIT_AIRSPACE      aircraft  -> radar   (handoff in/out)
 * REQUEST_POSITION / POSITION_UPDATE  radar    <-> aircraft (SSR interrogation)
 * REQUEST_CHANGE_*                    comms     -> aircraft (controller order)
 * REQUEST_AUGMENTED_INFO              operator  -> computer (detailed readout)
 * CHANGE_TIME_CONSTRAINT_COLLISIONS   operator  -> computer (retune look-ahead)
 * COLLISION_DETECTED                  computer  -> display  (safety alarm)
 * EXIT                                operator  -> all      (clean shutdown)
 * ===========================================================================*/
enum class MessageType {
    ENTER_AIRSPACE,
    EXIT_AIRSPACE,
    POSITION_UPDATE,
    REQUEST_POSITION,
    REQUEST_CHANGE_OF_HEADING,
    REQUEST_CHANGE_POSITION,
    REQUEST_CHANGE_ALTITUDE,
    REQUEST_AUGMENTED_INFO,
    CHANGE_TIME_CONSTRAINT_COLLISIONS,
    EXIT,
    COLLISION_DETECTED
};

/* Surveillance record for one aircraft: exactly what the SSR transponder
 * returns (ID, position, velocity) and the unit stored in shared memory. */
typedef struct {
    int    id;
    double PositionX, PositionY, PositionZ, VelocityX, VelocityY, VelocityZ;
} msg_plane_info;

/* ---------------------------------------------------------------------------
 * Message  --  intra-process control message (radar <-> aircraft threads)
 * ---------------------------------------------------------------------------
 * NOTE ON `data` VERSUS `payload`
 * The lab template transported the position reply by putting a POINTER to the
 * aircraft's local msg_plane_info into `data`.  That is unsafe: the pointee
 * lives on the replying thread's stack and is destroyed as soon as MsgReply()
 * returns, so the radar dereferences a dangling pointer, and the pointer is
 * meaningless altogether once the peer is a different process with its own
 * address space.  `payload` therefore carries the record BY VALUE, which is
 * both correct within one process and correct across address spaces.  `data`
 * and `dataSize` are retained so the template's other call sites still
 * compile, but no code in this project dereferences `data`.
 * ------------------------------------------------------------------------- */
struct Message {
    bool           header;    /* false: intra-process, true: inter-process   */
    MessageType    type;
    int            planeID;
    void*          data;      /* legacy field - never dereferenced           */
    std::size_t    dataSize;
    msg_plane_info payload;   /* pointer-free transport of the SSR reply      */
};

/* Controller order: change the velocity vector (and optionally the altitude). */
typedef struct {
    int    ID;
    double VelocityX, VelocityY, VelocityZ;
    double altitude;
} msg_change_heading;

/* Controller order: reposition the aircraft. */
typedef struct {
    double x, y, z;
} msg_change_position;

/* ---------------------------------------------------------------------------
 * Inter-process message.  `data` is a fixed 256-byte inline buffer rather than
 * a pointer, precisely so that it survives crossing a process boundary.  The
 * Computer System packs an array of colliding ID pairs into it; the
 * Communication System packs a msg_change_heading or msg_change_position.
 * ------------------------------------------------------------------------- */
struct Message_inter_process {
    bool                   header;   /* always true for this type            */
    MessageType            type;
    int                    planeID;
    std::array<char, 256>  data;
    std::size_t            dataSize;
};

/* One predicted loss of separation, as published to the Display. */
struct CollisionPair {
    int    idA;
    int    idB;
    double timeToViolation;  /* seconds from now; 0.0 == already violating   */
    double horizontalGap;    /* max(|dx|,|dy|) at the moment of violation    */
    double verticalGap;      /* |dz| at the moment of violation              */
};

/* ===========================================================================
 * SharedMemory  --  the radar picture, written by Radar, read by everyone
 * ---------------------------------------------------------------------------
 * Single writer (Radar), multiple readers (Computer System, Display).
 *
 * `seq` implements a seqlock so that a reader never observes a half-written
 * sweep: the writer makes `seq` odd before touching the payload and even again
 * afterwards.  A reader samples `seq`, copies, then resamples; if either
 * sample is odd or the two differ, the snapshot was torn and the reader simply
 * retries.  Readers are therefore wait-free and, critically, the writer -- a
 * hard periodic task -- never blocks behind a reader.
 *
 * The first five members keep the names and meanings of the lab template so
 * that template code continues to compile unchanged.
 * ===========================================================================*/
struct SharedMemory {
    msg_plane_info      plane_data[100];
    int                 count;       /* number of valid entries in plane_data */
    std::atomic<bool>   is_empty;    /* true when the sector holds no traffic */
    bool                start;       /* set once the first sweep is published */
    std::uint64_t       timestamp;   /* simulation tick of the latest sweep   */

    /* --- extensions used by the Computer System and the Display ---------- */
    std::atomic<std::uint32_t> seq;  /* seqlock counter (even == stable)      */
    std::uint64_t       scan_count;      /* completed radar sweeps            */
    int                 total_entered;   /* cumulative handoffs into sector   */
    int                 total_exited;    /* cumulative handoffs out of sector */
    std::atomic<bool>   simulation_over; /* set when the last aircraft leaves */
};
