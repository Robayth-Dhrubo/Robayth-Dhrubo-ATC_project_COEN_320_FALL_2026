/*
 * ============================================================================
 *  ATCConfig.h  --  Project-wide configuration
 *  COEN 320 - Introduction to Real-Time Systems - Fall 2026
 *  Simplified En-Route Air Traffic Monitoring and Control (ATC) System
 * ----------------------------------------------------------------------------
 *  Every IPC endpoint name in this system is prefixed with ATC_GROUP so that
 *  several teams can run their projects on the SAME shared QNX target (the
 *  Raspberry Pi 4 in the GCS lab) without their channels or shared-memory
 *  objects colliding.  This is the "Shared Resource Uniqueness" requirement in
 *  the Experiment 4-5 handout.
 *
 *  Override the prefix at build time if required:
 *      qcc -DATC_GROUP='"team7"' ...
 * ============================================================================
 */
#ifndef ATCCONFIG_H_
#define ATCCONFIG_H_

/* ---------------------------------------------------------------- identity */
#ifndef ATC_GROUP
#define ATC_GROUP "dhrubo"
#endif

/* ------------------------------------------------------------ IPC endpoints */
/* Radar registers this name; every aircraft and the operator console open it. */
#define ATC_RADAR_CHANNEL      ATC_GROUP "_Radar"
/* Each aircraft registers ATC_PLANE_CHANNEL_PREFIX + <plane id>. */
#define ATC_PLANE_CHANNEL_PREFIX ATC_GROUP "_plane"
/* The Display process registers this name; the Computer System sends alerts. */
#define ATC_DISPLAY_CHANNEL    ATC_GROUP "_display"
/* The Computer System registers this name; the Operator Console sends to it.  */
#define ATC_COMPUTER_CHANNEL   ATC_GROUP "_computer"
/* Radar's shared-memory object, read by the Computer System and the Display.  */
#define ATC_SHM_NAME           "/" ATC_GROUP "_radar_shared_mem"

/* --------------------------------------------------------------- airspace --
 * The controlled en-route sector is a 3-D rectangle whose floor is 15 000 ft
 * above sea level, 100 000 x 100 000 units in the horizontal plane and 25 000
 * units high, so the ceiling sits at 40 000 ft (project description, Fig. 2).
 */
#define AIRSPACE_X_MIN   0
#define AIRSPACE_X_MAX   100000
#define AIRSPACE_Y_MIN   0
#define AIRSPACE_Y_MAX   100000
#define AIRSPACE_Z_MIN   15000
#define AIRSPACE_Z_MAX   40000

/* ------------------------------------------------------ separation minima --
 * "An aircraft must have a distance no less than 1000 units in height and
 *  3000 units in width/length from another aircraft."
 *
 * Both minima must be breached SIMULTANEOUSLY for separation to be lost: an
 * aircraft 500 units above another is still legally separated if they are
 * 20 000 units apart horizontally.  The predicate is therefore a conjunction.
 */
#define SEPARATION_X     3000.0
#define SEPARATION_Y     3000.0
#define SEPARATION_Z     1000.0

/* Default look-ahead for the collision predictor, in seconds.  The project
 * requires the operator to be able to retune this at run time, which the
 * operator console does with CHANGE_TIME_CONSTRAINT_COLLISIONS. */
#define ALARM_LOOKAHEAD_S     180
#define DEFAULT_LOOKAHEAD_S   ALARM_LOOKAHEAD_S

/* --------------------------------------------------------- task parameters -
 * Periods in milliseconds.  Under rate-monotonic fixed-priority assignment the
 * shortest period gets the highest priority; see docs/SCHEDULABILITY.md for
 * the full feasibility analysis.
 *
 *   Task                      Period     QNX priority
 *   ------------------------   --------   ------------
 *   Aircraft position update    1000 ms        16
 *   Radar sweep                 1000 ms        18
 *   Collision prediction        1000 ms        20
 *   Operator console poll        500 ms        22
 *   Display plan view           5000 ms        12
 *   Airspace history log       30000 ms        10
 *
 * Ties on the period are broken by criticality so that a transient overload
 * degrades display fidelity before it degrades collision prediction.
 */
#define PERIOD_AIRCRAFT_MS    1000
#define PERIOD_RADAR_MS       1000
#define PERIOD_COMPUTER_MS    1000
#define PERIOD_OPERATOR_MS     500
#define PERIOD_DISPLAY_MS     5000
#define PERIOD_HISTORY_MS    30000

#define PRIO_OPERATOR   22
#define PRIO_COMPUTER   20
#define PRIO_RADAR      18
#define PRIO_AIRCRAFT   16
#define PRIO_DISPLAY    12
#define PRIO_HISTORY    10

/* --------------------------------------------------- order sentinel ------
 * A controller order carries one value per axis. ATC_KEEP in a field means
 * "leave this axis alone", so the operator can retune a single component
 * without having to restate the other two. It is defined here, once, because
 * the operator console builds the order in the ATC_Computer project and the
 * aircraft applies it in the Lab4_ATC project.
 */
#define ATC_KEEP (-1.0e308)

/* ------------------------------------------------------------------ limits */
#define MAX_PLANES_IN_SHM   100   /* size of SharedMemory::plane_data */

/* -------------------------------------------------------------- log files --
 * The project requires the airspace to be written to a history file every
 * 30 s and every operator request/command to be written to a log file.
 */
#define ATC_HISTORY_LOG   "airspace_history.log"
#define ATC_COMMAND_LOG   "operator_commands.log"

#endif /* ATCCONFIG_H_ */
