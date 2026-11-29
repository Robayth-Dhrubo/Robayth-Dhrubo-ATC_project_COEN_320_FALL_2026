/*
 * ============================================================================
 *  Aircraft.cpp  --  periodic aircraft task and SSR transponder
 *  All "Coen320 lab task" items in the supplied template are completed below
 *  and tagged [Lab4 Task n] so they can be located quickly.
 * ============================================================================
 */
#include "Aircraft.h"
#include "ATCTimer.h"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <cstring>
#include <cmath>
#include <cerrno>

/* [Lab4 Task 0] Every IPC name carries the group prefix from ATCConfig.h so
 * that two teams sharing one QNX target cannot collide. */
static const char* RADAR_CHANNEL = ATC_RADAR_CHANNEL;

/* Name of this aircraft's own SSR channel: "<group>_plane<id>". */
static std::string planeChannelName(int id)
{
    std::ostringstream os;
    os << ATC_PLANE_CHANNEL_PREFIX << id;
    return os.str();
}

/* ------------------------------------------------------------------------- */
/*  Thread entry points                                                      */
/* ------------------------------------------------------------------------- */

void* updatePositionThread(void* arg)
{
    Aircraft* aircraft = static_cast<Aircraft*>(arg);
    return reinterpret_cast<void*>(static_cast<intptr_t>(aircraft->updatePosition()));
}

void* Aircraft::transponderEntry(void* arg)
{
    Aircraft* aircraft = static_cast<Aircraft*>(arg);
    return reinterpret_cast<void*>(static_cast<intptr_t>(aircraft->transponderLoop()));
}

/* ------------------------------------------------------------------------- */
/*  Construction                                                             */
/* ------------------------------------------------------------------------- */

Aircraft::Aircraft(int id, double x, double y, double z,
                   double sx, double sy, double sz, int t)
    : thread_id(),
      id(id), posX(x), posY(y), posZ(z),
      speedX(sx), speedY(sy), speedZ(sz),
      arrivalTime(t), message_id(-1), inAirspace(false), Radar_id(-1),
      Plane_channel(nullptr), transponder_id(),
      running(true), departed(false), transponderStarted(false),
      updateCount(0), worstUpdateMs(0.0)
{
    airspace = { AIRSPACE_X_MIN, AIRSPACE_X_MAX,
                 AIRSPACE_Y_MIN, AIRSPACE_Y_MAX,
                 AIRSPACE_Z_MIN, AIRSPACE_Z_MAX };

    /* [Lab4 Task 1] Create the periodic position-update worker.
     * Worker function   : updatePositionThread
     * Worker parameter  : (void*)this
     * Thread handle     : thread_id
     * The return code is checked and reported, as the template requires. */
    const int rc = pthread_create(&thread_id, nullptr, updatePositionThread,
                                  static_cast<void*>(this));
    if (rc != 0) {
        std::cerr << "Aircraft " << id << ": pthread_create failed: "
                  << std::strerror(rc) << "\n";
        running.store(false);
        departed.store(true);
    }
}

Aircraft::~Aircraft()
{
    running.store(false);
    if (transponderStarted.load())
        pthread_join(transponder_id, nullptr);
    if (Plane_channel) { name_detach(Plane_channel, 0); Plane_channel = nullptr; }
    if (Radar_id != -1) { name_close(Radar_id); Radar_id = -1; }
}

/* ------------------------------------------------------------------------- */
/*  Reporting                                                                */
/* ------------------------------------------------------------------------- */

void Aircraft::printInitialAircraftData() const
{
    std::cout << std::left << std::setw(7) << arrivalTime
              << std::setw(6) << id
              << std::setw(9) << static_cast<long>(posX)
              << std::setw(9) << static_cast<long>(posY)
              << std::setw(9) << static_cast<long>(posZ)
              << std::setw(8) << static_cast<long>(speedX)
              << std::setw(8) << static_cast<long>(speedY)
              << std::setw(8) << static_cast<long>(speedZ)
              << "\n";
}

void Aircraft::printAircraft() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    std::cout << "Aircraft " << id
              << " pos(" << posX << ", " << posY << ", " << posZ << ")"
              << " vel(" << speedX << ", " << speedY << ", " << speedZ << ")"
              << " FL" << static_cast<int>(posZ / 100.0 + 0.5) << "\n";
}

int Aircraft::getArrivalTime() { return arrivalTime; }
int Aircraft::getID()          { return id; }

msg_plane_info Aircraft::snapshot() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    msg_plane_info info;
    info.id        = id;
    info.PositionX = posX;  info.PositionY = posY;  info.PositionZ = posZ;
    info.VelocityX = speedX; info.VelocityY = speedY; info.VelocityZ = speedZ;
    return info;
}

/* ------------------------------------------------------------------------- */
/*  Controller orders                                                        */
/* ------------------------------------------------------------------------- */

/* The template wrote `if (Vx > 0) speedY = Vy;` for all three axes, so the x
 * component gated the y and z assignments and a negative component could
 * never be commanded. Each axis is now tested independently against the
 * ATC_KEEP sentinel, which also lets the operator retune one axis alone. */
void Aircraft::changeHeading(double Vx, double Vy, double Vz)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    if (Vx != ATC_KEEP) speedX = Vx;
    if (Vy != ATC_KEEP) speedY = Vy;
    if (Vz != ATC_KEEP) speedZ = Vz;
}

void Aircraft::changeAltitude(double z)
{
    if (z == ATC_KEEP) return;
    std::lock_guard<std::mutex> lock(stateMutex);
    if (z < airspace.lower_z_boundary) z = airspace.lower_z_boundary;
    if (z > airspace.upper_z_boundary) z = airspace.upper_z_boundary;
    posZ = z;
}

void Aircraft::changePosition(double x, double y, double z)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    if (x != ATC_KEEP) posX = x;
    if (y != ATC_KEEP) posY = y;
    if (z != ATC_KEEP) posZ = z;
}

/* ------------------------------------------------------------------------- */
/*  Flight dynamics                                                          */
/* ------------------------------------------------------------------------- */

void Aircraft::integrate()
{
    /* An aircraft "enters the considered area flying in a horizontal plane at
     * a constant velocity and maintains its speed and altitude unless directed
     * by the ATC to change", so one period of flight is a plain Euler step
     * with the period normalised to one second. */
    posX += speedX;
    posY += speedY;
    posZ += speedZ;
    ++updateCount;
}

bool Aircraft::outOfBounds() const
{
    return posX < airspace.lower_x_boundary || posX > airspace.upper_x_boundary ||
           posY < airspace.lower_y_boundary || posY > airspace.upper_y_boundary ||
           posZ < airspace.lower_z_boundary || posZ > airspace.upper_z_boundary;
}

/* ------------------------------------------------------------------------- */
/*  Message factories                                                        */
/* ------------------------------------------------------------------------- */

/* [Lab4 Task 2] Supplied by the template as the worked example. */
Message Aircraft::createEnterAirspaceMessage(int planeID)
{
    Message msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header   = false;                      /* intra-process message     */
    msg.type     = MessageType::ENTER_AIRSPACE;
    msg.planeID  = planeID;
    msg.data     = nullptr;
    msg.dataSize = 0;
    msg.payload  = snapshot();                 /* entry state, for the log  */
    return msg;
}

/* [Lab4 Task 3] */
Message Aircraft::createExitAirspaceMessage(int planeID)
{
    Message msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header   = false;
    msg.type     = MessageType::EXIT_AIRSPACE; /* correct message type      */
    msg.planeID  = planeID;                    /* the ID that was passed in */
    msg.data     = nullptr;
    msg.dataSize = 0;
    msg.payload  = snapshot();                 /* exit state, for the log   */
    return msg;
}

/* [Lab4 Task 4]
 * The template set `msg.data = (void*)&info`, a pointer to the caller's local
 * msg_plane_info. That record dies as soon as MsgReply() returns, so the Radar
 * dereferenced a dangling pointer, and the pointer would be meaningless to a
 * peer in another address space anyway. The record therefore travels BY VALUE
 * in msg.payload (see the note in Msg_structs.h). */
Message Aircraft::createPositionUpdateMessage(int planeID, const msg_plane_info& info)
{
    Message msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header   = false;
    msg.type     = MessageType::POSITION_UPDATE;
    msg.planeID  = planeID;
    msg.payload  = info;
    msg.data     = nullptr;
    msg.dataSize = sizeof(msg_plane_info);
    return msg;
}

/* ------------------------------------------------------------------------- */
/*  SSR transponder server                                                   */
/* ------------------------------------------------------------------------- */

int Aircraft::transponderLoop()
{
    atc_set_priority(PRIO_AIRCRAFT);

    /* Buffer sized for the largest message this channel can receive. */
    char buffer[sizeof(Message_inter_process) > sizeof(Message)
                ? sizeof(Message_inter_process) : sizeof(Message)];

    while (running.load()) {
        /* A bounded receive, so that tearing the channel down at shutdown can
         * never leave this thread blocked for ever. */
        const int rcvid = atc_MsgReceiveTimeout(Plane_channel->chid,
                                                buffer, sizeof(buffer), 250);
        if (rcvid < 0) continue;     /* timeout: re-test running and loop   */
        if (rcvid == 0) continue;    /* pulse: nothing to reply to          */

        /* The first byte of both message layouts is `header`: false marks a
         * periodic intra-process message, true an inter-process command. */
        const bool isInterProcess = (buffer[0] & 0x01) != 0;

        if (isInterProcess) {
            /* ---- sporadic: orders relayed by the Communication System --- */
            Message_inter_process* in =
                reinterpret_cast<Message_inter_process*>(buffer);

            int ack = id;
            switch (in->type) {
            case MessageType::REQUEST_CHANGE_OF_HEADING: {
                msg_change_heading order{};
                if (in->dataSize >= sizeof(order))
                    std::memcpy(&order, in->data.data(), sizeof(order));
                changeHeading(order.VelocityX, order.VelocityY, order.VelocityZ);
                if (order.altitude != ATC_KEEP && order.altitude > 0.0)
                    changeAltitude(order.altitude);
                std::cout << "[AC " << id << "] heading order accepted: v=("
                          << order.VelocityX << ", " << order.VelocityY << ", "
                          << order.VelocityZ << ")\n";
                break;
            }
            case MessageType::REQUEST_CHANGE_ALTITUDE: {
                msg_change_heading order{};
                if (in->dataSize >= sizeof(order))
                    std::memcpy(&order, in->data.data(), sizeof(order));
                changeAltitude(order.altitude);
                std::cout << "[AC " << id << "] altitude order accepted: "
                          << order.altitude << "\n";
                break;
            }
            case MessageType::REQUEST_CHANGE_POSITION: {
                msg_change_position order{};
                if (in->dataSize >= sizeof(order))
                    std::memcpy(&order, in->data.data(), sizeof(order));
                changePosition(order.x, order.y, order.z);
                std::cout << "[AC " << id << "] position order accepted: ("
                          << order.x << ", " << order.y << ", " << order.z << ")\n";
                break;
            }
            case MessageType::REQUEST_AUGMENTED_INFO: {
                /* Answer with the full state; the operator console renders it. */
                Message reply = createPositionUpdateMessage(id, snapshot());
                MsgReply(rcvid, 0, &reply, sizeof(reply));
                continue;
            }
            case MessageType::EXIT:
                running.store(false);
                break;
            default:
                ack = -1;            /* unsupported order                   */
                break;
            }
            MsgReply(rcvid, 0, &ack, sizeof(ack));
        } else {
            /* ---- periodic: SSR interrogation from the Radar ------------- */
            Message* in = reinterpret_cast<Message*>(buffer);

            if (in->type == MessageType::REQUEST_POSITION) {
                /* "answer the radar requests by sending its ID, speed, and
                 *  position every time the radar requests them" */
                const msg_plane_info positionData = snapshot();
                Message posUpdateMessage = createPositionUpdateMessage(id, positionData);
                MsgReply(rcvid, 0, &posUpdateMessage, sizeof(posUpdateMessage));
            } else {
                int ack = id;
                MsgReply(rcvid, 0, &ack, sizeof(ack));
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/*  Periodic position-update task                                            */
/* ------------------------------------------------------------------------- */

int Aircraft::updatePosition()
{
    atc_set_priority(PRIO_AIRCRAFT);

    ATCTimer timer(PERIOD_AIRCRAFT_MS / 1000, PERIOD_AIRCRAFT_MS % 1000);

    /* Hold at the gate until this aircraft's scheduled entry time. "Time: It
     * is the moment in time that this aircraft should appear within the
     * boundaries of the area." */
    int currentTime = 0;
    while (currentTime < arrivalTime) {
        if (!timer.waitTimer()) { departed.store(true); return EXIT_FAILURE; }
        ++currentTime;
    }

    /* ------------------------------------------------------------------ *
     * [Lab4 Task 0] Attach this aircraft's own SSR channel.
     * The channel is created BEFORE the ENTER_AIRSPACE handoff is sent: the
     * Radar may interrogate this aircraft on its very next sweep, and the
     * template's ordering (attach afterwards) left a window in which that
     * interrogation found no channel and the track was dropped.
     * ------------------------------------------------------------------ */
    const std::string id_str = planeChannelName(id);
    const char* ID = id_str.c_str();
    Plane_channel = name_attach(nullptr, ID, 0);
    if (Plane_channel == nullptr) {
        std::cerr << "Could not attach plane ID: " << ID << " to channel\n";
        departed.store(true);
        return EXIT_FAILURE;
    }

    /* Start the transponder so interrogations are answered immediately. */
    const int trc = pthread_create(&transponder_id, nullptr,
                                   &Aircraft::transponderEntry,
                                   static_cast<void*>(this));
    if (trc != 0) {
        std::cerr << "Aircraft " << id << ": transponder thread failed: "
                  << std::strerror(trc) << "\n";
        name_detach(Plane_channel, 0);
        Plane_channel = nullptr;
        departed.store(true);
        return EXIT_FAILURE;
    }
    transponderStarted.store(true);

    /* ************ HAND OFF INTO THE EN-ROUTE SECTOR ******************** *
     * [Lab4 Task 5] Open a connection to the Radar's named channel.
     * name_open() is retried briefly because an aircraft whose entry time is 0
     * can reach this point before the Radar thread has finished registering.
     * ------------------------------------------------------------------ */
    for (int attempt = 0; attempt < 50; ++attempt) {
        Radar_id = name_open(RADAR_CHANNEL, 0);
        if (Radar_id != -1) break;
        usleep(100000);                        /* 100 ms between attempts   */
    }
    if (Radar_id == -1) {
        perror("Error occurred while creating the channel with Radar");
        running.store(false);
        departed.store(true);
        return EXIT_FAILURE;
    }

    /* [Lab4 Task 6] Build the handoff message. */
    Message enterAirspaceMessage = createEnterAirspaceMessage(id);

    /* [Lab4 Task 7] Deliver it to the Radar and block until it replies. */
    int radarAck = 0;
    if (MsgSend(Radar_id, &enterAirspaceMessage, sizeof(enterAirspaceMessage),
                &radarAck, sizeof(radarAck)) == -1) {
        std::cout << "Failed to send enter message to Radar!\n";
        running.store(false);
        departed.store(true);
        return EXIT_FAILURE;
    }
    inAirspace = true;
    message_id = radarAck;

    std::cout << "[AC " << id << "] ENTERED sector at ("
              << static_cast<long>(posX) << ", " << static_cast<long>(posY)
              << ", " << static_cast<long>(posZ) << ")\n";

    /* ****************** PERIODIC POSITION UPDATE *********************** */
    while (running.load()) {
        if (!timer.waitTimer()) break;

        timer.tick();
        bool leaving = false;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            integrate();
            leaving = outOfBounds();
        }
        const double elapsed = timer.tock();
        if (elapsed > worstUpdateMs) worstUpdateMs = elapsed;

        if (leaving) {
            /* Hand off to the neighbouring TRACON and leave the sector. */
            Message exitAirspaceMessage = createExitAirspaceMessage(id);
            int ack = 0;
            if (MsgSend(Radar_id, &exitAirspaceMessage, sizeof(exitAirspaceMessage),
                        &ack, sizeof(ack)) == -1) {
                std::cout << "Failed to send exit message to Radar!\n";
            }
            std::cout << "[AC " << id << "] EXITED sector after "
                      << updateCount << " s\n";
            break;
        }
    }

    /* -------------------------- clean shutdown ------------------------- */
    inAirspace = false;
    running.store(false);

    if (transponderStarted.load()) {
        pthread_join(transponder_id, nullptr);
        transponderStarted.store(false);
    }
    if (Plane_channel) { name_detach(Plane_channel, 0); Plane_channel = nullptr; }
    if (Radar_id != -1) { name_close(Radar_id); Radar_id = -1; }

    departed.store(true);
    return 0;
}
