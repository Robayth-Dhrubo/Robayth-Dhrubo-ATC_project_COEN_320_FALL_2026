/*
 * ============================================================================
 *  ComputerSystem.cpp  --  separation monitoring and alarm generation
 *  Lab tasks 3.1 - 3.5 and the Task 4 server side are completed below.
 * ============================================================================
 */
#include "ComputerSystem.h"
#include "ATCTimer.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cerrno>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

/* [Task 3.1] The Display's channel name, taken from the single definition in
 * ATCConfig.h so the two processes cannot disagree about it. */
#define display_channel_name ATC_DISPLAY_CHANNEL

namespace {
constexpr double INF = std::numeric_limits<double>::infinity();

/* Window of time over which one axis is inside its separation minimum.
 *
 * Along a single axis the gap is g(t) = p + v*t, so |g(t)| < L is a linear
 * inequality whose solution set is an interval. With zero relative velocity
 * the axis is either always inside the minimum or never. Returning the
 * interval instead of sampling is what makes the prediction exact: a pair that
 * crosses the minimum between two one-second samples is still caught. */
bool axisWindow(double p, double v, double L, double& tlo, double& thi)
{
    const double eps = 1e-9;
    if (std::fabs(v) < eps) {
        if (std::fabs(p) < L) { tlo = -INF; thi = INF; return true; }
        return false;
    }
    double t1 = (-L - p) / v;
    double t2 = ( L - p) / v;
    if (t1 > t2) std::swap(t1, t2);
    tlo = t1; thi = t2;
    return true;
}
} /* namespace */

/* ------------------------------------------------------------------------- */
/*  Construction                                                             */
/* ------------------------------------------------------------------------- */

ComputerSystem::ComputerSystem()
    : shm_fd(-1), shared_mem(nullptr),
      running(false), listen(true),
      operatorChannel(nullptr),
      displayConn(-1),
      checkSamples(0), bestMs(0.0), worstMs(0.0), totalMs(0.0), alarmCount(0)
{}

ComputerSystem::~ComputerSystem()
{
    stop();
    joinThread();
    comms.stop();

    {
        std::lock_guard<std::mutex> lock(displayMutex);
        if (displayConn != -1) { name_close(displayConn); displayConn = -1; }
    }
    cleanupSharedMemory();
}

void ComputerSystem::stop()
{
    running.store(false);
    listen.store(false);
}

/* ------------------------------------------------------------------------- */
/*  Shared memory                                                            */
/* ------------------------------------------------------------------------- */

bool ComputerSystem::initializeSharedMemory()
{
    /* [Task 3.2] Open the Radar's shared-memory object, retrying until the
     * surveillance process has created it. The retry is bounded so that
     * starting this process alone reports an error instead of hanging. */
    const int maxAttempts = 150;             /* 150 x 100 ms = 15 s         */
    for (int attempt = 0; attempt < maxAttempts; ++attempt) {
        shm_fd = shm_open(ATC_SHM_NAME, O_RDONLY, 0666);
        if (shm_fd != -1) break;
        if (attempt == 0)
            std::cout << "Waiting for radar shared memory '"
                      << ATC_SHM_NAME << "'...\n";
        usleep(100000);
    }
    if (shm_fd == -1) {
        std::cerr << "ComputerSystem: shared memory '" << ATC_SHM_NAME
                  << "' never appeared: " << std::strerror(errno) << "\n"
                  << "Start the Lab4_ATC surveillance process first.\n";
        return false;
    }

    /* [Task 3.3] Map it read-only: this process is a reader, and asking the
     * kernel to enforce that turns an accidental write into a fault here
     * rather than silent corruption of everyone's radar picture. */
    void* addr = mmap(nullptr, sizeof(SharedMemory), PROT_READ,
                      MAP_SHARED, shm_fd, 0);
    if (addr == MAP_FAILED) {
        std::cerr << "ComputerSystem: mmap failed: " << std::strerror(errno) << "\n";
        close(shm_fd); shm_fd = -1;
        return false;
    }
    shared_mem = static_cast<SharedMemory*>(addr);

    std::cout << "Shared memory initialized successfully." << std::endl;
    return true;
}

void ComputerSystem::cleanupSharedMemory()
{
    if (shared_mem && shared_mem != MAP_FAILED) {
        munmap(shared_mem, sizeof(SharedMemory));
        shared_mem = nullptr;
    }
    if (shm_fd != -1) { close(shm_fd); shm_fd = -1; }
}

/* Read side of the Radar's seqlock: sample the counter, copy, resample. An odd
 * value or a changed value means the sweep was being rewritten underneath us,
 * so the snapshot is discarded and retried. */
bool ComputerSystem::readSnapshot(std::vector<msg_plane_info>& out,
                                  std::uint64_t& timestamp)
{
    if (!shared_mem) return false;

    for (int attempt = 0; attempt < 64; ++attempt) {
        const std::uint32_t s1 = shared_mem->seq.load(std::memory_order_acquire);
        if (s1 & 1u) continue;                        /* write in progress  */

        int n = shared_mem->count;
        if (n < 0) n = 0;
        if (n > MAX_PLANES_IN_SHM) n = MAX_PLANES_IN_SHM;

        out.clear();
        out.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) out.push_back(shared_mem->plane_data[i]);
        timestamp = shared_mem->timestamp;

        const std::uint32_t s2 = shared_mem->seq.load(std::memory_order_acquire);
        if (s1 == s2) return true;                    /* snapshot is intact */
    }
    return false;                                     /* writer too busy    */
}

/* ------------------------------------------------------------------------- */
/*  Lifecycle                                                                */
/* ------------------------------------------------------------------------- */

bool ComputerSystem::startMonitoring()
{
    if (!initializeSharedMemory()) {
        std::cerr << "Failed to initialize shared memory. Monitoring not started.\n";
        return false;
    }

    running.store(true);
    listen.store(true);
    comms.start();

    std::cout << "Starting monitoring thread (look-ahead n = "
              << timeConstraintCollisionFreq.load() << " s)." << std::endl;

    monitorThread        = std::thread(&ComputerSystem::monitorAirspace, this);
    monitorOperatorInput = std::thread(&ComputerSystem::processMessage,  this);
    historyThread        = std::thread(&ComputerSystem::historyLogger,   this);
    return true;
}

void ComputerSystem::joinThread()
{
    if (monitorThread.joinable())        monitorThread.join();
    if (monitorOperatorInput.joinable()) monitorOperatorInput.join();
    if (historyThread.joinable())        historyThread.join();
}

/* ------------------------------------------------------------------------- */
/*  Periodic separation monitoring                                           */
/* ------------------------------------------------------------------------- */

void ComputerSystem::monitorAirspace()
{
    atc_set_priority(PRIO_COMPUTER);

    ATCTimer timer(PERIOD_COMPUTER_MS / 1000, PERIOD_COMPUTER_MS % 1000);

    std::vector<msg_plane_info> plane_data_vector;
    std::uint64_t timestamp = 0;

    /* Wait for the first aircraft rather than reporting an empty sector as a
     * reason to exit. */
    while (running.load() && shared_mem->is_empty.load()
           && !shared_mem->simulation_over.load()) {
        if (!timer.waitTimer()) return;
    }

    /* The Display may have started after us, so the initial value is
     * published once there is traffic rather than at construction time. */
    publishLookahead();

    while (running.load()) {
        /* The simulation is over only when the surveillance process says so.
         * The template stopped as soon as the sector was momentarily empty,
         * which ended the monitor during any gap between arrivals. */
        if (shared_mem->simulation_over.load()) {
            std::cout << "Surveillance reports the simulation is over. "
                         "Stopping monitoring.\n";
            break;
        }

        timer.tick();

        if (readSnapshot(plane_data_vector, timestamp)) {
            /* ************ COLLISION DETECTOR ************ */
            if (plane_data_vector.size() > 1)
                checkCollision(timestamp, plane_data_vector);

            /* Augmented information for the aircraft the operator selected:
             * "the operator console can be used by the controller to request
             *  augmented information about a specific aircraft to be shown in
             *  the radar display." */
            const int target = augmentedTarget.load();
            if (target >= 0) {
                for (const auto& p : plane_data_vector) {
                    if (p.id != target) continue;
                    std::ostringstream os;
                    os << std::fixed << std::setprecision(0)
                       << "AUGMENTED  AC" << p.id
                       << "  pos(" << p.PositionX << ", " << p.PositionY
                       << ", " << p.PositionZ << ")"
                       << "  FL" << static_cast<int>(p.PositionZ / 100.0 + 0.5)
                       << "  vel(" << p.VelocityX << ", " << p.VelocityY
                       << ", " << p.VelocityZ << ")"
                       << "  speed=" << std::sqrt(p.VelocityX * p.VelocityX +
                                                  p.VelocityY * p.VelocityY +
                                                  p.VelocityZ * p.VelocityZ);
                    sendEventToDisplay(os.str(), 0);
                    break;
                }
            }
        }

        const double ms = timer.tock();
        if (checkSamples == 0 || ms < bestMs) bestMs = ms;
        if (ms > worstMs) worstMs = ms;
        totalMs += ms;
        ++checkSamples;

        if (!timer.waitTimer()) break;
    }

    std::cout << "Exiting monitoring loop." << std::endl;
    running.store(false);
    listen.store(false);
}

/* ------------------------------------------------------------------------- */
/*  Collision prediction                                                     */
/* ------------------------------------------------------------------------- */

/* Exact pairwise prediction over the look-ahead window.
 *
 * Separation is lost only when the vertical AND both horizontal minima are
 * breached at the same instant, so the three single-axis windows are
 * intersected. The earliest instant in that intersection, clamped to
 * [0, n], is the time of the predicted violation; an intersection that starts
 * at or before t = 0 means separation is already lost right now. */
PairPrediction ComputerSystem::predictPair(const msg_plane_info& a,
                                           const msg_plane_info& b) const
{
    PairPrediction r;

    const double px = a.PositionX - b.PositionX;
    const double py = a.PositionY - b.PositionY;
    const double pz = a.PositionZ - b.PositionZ;
    const double vx = a.VelocityX - b.VelocityX;
    const double vy = a.VelocityY - b.VelocityY;
    const double vz = a.VelocityZ - b.VelocityZ;

    double lo = 0.0;                                   /* now               */
    const int forecast = timeConstraintCollisionFreq.load();
    double hi = static_cast<double>(std::max(forecast, ALARM_LOOKAHEAD_S));

    double tlo, thi;
    if (!axisWindow(px, vx, CONSTRAINT_X, tlo, thi)) return r;
    lo = std::max(lo, tlo); hi = std::min(hi, thi);
    if (lo >= hi) return r;

    if (!axisWindow(py, vy, CONSTRAINT_Y, tlo, thi)) return r;
    lo = std::max(lo, tlo); hi = std::min(hi, thi);
    if (lo >= hi) return r;

    if (!axisWindow(pz, vz, CONSTRAINT_Z, tlo, thi)) return r;
    lo = std::max(lo, tlo); hi = std::min(hi, thi);
    if (lo >= hi) return r;

    const double t = lo;
    r.willViolate     = true;
    r.timeToViolation = t;
    r.horizontalGap   = std::max(std::fabs(px + vx * t), std::fabs(py + vy * t));
    r.verticalGap     = std::fabs(pz + vz * t);
    return r;
}

/* [Task 3.4] Pairwise predicate, in the template's signature. */
bool ComputerSystem::checkAxes(msg_plane_info plane1, msg_plane_info plane2)
{
    return predictPair(plane1, plane2).willViolate;
}

/* Two speeds are "the same" when they differ by less than a unit per second;
 * a pair in that state holds its separation and never converges. */
bool ComputerSystem::sameSpeed(double speed1, double speed2)
{
    return std::fabs(speed1 - speed2) < 1.0;
}

/* [Task 3.4 / 3.5] Examine every pair, report, and publish the alarm. */
void ComputerSystem::checkCollision(std::uint64_t currentTime,
                                    std::vector<msg_plane_info> planes)
{
    std::vector<CollisionPair> collisionPairs;
    const int n = timeConstraintCollisionFreq.load();

    for (std::size_t i = 0; i < planes.size(); ++i) {
        for (std::size_t j = i + 1; j < planes.size(); ++j) {
            const PairPrediction pr = predictPair(planes[i], planes[j]);
            if (!pr.willViolate) continue;

            CollisionPair cp;
            cp.idA             = planes[i].id;
            cp.idB             = planes[j].id;
            cp.timeToViolation = pr.timeToViolation;
            cp.horizontalGap   = pr.horizontalGap;
            cp.verticalGap     = pr.verticalGap;
            collisionPairs.push_back(cp);

            /* "Emit an alarm if a safety violation is found or if a safety
             *  violation will happen within 3 minutes." */
            const bool now = (pr.timeToViolation <= 0.5);
            const bool alarm = pr.timeToViolation <= ALARM_LOOKAHEAD_S;
            const char* heading = "*** SEPARATION ADVISORY";
            if (now) heading = "*** SEPARATION VIOLATION";
            else if (alarm) heading = "*** PREDICTED SEPARATION VIOLATION";
            /* The gaps reported are those at the INSTANT the violation
             * begins, which is why the breaching axis reads exactly at its
             * minimum: that instant is by definition where the gap reaches the
             * threshold. Printing it as "3000 < 3000" invited the reader to
             * think the comparison was wrong, so the line now names what the
             * figures are and quotes the minima separately. */
            const int lo = std::min(cp.idA, cp.idB);
            const int hi = std::max(cp.idA, cp.idB);
            std::cout << heading
                      << ": Aircraft " << lo << " and " << hi;
            if (!now)
                std::cout << " in " << std::fixed << std::setprecision(1)
                          << pr.timeToViolation << " s";
            std::cout << std::fixed << std::setprecision(0)
                      << " | at onset: horizontal " << pr.horizontalGap
                      << ", vertical " << pr.verticalGap
                      << " (minima " << CONSTRAINT_X << "/" << CONSTRAINT_Z << ")"
                      << " | t=" << currentTime << " s ***" << std::endl;
            if (alarm) ++alarmCount;
        }
    }

    if (collisionPairs.empty()) return;

    /* The alert travels in Message_inter_process, whose 256-byte inline buffer
     * holds a whole number of CollisionPair records; a congested sector can
     * produce more pairs than fit, so the list is chunked rather than
     * truncated. */
    const std::size_t perMsg = sizeof(Message_inter_process::data) / sizeof(CollisionPair);
    for (std::size_t off = 0; off < collisionPairs.size(); off += perMsg) {
        const std::size_t count = std::min(perMsg, collisionPairs.size() - off);

        Message_inter_process msg_to_send;
        std::memset(&msg_to_send, 0, sizeof(msg_to_send));
        msg_to_send.header   = true;
        msg_to_send.planeID  = -1;
        msg_to_send.type     = MessageType::COLLISION_DETECTED;
        msg_to_send.dataSize = count * sizeof(CollisionPair);
        std::memcpy(msg_to_send.data.data(), collisionPairs.data() + off,
                    msg_to_send.dataSize);

        sendCollisionToDisplay(msg_to_send);
    }
    (void)n;
}

/* ------------------------------------------------------------------------- */
/*  Outputs to the Display                                                   */
/* ------------------------------------------------------------------------- */

void ComputerSystem::sendCollisionToDisplay(const Message_inter_process& msg)
{
    std::lock_guard<std::mutex> lock(displayMutex);

    /* The connection is cached: reopening it for every alarm would put a
     * connection setup inside the prediction task's execution time, and in a
     * congested sector alarms are raised on every single period. */
    if (displayConn == -1) {
        displayConn = name_open(display_channel_name, 0);
        if (displayConn == -1) {
            static bool warned = false;
            if (!warned) {
                warned = true;
                std::cerr << "Computer system: Display is not running; alarms "
                             "are reported on this console only.\n";
            }
            return;
        }
    }

    int reply = 0;
    if (MsgSend(displayConn, &msg, sizeof(msg), &reply, sizeof(reply)) == -1) {
        perror("Computer system: Error occurred while sending message to display channel");
        name_close(displayConn);
        displayConn = -1;       /* reopened on the next alarm               */
    }
}

/* Tell the Display the current look-ahead window, so the figure in its header
 * is the one the predictor is actually using. Sent once at start-up and again
 * whenever the operator retunes it; the Display cannot read it from shared
 * memory because that segment belongs to the Radar. */
void ComputerSystem::publishLookahead()
{
    Message_inter_process msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header   = true;
    msg.planeID  = -1;
    msg.type     = MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS;
    const int n  = timeConstraintCollisionFreq.load();
    msg.dataSize = sizeof(int);
    std::memcpy(msg.data.data(), &n, sizeof(int));
    sendCollisionToDisplay(msg);
}

void ComputerSystem::sendEventToDisplay(const std::string& text, int severity)
{
    Message_inter_process msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header  = true;
    msg.planeID = severity;                 /* carries the severity         */
    msg.type    = MessageType::POSITION_UPDATE;   /* reused as "show this"  */

    const std::size_t n = std::min(text.size(), msg.data.size() - 1);
    std::memcpy(msg.data.data(), text.c_str(), n);
    msg.dataSize = n;

    sendCollisionToDisplay(msg);
}

/* ------------------------------------------------------------------------- */
/*  Operator console server  [Task 4, server side]                           */
/* ------------------------------------------------------------------------- */

void ComputerSystem::processMessage()
{
    atc_set_priority(PRIO_OPERATOR);

    operatorChannel = name_attach(nullptr, ATC_COMPUTER_CHANNEL, 0);
    if (operatorChannel == nullptr) {
        std::cerr << "ComputerSystem: cannot register operator channel '"
                  << ATC_COMPUTER_CHANNEL << "': " << std::strerror(errno) << "\n";
        return;
    }
    const int chid = operatorChannel->chid;
    std::cout << "ComputerSystem: operator channel '" << ATC_COMPUTER_CHANNEL
              << "' ready.\n";

    while (listen.load()) {
        Message_inter_process in;
        std::memset(&in, 0, sizeof(in));

        /* Periodic polling of a sporadic event source, as the project
         * requires: "The active part of the system should consist of a set of
         * periodic tasks, where periodic polling is used to handle sporadic
         * events." */
        const int rcvid = atc_MsgReceiveTimeout(chid, &in, sizeof(in),
                                                PERIOD_OPERATOR_MS);
        if (rcvid < 0)  continue;
        if (rcvid == 0) continue;

        int reply = 0;
        switch (in.type) {
        case MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS:
            handleTimeConstraintChange(in);
            reply = timeConstraintCollisionFreq.load();
            break;

        case MessageType::REQUEST_AUGMENTED_INFO:
            augmentedTarget.store(in.planeID);
            if (in.planeID < 0)
                std::cout << "Operator cleared the augmented-information panel.\n";
            else
                std::cout << "Operator requested augmented information for aircraft "
                          << in.planeID << ".\n";
            reply = in.planeID;
            break;

        case MessageType::REQUEST_CHANGE_OF_HEADING:
        case MessageType::REQUEST_CHANGE_ALTITUDE:
        case MessageType::REQUEST_CHANGE_POSITION:
            sendMessagesToComms(in);
            reply = in.planeID;
            break;

        case MessageType::EXIT:
            std::cout << "Operator requested shutdown.\n";
            reply = 1;
            MsgReply(rcvid, 0, &reply, sizeof(reply));
            running.store(false);
            listen.store(false);
            continue;

        default:
            reply = -1;
            break;
        }
        MsgReply(rcvid, 0, &reply, sizeof(reply));
    }

    name_attach_t* ch = operatorChannel;
    operatorChannel = nullptr;
    if (ch) name_detach(ch, 0);
}

void ComputerSystem::handleTimeConstraintChange(const Message_inter_process& msg)
{
    int n = DEFAULT_LOOKAHEAD_S;
    if (msg.dataSize >= sizeof(int)) std::memcpy(&n, msg.data.data(), sizeof(int));

    /* Clamp rather than trust: a look-ahead of zero would disable prediction
     * altogether and a huge one would report every aircraft in the sector as
     * converging, which is how an operator loses confidence in the alarm. */
    if (n < 1)    n = 1;
    if (n > 3600) n = 3600;

    timeConstraintCollisionFreq.store(n);
    std::cout << "Collision look-ahead n changed to " << n << " s.\n";

    publishLookahead();

    std::ostringstream os;
    os << "Look-ahead n set to " << n << " s";
    sendEventToDisplay(os.str(), 1);
}

/* send(R, m): hand the order to the communication subsystem for delivery. */
void ComputerSystem::sendMessagesToComms(const Message_inter_process& msg)
{
    if (!comms.send(msg.planeID, msg))
        std::cerr << "ComputerSystem: comms queue rejected the order for aircraft "
                  << msg.planeID << "\n";
}

/* ------------------------------------------------------------------------- */
/*  Airspace history log                                                     */
/* ------------------------------------------------------------------------- */

/* "Store the airspace in a history file every thirty (30) seconds. There
 *  should be enough information in this log to generate an approximation of
 *  the history of the airspace over time." */
void ComputerSystem::historyLogger()
{
    atc_set_priority(PRIO_HISTORY);

    /* The history period is 30 s, but the timer ticks every second and the
     * task acts on every thirtieth tick. A 30 s timer would be simpler and is
     * what the period calls for, except that it also makes shutdown take up
     * to 30 s: the thread would sit in waitTimer() long after everything else
     * had retired. Ticking faster than the period and counting is the standard
     * way to keep a long-period task responsive to a mode change. */
    const int tickMs      = 1000;
    const int ticksPerLog = PERIOD_HISTORY_MS / tickMs;
    int       tick        = 0;

    ATCTimer timer(tickMs / 1000, tickMs % 1000);

    std::ofstream log(ATC_HISTORY_LOG, std::ios::out | std::ios::app);
    if (!log.is_open()) {
        std::cerr << "ComputerSystem: cannot open " << ATC_HISTORY_LOG << "\n";
        return;
    }

    log << "# ==== session started " << static_cast<long>(std::time(nullptr))
        << " (look-ahead n=" << timeConstraintCollisionFreq.load() << " s) ====\n"
        << "# simTime  id       x         y         z        vx       vy       vz     FL\n";
    log.flush();

    std::vector<msg_plane_info> planes;
    std::uint64_t timestamp = 0;

    while (running.load()) {
        if (!timer.waitTimer()) break;
        if (!running.load()) break;

        if (++tick < ticksPerLog) continue;
        tick = 0;

        if (!readSnapshot(planes, timestamp)) continue;

        log << "# t=" << timestamp << "s  aircraft=" << planes.size() << "\n";
        for (const auto& p : planes) {
            log << std::fixed << std::setprecision(1)
                << std::setw(9) << timestamp
                << std::setw(5) << p.id
                << std::setw(11) << p.PositionX
                << std::setw(10) << p.PositionY
                << std::setw(10) << p.PositionZ
                << std::setw(9)  << p.VelocityX
                << std::setw(9)  << p.VelocityY
                << std::setw(9)  << p.VelocityZ
                << "   FL" << static_cast<int>(p.PositionZ / 100.0 + 0.5)
                << "\n";
        }
        log.flush();
    }

    log << "# ==== session ended, " << alarmCount << " alarm(s) raised ====\n";
    log.close();
}
