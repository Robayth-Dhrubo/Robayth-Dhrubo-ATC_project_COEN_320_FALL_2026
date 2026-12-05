/* Display.cpp -- shared-memory reader, alarm server and frame pump. */
#include "Display.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <iomanip>
#include <sstream>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ATCTimer.h"

Display::Display(const Options& o)
    : opt(o), renderer(o.ascii),
      shm_fd(-1), shared_mem(nullptr), alertChannel(nullptr),
      running(false), lookahead(DEFAULT_LOOKAHEAD_S), alarmTotal(0), frames(0),
      frameSamples(0), bestMs(0.0), worstMs(0.0), totalMs(0.0), overruns(0)
{}

Display::~Display()
{
    stop();
    if (renderThread.joinable()) renderThread.join();
    if (alertThread.joinable())  alertThread.join();
    cleanupSharedMemory();
}

void Display::stop() { running.store(false); }

std::uint64_t Display::pairKey(int a, int b)
{
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32)
         |  static_cast<std::uint64_t>(static_cast<std::uint32_t>(b));
}

/* ------------------------------------------------------------ shared memory */

bool Display::initSharedMemory()
{
    for (int attempt = 0; attempt < 150; ++attempt) {
        shm_fd = shm_open(ATC_SHM_NAME, O_RDONLY, 0666);
        if (shm_fd != -1) break;
        if (attempt == 0)
            std::fprintf(stderr, "Display: waiting for radar shared memory '%s'...\n",
                         ATC_SHM_NAME);
        usleep(100000);
    }
    if (shm_fd == -1) {
        std::fprintf(stderr, "Display: shared memory '%s' never appeared: %s\n"
                             "Start the Lab4_ATC surveillance process first.\n",
                     ATC_SHM_NAME, std::strerror(errno));
        return false;
    }

    void* addr = mmap(nullptr, sizeof(SharedMemory), PROT_READ, MAP_SHARED, shm_fd, 0);
    if (addr == MAP_FAILED) {
        std::fprintf(stderr, "Display: mmap failed: %s\n", std::strerror(errno));
        close(shm_fd); shm_fd = -1;
        return false;
    }
    shared_mem = static_cast<SharedMemory*>(addr);
    return true;
}

void Display::cleanupSharedMemory()
{
    if (shared_mem && shared_mem != MAP_FAILED) {
        munmap(shared_mem, sizeof(SharedMemory));
        shared_mem = nullptr;
    }
    if (shm_fd != -1) { close(shm_fd); shm_fd = -1; }
}

bool Display::readSnapshot(std::vector<msg_plane_info>& out, std::uint64_t& simTime,
                           std::uint64_t& sweep, int& entered, int& exited,
                           bool& empty, bool& over)
{
    if (!shared_mem) return false;

    for (int attempt = 0; attempt < 64; ++attempt) {
        const std::uint32_t s1 = shared_mem->seq.load(std::memory_order_acquire);
        if (s1 & 1u) continue;

        int n = shared_mem->count;
        if (n < 0) n = 0;
        if (n > MAX_PLANES_IN_SHM) n = MAX_PLANES_IN_SHM;

        out.clear();
        out.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) out.push_back(shared_mem->plane_data[i]);

        simTime = shared_mem->timestamp;
        sweep   = shared_mem->scan_count;
        entered = shared_mem->total_entered;
        exited  = shared_mem->total_exited;
        empty   = shared_mem->is_empty.load();
        over    = shared_mem->simulation_over.load();

        const std::uint32_t s2 = shared_mem->seq.load(std::memory_order_acquire);
        if (s1 == s2) return true;
    }
    return false;
}

/* ------------------------------------------------------------ alarm server */

void Display::pushEvent(const std::string& text)
{
    events.push_back(text);
    while (events.size() > MAX_EVENTS) events.pop_front();
}

void Display::foldAlert(const Message_inter_process& msg)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    const double now = atc_monotonic_seconds();

    if (msg.type == MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS) {
        int n = 0;
        if (msg.dataSize >= sizeof(int)) std::memcpy(&n, msg.data.data(), sizeof(int));
        if (n > 0) lookahead.store(n);
        return;
    }

    if (msg.type == MessageType::COLLISION_DETECTED) {
        const std::size_t count = std::min(msg.dataSize, msg.data.size()) /
                                  sizeof(CollisionPair);
        std::vector<CollisionPair> pairs(count);
        if (count) std::memcpy(pairs.data(), msg.data.data(), count * sizeof(CollisionPair));

        for (const auto& p : pairs) {
            const std::uint64_t key = pairKey(p.idA, p.idB);
            const auto previous = alerts.find(key);
            const bool isNew = previous == alerts.end();
            const bool isAlarm = p.timeToViolation <= ALARM_LOOKAHEAD_S;
            const bool wasAlarm = !isNew &&
                previous->second.view.timeToViolation <= ALARM_LOOKAHEAD_S;

            HeldAlert h;
            h.view.idA             = p.idA;
            h.view.idB             = p.idB;
            h.view.timeToViolation = p.timeToViolation;
            h.view.horizontalGap   = p.horizontalGap;
            h.view.verticalGap     = p.verticalGap;
            h.lastSeen             = now;
            alerts[key] = h;

            if (isNew || (isAlarm && !wasAlarm)) {
                if (isAlarm) ++alarmTotal;
                /* Always name the lower ID first: the pair is unordered, but a
                 * log that calls it "AC2 and AC1" one minute and "AC1 and AC2"
                 * the next is needlessly hard to search. */
                const int lo = std::min(p.idA, p.idB);
                const int hi = std::max(p.idA, p.idB);
                char line[180];
                if (p.timeToViolation <= 0.5)
                    std::snprintf(line, sizeof(line),
                        "ALARM  separation LOST between AC%d and AC%d", lo, hi);
                else
                    std::snprintf(line, sizeof(line),
                        "%s  AC%d / AC%d predicted to lose separation in %.0f s",
                        isAlarm ? "ALARM" : "ADVISORY", lo, hi, p.timeToViolation);
                pushEvent(line);
            }
        }
        return;
    }

    /* The Computer System also uses this channel for one-line notices, such
     * as the augmented-information readout and look-ahead changes. */
    std::string text(msg.data.data(),
                     std::min(msg.dataSize, msg.data.size()));
    if (text.empty()) return;

    if (text.rfind("AUGMENTED", 0) == 0) augmented = text;
    else                                 pushEvent(text);
}

void Display::alertServer()
{
    atc_set_priority(PRIO_DISPLAY);

    alertChannel = name_attach(nullptr, ATC_DISPLAY_CHANNEL, 0);
    if (alertChannel == nullptr) {
        std::fprintf(stderr, "Display: cannot register alarm channel '%s': %s\n",
                     ATC_DISPLAY_CHANNEL, std::strerror(errno));
        return;
    }
    const int chid = alertChannel->chid;

    while (running.load()) {
        Message_inter_process in;
        std::memset(&in, 0, sizeof(in));

        const int rcvid = atc_MsgReceiveTimeout(chid, &in, sizeof(in), 250);
        if (rcvid < 0)  continue;
        if (rcvid == 0) continue;

        int reply = 1;
        MsgReply(rcvid, 0, &reply, sizeof(reply));
        foldAlert(in);
    }

    name_attach_t* ch = alertChannel;
    alertChannel = nullptr;
    if (ch) name_detach(ch, 0);
}

/* --------------------------------------------------------------- rendering */

void Display::renderLoop()
{
    atc_set_priority(PRIO_DISPLAY);

    /* The plan-view period is 5 s by default, but the timer ticks at most
     * every 500 ms and the frame is drawn once the accumulated ticks reach the
     * period. The refresh rate is unchanged; what this buys is a display that
     * reacts to Ctrl-C in half a second instead of sitting in waitTimer() for
     * the rest of its period. */
    const int tickMs = std::min(opt.periodMs, 500);
    const int ticksPerFrame = std::max(1, opt.periodMs / tickMs);
    int tick = ticksPerFrame;          /* draw the first frame immediately */

    ATCTimer timer(tickMs / 1000, tickMs % 1000);

    std::vector<msg_plane_info> planes;
    std::uint64_t simTime = 0, sweep = 0;
    int entered = 0, exited = 0;
    bool empty = true, over = false;

    /* An alarm is held on screen for a little longer than one refresh so it
     * cannot be missed between two frames, but not indefinitely: once the
     * Computer System stops reporting a pair, the conflict is resolved and the
     * alarm must clear itself. */
    const double alertTtl = std::max(3.0, (opt.periodMs / 1000.0) * 1.6);

    std::fputs(renderer.begin().c_str(), stdout);
    std::fflush(stdout);

    while (running.load()) {
        if (tick < ticksPerFrame) {
            if (!timer.waitTimer()) break;
            ++tick;
            continue;
        }
        tick = 0;
        timer.tick();

        if (!readSnapshot(planes, simTime, sweep, entered, exited, empty, over))
            planes.clear();

        FrameData f;
        f.simTime   = simTime;
        f.sweep     = sweep;
        f.entered   = entered;
        f.exited    = exited;
        f.simOver   = over;
        f.radarLive = !empty && !over;

        /* Arrivals and departures are derived by diffing the track list, so
         * the display reports the handoffs it can actually see rather than
         * trusting a counter it cannot verify. */
        std::vector<int> currentIds;
        currentIds.reserve(planes.size());
        for (const auto& p : planes) currentIds.push_back(p.id);
        std::sort(currentIds.begin(), currentIds.end());

        std::vector<int> appeared, vanished;
        std::set_difference(currentIds.begin(), currentIds.end(),
                            previousIds.begin(), previousIds.end(),
                            std::back_inserter(appeared));
        std::set_difference(previousIds.begin(), previousIds.end(),
                            currentIds.begin(), currentIds.end(),
                            std::back_inserter(vanished));

        {
            std::lock_guard<std::mutex> lock(stateMutex);
            for (int id : appeared) {
                char line[120];
                std::snprintf(line, sizeof(line),
                    "T+%-6llu  AC%-4d ENTERED sector (handoff from TRACON)",
                    static_cast<unsigned long long>(simTime), id);
                pushEvent(line);
            }
            for (int id : vanished) {
                char line[120];
                std::snprintf(line, sizeof(line),
                    "T+%-6llu  AC%-4d EXITED sector (handoff to neighbour)",
                    static_cast<unsigned long long>(simTime), id);
                pushEvent(line);
                trails.erase(id);
            }

            /* Expire stale alarms, then publish what remains. */
            const double now = atc_monotonic_seconds();
            for (auto it = alerts.begin(); it != alerts.end(); ) {
                if (now - it->second.lastSeen > alertTtl) it = alerts.erase(it);
                else                                      ++it;
            }

            f.lookahead  = lookahead.load();
            f.alarmTotal = alarmTotal.load();
            f.augmented  = augmented;
            f.events     = events;
            for (const auto& kv : alerts) f.alerts.push_back(kv.second.view);
        }
        std::stable_sort(f.alerts.begin(), f.alerts.end(),
                         [](const AlertView& a, const AlertView& b) {
                             return a.timeToViolation < b.timeToViolation;
                         });

        /* Severity per aircraft: the worst conflict it is involved in. */
        std::map<int, AlertLevel> severity;
        for (const auto& a : f.alerts) {
            AlertLevel lvl = AlertLevel::Advisory;
            if (a.timeToViolation <= 0.5)      lvl = AlertLevel::Critical;
            else if (a.timeToViolation <= 60)  lvl = AlertLevel::Warning;
            for (int id : { a.idA, a.idB }) {
                auto it = severity.find(id);
                if (it == severity.end() || lvl > it->second) severity[id] = lvl;
            }
        }

        const std::vector<int>& prev = previousIds;
        for (const auto& p : planes) {
            TrackView t;
            t.id = p.id;
            t.x  = p.PositionX; t.y = p.PositionY; t.z = p.PositionZ;
            t.vx = p.VelocityX; t.vy = p.VelocityY; t.vz = p.VelocityZ;

            auto sit = severity.find(p.id);
            t.level = (sit == severity.end()) ? AlertLevel::None : sit->second;
            t.isNew = !std::binary_search(prev.begin(), prev.end(), p.id);

            std::deque<std::pair<double, double> >& tr = trails[p.id];
            tr.push_back(std::make_pair(p.PositionX, p.PositionY));
            while (tr.size() > MAX_TRAIL) tr.pop_front();
            t.trail = tr;

            f.tracks.push_back(t);
        }
        previousIds = currentIds;

        /* One write per frame: the picture cannot tear, and the terminal does
         * not flicker because the frame overwrites rather than clears. */
        const std::string frame = renderer.render(f);
        std::fwrite(frame.data(), 1, frame.size(), stdout);
        std::fflush(stdout);
        ++frames;

        const double ms = timer.tock();
        if (frameSamples == 0 || ms < bestMs) bestMs = ms;
        if (ms > worstMs) worstMs = ms;
        totalMs += ms;
        ++frameSamples;

        if (opt.maxFrames > 0 && frames >= static_cast<std::uint64_t>(opt.maxFrames)) break;

        /* One last frame is drawn after the sector drains, so the final state
         * and the totals stay on screen instead of vanishing. */
        if (over) break;
    }

    overruns = timer.overruns();

    std::fputs(renderer.end().c_str(), stdout);
    std::fflush(stdout);
    running.store(false);
}

/* ---------------------------------------------------------------- lifecycle */

bool Display::start()
{
    if (!initSharedMemory()) return false;

    running.store(true);
    alertThread  = std::thread(&Display::alertServer, this);
    renderThread = std::thread(&Display::renderLoop,  this);
    return true;
}

void Display::run()
{
    if (renderThread.joinable()) renderThread.join();
    running.store(false);
    if (alertThread.joinable()) alertThread.join();
}
