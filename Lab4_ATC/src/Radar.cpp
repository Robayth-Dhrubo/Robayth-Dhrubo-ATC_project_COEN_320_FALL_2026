/*
 * ============================================================================
 *  Radar.cpp  --  PSR/SSR surveillance and the shared airspace picture
 *  Lab tasks 0, 2.1 and 2.2 are completed below and tagged for review.
 * ============================================================================
 */
#include "Radar.h"

#include <sstream>
#include <stdexcept>
#include <cerrno>
#include <cmath>

/* ------------------------------------------------------------------------- */
/*  Construction / destruction                                               */
/* ------------------------------------------------------------------------- */

Radar::Radar(const std::atomic<std::uint64_t>& tick_counter)
    : tick_counter_ref(tick_counter),
      Radar_channel(nullptr),          /* set BEFORE any thread starts      */
      activeBufferIndex(0),
      timer(PERIOD_RADAR_MS / 1000, PERIOD_RADAR_MS % 1000),
      sharedMemPtr(nullptr),
      wasAirspaceEmpty(true),
      shm_fd(-1),
      stopThreads(false),
      totalEntered(0),
      totalExited(0),
      sweepSamples(0), bestMs(0.0), worstMs(0.0), totalMs(0.0), overruns(0)
{
    /* [Lab4_5 Task 2.1/2.2 prerequisite] The segment must exist before
     * anything tries to clear or write it. The template called
     * clearSharedMemory() here while sharedMemPtr was still uninitialised. */
    if (!initSharedMemory()) {
        std::cerr << "Radar: shared memory unavailable, cannot continue\n";
        return;
    }
    clearSharedMemory();

    /* Threads are started last, once every member they touch is initialised. */
    Arrival_Departure = std::thread(&Radar::ListenAirspaceArrivalAndDeparture, this);
    UpdatePosition    = std::thread(&Radar::ListenUpdatePosition, this);
}

Radar::~Radar()
{
    shutdown();

    /* [Lab4_5 Task 2.2] Release the segment once the simulation is over. */
    if (sharedMemPtr && sharedMemPtr != MAP_FAILED) {
        munmap(sharedMemPtr, SHARED_MEMORY_SIZE);
        sharedMemPtr = nullptr;
    }
    if (shm_fd != -1) { close(shm_fd); shm_fd = -1; }
    shm_unlink(ATC_SHM_NAME);
}

void Radar::shutdown()
{
    stopThreads.store(true);

    /* The channel is NOT detached here. A channel must be torn down by the
     * thread that receives on it, never by a second thread while the first is
     * still blocked inside MsgReceive(): that is a use-after-free, and in
     * testing it hung shutdown because the receiver went on polling file
     * descriptor numbers that the kernel had already recycled. Both threads
     * use a bounded receive, so clearing stopThreads is enough to retire them
     * within one timeout, and each then releases what it owns.
     *
     * timer.cancel() injects a pulse so the sweep task leaves its wait
     * immediately rather than serving out the remainder of its period. */
    timer.cancel();

    if (Arrival_Departure.joinable()) Arrival_Departure.join();
    if (UpdatePosition.joinable())    UpdatePosition.join();

    std::lock_guard<std::mutex> lock(connMutex);
    for (auto& kv : planeConnections)
        if (kv.second != -1) name_close(kv.second);
    planeConnections.clear();
}

/* ------------------------------------------------------------------------- */
/*  Shared memory                                                            */
/* ------------------------------------------------------------------------- */

bool Radar::initSharedMemory()
{
    /* [Lab4_5 Task 2.1] Create the shared-memory object. Its name carries the
     * group prefix (ATCConfig.h) so several teams can share one QNX target. */
    shm_fd = shm_open(ATC_SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_fd == -1) {
        perror("Radar: shm_open");
        return false;
    }
    if (ftruncate(shm_fd, static_cast<off_t>(SHARED_MEMORY_SIZE)) == -1) {
        perror("Radar: ftruncate");
        close(shm_fd); shm_fd = -1;
        return false;
    }

    void* addr = mmap(nullptr, SHARED_MEMORY_SIZE, PROT_READ | PROT_WRITE,
                      MAP_SHARED, shm_fd, 0);
    if (addr == MAP_FAILED) {
        perror("Radar: mmap");
        close(shm_fd); shm_fd = -1;
        return false;
    }
    sharedMemPtr = static_cast<SharedMemory*>(addr);

    std::cout << "Radar: shared memory '" << ATC_SHM_NAME << "' ready ("
              << SHARED_MEMORY_SIZE << " bytes)\n";
    return true;
}

/* [Lab4_5 Task 2.2] Return the segment to a well-defined empty state.
 * is_empty is published as TRUE so that a reader starting before the first
 * sweep sees "no traffic yet" rather than stale or random records. */
void Radar::clearSharedMemory()
{
    if (!sharedMemPtr) return;

    /* Odd sequence number: a snapshot taken now is known to be torn. */
    sharedMemPtr->seq.store(1, std::memory_order_release);

    std::memset(sharedMemPtr->plane_data, 0, sizeof(sharedMemPtr->plane_data));
    sharedMemPtr->count         = 0;
    sharedMemPtr->start         = false;
    sharedMemPtr->timestamp     = 0;
    sharedMemPtr->scan_count    = 0;
    sharedMemPtr->total_entered = 0;
    sharedMemPtr->total_exited  = 0;
    sharedMemPtr->is_empty.store(true);
    sharedMemPtr->simulation_over.store(false);

    sharedMemPtr->seq.store(2, std::memory_order_release);
}

/* [Lab4_5 Task 2.1] Publish the sweep that pollAirspace() just assembled.
 *
 * The seqlock around the copy is what lets the Computer System and the Display
 * read concurrently without a mutex and without ever observing half a sweep:
 * the counter is made odd before the payload is touched and even again
 * afterwards, so a reader that samples an odd value, or two different values,
 * simply retries. The writer is a hard periodic task and never blocks behind
 * a reader, which is the property a mutex would have cost us.
 */
void Radar::writeToSharedMemory()
{
    if (!sharedMemPtr) return;

    std::lock_guard<std::mutex> lock(bufferSwitchMutex);
    std::vector<msg_plane_info>& activeBuffer = getActiveBuffer();

    int n = static_cast<int>(activeBuffer.size());
    if (n > MAX_PLANES_IN_SHM) n = MAX_PLANES_IN_SHM;   /* never overrun     */

    /* --- enter the write side of the seqlock --- */
    sharedMemPtr->seq.fetch_add(1, std::memory_order_acq_rel);   /* -> odd   */

    sharedMemPtr->timestamp     = tick_counter_ref.load(std::memory_order_relaxed);
    sharedMemPtr->count         = n;
    sharedMemPtr->total_entered = totalEntered;
    sharedMemPtr->total_exited  = totalExited;
    ++sharedMemPtr->scan_count;

    if (n > 0) {
        std::memcpy(sharedMemPtr->plane_data, activeBuffer.data(),
                    static_cast<std::size_t>(n) * sizeof(msg_plane_info));
        sharedMemPtr->start = true;
        sharedMemPtr->is_empty.store(false);
    } else {
        std::memset(sharedMemPtr->plane_data, 0, sizeof(sharedMemPtr->plane_data));
        sharedMemPtr->is_empty.store(true);
    }

    sharedMemPtr->seq.fetch_add(1, std::memory_order_acq_rel);   /* -> even  */
}

void Radar::markSimulationOver()
{
    if (!sharedMemPtr) return;
    sharedMemPtr->is_empty.store(true);
    sharedMemPtr->simulation_over.store(true);
}

std::vector<msg_plane_info>& Radar::getActiveBuffer()
{
    return planesInAirspaceData[activeBufferIndex.load()];
}

/* ------------------------------------------------------------------------- */
/*  PSR: arrivals and departures                                             */
/* ------------------------------------------------------------------------- */

/* [Lab4 Task 0] The channel name carries the group prefix from ATCConfig.h. */
void Radar::ListenAirspaceArrivalAndDeparture()
{
    atc_set_priority(PRIO_RADAR);

    Radar_channel = name_attach(nullptr, ATC_RADAR_CHANNEL, 0);
    if (Radar_channel == nullptr) {
        std::cerr << "Failed to create channel for Radar ('"
                  << ATC_RADAR_CHANNEL << "'): " << std::strerror(errno) << "\n";
        stopThreads.store(true);
        return;
    }
    std::cout << "Radar: listening on channel '" << ATC_RADAR_CHANNEL << "'\n";

    /* Cache the channel id: this thread owns the channel and detaches it on
     * the way out, so no other thread can invalidate the handle underneath. */
    const int radarChid = Radar_channel->chid;

    while (!stopThreads.load()) {
        Message msg;
        std::memset(&msg, 0, sizeof(msg));

        /* A bounded receive, so that stopThreads is re-tested at least four
         * times a second and shutdown never waits on a peer that will not
         * send again. */
        const int rcvid = atc_MsgReceiveTimeout(radarChid, &msg, sizeof(msg), 250);
        if (rcvid < 0)  continue;      /* timeout: re-test stopThreads       */
        if (rcvid == 0) continue;      /* pulse                              */

        /* Acknowledge with the aircraft's own ID, as the template does. */
        int msg_ret = msg.planeID;
        MsgReply(rcvid, 0, &msg_ret, sizeof(msg_ret));

        switch (msg.type) {
        case MessageType::ENTER_AIRSPACE:
            addPlaneToAirspace(msg);
            break;
        case MessageType::EXIT_AIRSPACE:
            removePlaneFromAirspace(msg.planeID);
            break;
        default:
            /* Every other type is dropped: this channel carries handoffs. */
            break;
        }
    }

    /* This thread created the channel, so this thread releases it. */
    name_attach_t* ch = Radar_channel;
    Radar_channel = nullptr;
    if (ch) name_detach(ch, 0);
}

void Radar::addPlaneToAirspace(Message msg)
{
    {
        std::lock_guard<std::mutex> lock(airspaceMutex);
        planesInAirspace.insert(msg.planeID);
        ++totalEntered;
    }
    std::cout << "Plane " << msg.planeID << " added to airspace\n";
}

void Radar::removePlaneFromAirspace(int planeID)
{
    {
        std::lock_guard<std::mutex> lock(airspaceMutex);
        planesInAirspace.erase(planeID);
        ++totalExited;
    }
    dropConnection(planeID);           /* the channel is about to disappear */
    std::cout << "Plane " << planeID << " removed from airspace\n";
}

/* ------------------------------------------------------------------------- */
/*  SSR: periodic sweep                                                      */
/* ------------------------------------------------------------------------- */

void Radar::ListenUpdatePosition()
{
    atc_set_priority(PRIO_RADAR);

    while (!stopThreads.load()) {
        if (!timer.waitTimer()) break;
        if (stopThreads.load()) break;

        timer.tick();

        bool empty;
        {
            std::lock_guard<std::mutex> lock(airspaceMutex);
            empty = planesInAirspace.empty();
        }

        if (!empty) {
            pollAirspace();        /* interrogate every tracked aircraft    */
            writeToSharedMemory(); /* republish the picture                 */
            wasAirspaceEmpty = false;
        } else if (!wasAirspaceEmpty) {
            /* Publish the empty picture exactly once on the transition, so
             * downstream readers learn the sector has drained. */
            writeToSharedMemory();
            wasAirspaceEmpty = true;
        }

        const double ms = timer.tock();
        if (sweepSamples == 0 || ms < bestMs) bestMs = ms;
        if (ms > worstMs) worstMs = ms;
        totalMs += ms;
        ++sweepSamples;
    }
    overruns = timer.overruns();
}

void Radar::pollAirspace()
{
    /* Snapshot the track list so the sweep never holds airspaceMutex while
     * doing IPC: an ENTER/EXIT handoff must not wait for a sweep to finish. */
    std::unordered_set<int> planesToPoll;
    {
        std::lock_guard<std::mutex> lock(airspaceMutex);
        planesToPoll = planesInAirspace;
    }

    const int inactiveBufferIndex = (activeBufferIndex.load() + 1) % 2;
    std::vector<msg_plane_info>& inactiveBuffer = planesInAirspaceData[inactiveBufferIndex];
    inactiveBuffer.clear();
    inactiveBuffer.reserve(planesToPoll.size());

    for (int planeID : planesToPoll) {
        try {
            inactiveBuffer.emplace_back(getAircraftData(planeID));
        } catch (const std::exception&) {
            /* The aircraft left the sector between the snapshot and the
             * interrogation; its track is simply absent from this sweep. */
            dropConnection(planeID);
            continue;
        }
    }

    /* The buffers are swapped ONCE, here, after the sweep is complete. The
     * template swapped inside the loop, so readers could see a buffer that
     * still had aircraft missing from it. */
    {
        std::lock_guard<std::mutex> lock(bufferSwitchMutex);
        activeBufferIndex.store(inactiveBufferIndex);
    }
}

/* [Lab4 Task 0] Interrogate one aircraft on "<group>_plane<id>". */
int Radar::connectionFor(int planeID)
{
    {
        std::lock_guard<std::mutex> lock(connMutex);
        auto it = planeConnections.find(planeID);
        if (it != planeConnections.end() && it->second != -1) return it->second;
    }

    std::ostringstream os;
    os << ATC_PLANE_CHANNEL_PREFIX << planeID;
    const std::string name = os.str();

    const int coid = name_open(name.c_str(), 0);
    if (coid == -1) return -1;

    std::lock_guard<std::mutex> lock(connMutex);
    planeConnections[planeID] = coid;
    return coid;
}

void Radar::dropConnection(int planeID)
{
    int coid = -1;
    {
        std::lock_guard<std::mutex> lock(connMutex);
        auto it = planeConnections.find(planeID);
        if (it == planeConnections.end()) return;
        coid = it->second;
        planeConnections.erase(it);
    }
    if (coid != -1) name_close(coid);
}

msg_plane_info Radar::getAircraftData(int id)
{
    /* The connection is cached for the lifetime of the track. The template
     * opened and closed one per interrogation, i.e. N connection setups and
     * teardowns every second, which dominated the sweep's execution time. */
    const int plane_channel = connectionFor(id);
    if (plane_channel == -1)
        throw std::runtime_error("Radar: cannot reach aircraft channel");

    Message requestMsg;
    std::memset(&requestMsg, 0, sizeof(requestMsg));
    requestMsg.header  = false;                       /* periodic message   */
    requestMsg.type    = MessageType::REQUEST_POSITION;
    requestMsg.planeID = id;
    requestMsg.data    = nullptr;

    Message receiveMessage;
    std::memset(&receiveMessage, 0, sizeof(receiveMessage));

    if (MsgSend(plane_channel, &requestMsg, sizeof(requestMsg),
                &receiveMessage, sizeof(receiveMessage)) == -1) {
        dropConnection(id);
        throw std::runtime_error("Radar: interrogation failed");
    }

    if (receiveMessage.type != MessageType::POSITION_UPDATE)
        throw std::runtime_error("Radar: unexpected reply to interrogation");

    /* Read the record BY VALUE. The template did
     *     *static_cast<msg_plane_info*>(receiveMessage.data)
     * which dereferenced a pointer into the replying thread's dead stack
     * frame. See the note in Msg_structs.h. */
    return receiveMessage.payload;
}
