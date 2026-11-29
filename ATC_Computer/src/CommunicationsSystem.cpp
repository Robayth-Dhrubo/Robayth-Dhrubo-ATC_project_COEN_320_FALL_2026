/* CommunicationsSystem.cpp -- see the header for the queueing rationale. */
#include "CommunicationsSystem.h"

#include <sstream>
#include <cstring>
#include <cerrno>

CommunicationsSystem::CommunicationsSystem() : running(false) {}

CommunicationsSystem::~CommunicationsSystem() { stop(); }

void CommunicationsSystem::start()
{
    if (running.exchange(true)) return;
    Communications_System = std::thread(&CommunicationsSystem::HandleCommunications, this);
}

void CommunicationsSystem::stop()
{
    if (!running.exchange(false)) return;
    cv.notify_all();
    if (Communications_System.joinable()) Communications_System.join();
}

bool CommunicationsSystem::send(int aircraftId, const Message_inter_process& m)
{
    {
        std::lock_guard<std::mutex> lock(mtx);
        if (queue.size() >= MAX_QUEUE) {
            ++failed_;
            std::cerr << "Comms: queue full, order for aircraft "
                      << aircraftId << " dropped\n";
            return false;
        }
        queue.push_back(Pending{aircraftId, m});
    }
    cv.notify_one();
    return true;
}

void CommunicationsSystem::HandleCommunications()
{
    atc_set_priority(PRIO_COMPUTER);

    while (running.load()) {
        Pending item;
        {
            std::unique_lock<std::mutex> lock(mtx);
            cv.wait_for(lock, std::chrono::milliseconds(200),
                        [this] { return !queue.empty() || !running.load(); });
            if (!running.load() && queue.empty()) break;
            if (queue.empty()) continue;
            item = queue.front();
            queue.pop_front();
        }
        messageAircraft(item.msg);
    }
}

void CommunicationsSystem::messageAircraft(const Message_inter_process& msg)
{
    /* Orders are addressed to "<group>_plane<id>", the channel each aircraft
     * registers for its transponder. */
    std::ostringstream os;
    os << ATC_PLANE_CHANNEL_PREFIX << msg.planeID;
    const std::string name = os.str();

    const int coid = name_open(name.c_str(), 0);
    if (coid == -1) {
        /* Not an error worth alarming about: the aircraft may legitimately
         * have left the sector between the operator typing the order and the
         * worker picking it up. */
        std::cerr << "Comms: aircraft " << msg.planeID
                  << " is not reachable (left the sector?)\n";
        ++failed_;
        return;
    }

    int ack = 0;
    if (MsgSend(coid, &msg, sizeof(msg), &ack, sizeof(ack)) == -1) {
        std::cerr << "Comms: failed to deliver order to aircraft "
                  << msg.planeID << ": " << std::strerror(errno) << "\n";
        ++failed_;
    } else {
        std::cout << "Comms: order delivered to aircraft " << msg.planeID
                  << " (ack " << ack << ")\n";
        ++delivered_;
    }
    name_close(coid);
}
