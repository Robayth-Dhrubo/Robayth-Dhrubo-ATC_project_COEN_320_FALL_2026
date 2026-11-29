/*
 * ============================================================================
 *  CommunicationsSystem.h  --  transmission of controller orders to aircraft
 * ----------------------------------------------------------------------------
 *  "Communication system: This subsystem is responsible for the transmission
 *   of controller commands to the specified aircraft. To send a command m to
 *   an aircraft R over the communication subsystem, the computer system emits
 *   the following command: send(R,m)."
 *
 *  send() only ENQUEUES the order and returns immediately; a dedicated worker
 *  thread performs the MsgSend. That decoupling is deliberate: the Computer
 *  System is a hard periodic task, and a blocking send to an aircraft that has
 *  just left the sector (its channel is gone, so name_open has to fail first)
 *  would otherwise be charged to the collision-prediction task's execution
 *  time and could push it past its deadline. The queue converts an unbounded
 *  blocking call into a bounded enqueue.
 * ============================================================================
 */
#ifndef SRC_COMMUNICATIONSSYSTEM_H_
#define SRC_COMMUNICATIONSSYSTEM_H_

#include <iostream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <atomic>

#include "ATCPlatform.h"
#include "ATCConfig.h"
#include "Msg_structs.h"

class CommunicationsSystem {
public:
    CommunicationsSystem();
    ~CommunicationsSystem();

    CommunicationsSystem(const CommunicationsSystem&)            = delete;
    CommunicationsSystem& operator=(const CommunicationsSystem&) = delete;

    void start();
    void stop();

    /* send(R, m) from the project description. Returns false only when the
     * queue is full, which is reported rather than silently dropped. */
    bool send(int aircraftId, const Message_inter_process& m);

    std::uint64_t delivered() const { return delivered_.load(); }
    std::uint64_t failed()    const { return failed_.load();    }

private:
    void HandleCommunications();                 /* worker thread body      */
    void messageAircraft(const Message_inter_process& msg);

    struct Pending { int aircraftId; Message_inter_process msg; };

    std::thread             Communications_System;
    std::mutex              mtx;
    std::condition_variable cv;
    std::deque<Pending>     queue;
    std::atomic<bool>       running;

    std::atomic<std::uint64_t> delivered_{0};
    std::atomic<std::uint64_t> failed_{0};

    static const std::size_t MAX_QUEUE = 256;
};

#endif /* SRC_COMMUNICATIONSSYSTEM_H_ */
