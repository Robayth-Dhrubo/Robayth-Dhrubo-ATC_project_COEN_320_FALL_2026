/*
 * ============================================================================
 *  ATCTimer.h  --  periodic release mechanism for every periodic task
 * ----------------------------------------------------------------------------
 *  Based on the cTimer/ATCTimer class supplied with the COEN 320 labs and kept
 *  API-compatible with it, with four corrections:
 *
 *    1. the destructor now releases the timer, the connection and the channel
 *       (the original leaked all three on every ATCTimer that went out of
 *       scope, which matters here because one is created per aircraft);
 *    2. waitTimer() reports whether it was released by a pulse or aborted, so
 *       a task can leave its loop instead of blocking for ever at shutdown;
 *    3. cancel() pushes a synthetic pulse, which is how a blocked task is
 *       woken during a clean shutdown;
 *    4. CLOCK_MONOTONIC replaces CLOCK_REALTIME so that an operator adjusting
 *       the system clock cannot stretch or skip a period.
 *
 *  On QNX and Linux, a channel is created,
 *  a connection is attached back to it, and a timer is armed whose expiry is
 *  delivered to that connection as a pulse.  The task then simply blocks in
 *  MsgReceive() until the pulse arrives.  This is the canonical Neutrino
 *  periodic-task pattern from Experiment 2. macOS uses monotonic deadlines.
 * ============================================================================
 */
#ifndef ATCTIMER_H_
#define ATCTIMER_H_

#include "ATCPlatform.h"

#include <cstdio>
#include <cstdint>
#include <iostream>
#include <ctime>
#include <cerrno>
#include <unistd.h>
#include <pthread.h>

#if defined(__APPLE__) && !ATC_ON_QNX
#include <chrono>
#include <condition_variable>
#include <mutex>
#endif

class ATCTimer {
public:
    /* Period expressed as seconds + milliseconds, as in the lab template. */
    ATCTimer(std::uint32_t sec, std::uint32_t msec);
    virtual ~ATCTimer();

    ATCTimer(const ATCTimer&)            = delete;
    ATCTimer& operator=(const ATCTimer&) = delete;

    /* Install a new period and restart the timer. */
    void setTimerSpecification(std::uint32_t sec, std::uint32_t nanosec);

    /* (Re)arm the timer with the current specification. */
    void startTimer();

    /* Block until the next period boundary.
     * Returns true when released by a timer pulse, false when the timer was
     * cancelled or torn down -- the caller should then exit its loop. */
    bool waitTimer();

    /* Release a task blocked in waitTimer() without a period having elapsed. */
    void cancel();

    /* Elapsed-time measurement, used for the execution-time report. */
    void   tick();
    double tock();          /* milliseconds since the matching tick()       */

    /* Number of periods elapsed since construction, and periods missed
     * because the task body overran its deadline. */
    std::uint64_t releases() const { return releases_; }
    std::uint64_t overruns() const { return overruns_; }

private:
#if defined(__APPLE__) && !ATC_ON_QNX
    using Clock = std::chrono::steady_clock;
    Clock::duration period{};
    Clock::time_point deadline{};
    std::mutex timerMutex;
    std::condition_variable timerWake;
    bool cancelled = false;
#else
    int channel_id;
    int connection_id;

    struct sigevent  sig_event;
    struct itimerspec timer_spec;
    timer_t          timer_id;
    bool             timer_created;

    char msg_buffer[256];
#endif

    std::uint64_t cycles_per_sec;
    std::uint64_t tick_cycles, tock_cycles;

    std::uint64_t releases_;
    std::uint64_t overruns_;
    double        periodSeconds_;
    double        lastRelease_;
};

#endif /* ATCTIMER_H_ */
