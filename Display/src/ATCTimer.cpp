/* ATCTimer.cpp -- see ATCTimer.h for the design notes. */
#include "ATCTimer.h"

#include <cstring>

#if defined(__APPLE__) && !ATC_ON_QNX

ATCTimer::ATCTimer(std::uint32_t sec, std::uint32_t msec)
    : cycles_per_sec(SYSPAGE_ENTRY(qtime)->cycles_per_sec),
      tick_cycles(0), tock_cycles(0), releases_(0), overruns_(0),
      periodSeconds_(0.0), lastRelease_(0.0)
{
    setTimerSpecification(sec, 1000000u * msec);
}

ATCTimer::~ATCTimer() = default;

void ATCTimer::setTimerSpecification(std::uint32_t sec, std::uint32_t nanosec)
{
    std::lock_guard<std::mutex> lock(timerMutex);
    period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::seconds(sec) + std::chrono::nanoseconds(nanosec));
    deadline = Clock::now() + period;
    cancelled = false;
}

void ATCTimer::startTimer()
{
    std::lock_guard<std::mutex> lock(timerMutex);
    deadline = Clock::now() + period;
    cancelled = false;
}

bool ATCTimer::waitTimer()
{
    std::unique_lock<std::mutex> lock(timerMutex);
    if (period <= Clock::duration::zero() ||
        timerWake.wait_until(lock, deadline, [this] { return cancelled; })) {
        return false;
    }
    const auto missed = (Clock::now() - deadline) / period;
    overruns_ += static_cast<std::uint64_t>(missed);
    deadline += period * (missed + 1);
    ++releases_;
    return true;
}

void ATCTimer::cancel()
{
    {
        std::lock_guard<std::mutex> lock(timerMutex);
        cancelled = true;
    }
    timerWake.notify_one();
}

#else

ATCTimer::ATCTimer(std::uint32_t sec, std::uint32_t msec)
    : channel_id(-1), connection_id(-1), timer_id(), timer_created(false),
      cycles_per_sec(1), tick_cycles(0), tock_cycles(0),
      releases_(0), overruns_(0),
      periodSeconds_(static_cast<double>(sec) + static_cast<double>(msec) / 1000.0),
      lastRelease_(0.0)
{
    std::memset(msg_buffer, 0, sizeof(msg_buffer));
    std::memset(&sig_event, 0, sizeof(sig_event));
    std::memset(&timer_spec, 0, sizeof(timer_spec));

    /* A private channel for this task's pulses, and a connection back to it. */
    channel_id = ChannelCreate(0);
    if (channel_id == -1) {
        std::cerr << "ATCTimer: ChannelCreate failed: " << std::strerror(errno) << "\n";
        return;
    }

    connection_id = ConnectAttach(0, 0, channel_id, 0, 0);
    if (connection_id == -1) {
        std::cerr << "ATCTimer: ConnectAttach failed: " << std::strerror(errno) << "\n";
        ChannelDestroy(channel_id);
        channel_id = -1;
        return;
    }

    /* Timer expiry is delivered as a pulse on that connection. */
    SIGEV_PULSE_INIT(&sig_event, connection_id, SIGEV_PULSE_PRIO_INHERIT, 1, 0);

    /* CLOCK_MONOTONIC, not CLOCK_REALTIME: a period must never be stretched or
     * skipped because somebody stepped the wall clock. */
    if (timer_create(CLOCK_MONOTONIC, &sig_event, &timer_id) == -1) {
        std::cerr << "ATCTimer: timer_create failed: " << std::strerror(errno) << "\n";
        ConnectDetach(connection_id);
        ChannelDestroy(channel_id);
        connection_id = channel_id = -1;
        return;
    }
    timer_created = true;

    cycles_per_sec = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    if (cycles_per_sec == 0) cycles_per_sec = 1;

    setTimerSpecification(sec, 1000000u * msec);   /* ms -> ns */
    lastRelease_ = atc_monotonic_seconds();
}

ATCTimer::~ATCTimer()
{
    /* The template leaked the timer, the connection and the channel; with one
     * ATCTimer per aircraft that exhausts channel descriptors under load. */
    if (timer_created) {
        struct itimerspec off;
        std::memset(&off, 0, sizeof(off));
        timer_settime(timer_id, 0, &off, nullptr);
        timer_delete(timer_id);
        timer_created = false;
    }
    if (connection_id != -1) { ConnectDetach(connection_id); connection_id = -1; }
    if (channel_id    != -1) { ChannelDestroy(channel_id);   channel_id    = -1; }
}

void ATCTimer::setTimerSpecification(std::uint32_t sec, std::uint32_t nanosec)
{
    timer_spec.it_value.tv_sec     = static_cast<time_t>(sec);
    timer_spec.it_value.tv_nsec    = static_cast<long>(nanosec);
    timer_spec.it_interval.tv_sec  = static_cast<time_t>(sec);
    timer_spec.it_interval.tv_nsec = static_cast<long>(nanosec);

    periodSeconds_ = static_cast<double>(sec) +
                     static_cast<double>(nanosec) * 1e-9;

    startTimer();
}

void ATCTimer::startTimer()
{
    if (!timer_created) return;
    if (timer_settime(timer_id, 0, &timer_spec, nullptr) == -1)
        std::cerr << "ATCTimer: timer_settime failed: " << std::strerror(errno) << "\n";
}

bool ATCTimer::waitTimer()
{
    if (channel_id == -1) return false;

    const int rcvid = MsgReceive(channel_id, &msg_buffer, sizeof(msg_buffer), nullptr);
    if (rcvid == -1) return false;          /* channel destroyed or error    */
    if (rcvid  >  0) {                      /* a real message, not a pulse   */
        MsgReply(rcvid, 0, nullptr, 0);
        return true;
    }

    ++releases_;

    /* An overrun is a period boundary that went by while the task body was
     * still running.  Counting them is what makes the overload tests in the
     * report measurable rather than anecdotal. */
    const double now = atc_monotonic_seconds();
    if (lastRelease_ > 0.0 && periodSeconds_ > 0.0) {
        const double slipped = (now - lastRelease_) / periodSeconds_;
        if (slipped > 1.5)
            overruns_ += static_cast<std::uint64_t>(slipped - 0.5);
    }
    lastRelease_ = now;
    return true;
}

void ATCTimer::cancel()
{
    if (connection_id != -1) MsgSendPulse(connection_id, 0, 0, 0);
}

#endif

void ATCTimer::tick() { tick_cycles = ClockCycles(); }

double ATCTimer::tock()
{
    tock_cycles = ClockCycles();
    return static_cast<double>(tock_cycles - tick_cycles) /
           static_cast<double>(cycles_per_sec) * 1000.0;
}
