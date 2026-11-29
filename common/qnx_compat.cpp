/*
 * ============================================================================
 *  qnx_compat.cpp  --  implementation of the POSIX shim declared in
 *                      qnx_compat.h, plus the two helpers that exist on BOTH
 *                      platforms (atc_set_priority, atc_MsgReceiveTimeout).
 *  See qnx_compat.h for the design rationale.
 * ============================================================================
 */
#include "ATCPlatform.h"
#include "ATCConfig.h"

#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#include <string>
#include <vector>
#include <map>
#include <atomic>
#include <mutex>
#include <memory>
#include <pthread.h>
#include <sched.h>
#include <time.h>

/* ========================================================================= */
/*  Portable helpers available on QNX and on the host                        */
/* ========================================================================= */

double atc_monotonic_seconds()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void atc_sleep_ms(int milliseconds)
{
    if (milliseconds <= 0) return;
    struct timespec ts;
    ts.tv_sec  = milliseconds / 1000;
    ts.tv_nsec = static_cast<long>(milliseconds % 1000) * 1000000L;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) { /* resume */ }
}

bool atc_set_priority(int priority)
{
    struct sched_param param;
    std::memset(&param, 0, sizeof(param));

    const int lo = sched_get_priority_min(SCHED_FIFO);
    const int hi = sched_get_priority_max(SCHED_FIFO);

    /* QNX exposes 1..63, which is exactly the range ATCConfig.h uses, so the
     * values pass through untouched.  A host kernel may use a different range
     * (Linux: 1..99); the values are then clamped rather than rescaled, which
     * preserves the ORDER of the priorities -- and the order is all the
     * rate-monotonic argument depends on. */
    int wanted = priority;
    if (wanted < lo) wanted = lo;
    if (wanted > hi) wanted = hi;
    param.sched_priority = wanted;

    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0)
        return true;

    static bool warned = false;
    if (!warned) {
        warned = true;
        std::fprintf(stderr,
            "[sched] SCHED_FIFO priority %d refused (%s).\n"
            "[sched] The system keeps running under the default policy: it is\n"
            "[sched] functionally identical but the rate-monotonic guarantees\n"
            "[sched] are not enforced. Run as root (QNX) or with sudo /\n"
            "[sched] CAP_SYS_NICE (Linux) to obtain the documented priorities.\n",
            priority, std::strerror(errno));
    }
    return false;
}

#if ATC_ON_QNX
/* ------------------------------------------------------------------ QNX ---
 * Neutrino offers TimerTimeout(), which arms a one-shot kernel timeout that
 * applies to the NEXT blocking state the thread enters.  Combined with
 * MsgReceive() that yields a receive with a deadline.
 * ------------------------------------------------------------------------- */
int atc_MsgReceiveTimeout(int chid, void* buf, std::size_t bytes, int timeout_ms)
{
    std::uint64_t timeout = static_cast<std::uint64_t>(timeout_ms) * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr);

    int rcvid = MsgReceive(chid, buf, bytes, nullptr);
    if (rcvid == -1 && errno == ETIMEDOUT) return -1;
    return rcvid;
}
#endif

#if !ATC_ON_QNX
/* ========================================================================= */
/*  Host shim                                                                */
/* ========================================================================= */

#include <sys/socket.h>
#include <sys/un.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>

namespace {

constexpr int    RCVID_BASE   = 0x40000000;
constexpr int    COID_BASE    = 0x00010000;
constexpr std::size_t MAX_FRAME = 65536;

struct Channel {
    int         chid      = -1;
    int         listen_fd = -1;   /* -1 for an unnamed (pulse-only) channel */
    std::string path;             /* filesystem socket path, for unlink     */
    int         pulse_r   = -1;
    int         pulse_w   = -1;
    std::vector<int> clients;
    std::mutex  mtx;
    std::atomic<bool> destroyed{false};
};

struct Conn {
    int   coid     = -1;
    int   fd       = -1;    /* socket to a named channel                    */
    bool  isPulse  = false; /* true: a local pulse connection               */
    int   pulseChid= -1;
    std::mutex mtx;         /* serialises one send/reply rendezvous          */
};

/* Channels and connections are owned by shared_ptr, and every operation holds
 * one for its whole duration.  That is what makes tearing a channel down while
 * another thread is blocked receiving on it safe: the receiver keeps the object
 * alive, observes `destroyed`, and returns an error instead of touching freed
 * memory.  An earlier revision deleted the Channel inside ChannelDestroy() and
 * a receiver blocked in poll() then dereferenced it and polled recycled file
 * descriptors, which hung shutdown. */
std::mutex                                 g_tableMtx;
std::map<int, std::shared_ptr<Channel> >   g_channels;
std::map<int, std::shared_ptr<Conn> >      g_conns;
int                                        g_nextChid = 1;
int                                        g_nextCoid = COID_BASE;

/* Writing to a peer that has gone away must fail with EPIPE, not kill us. */
struct SigPipeGuard {
    SigPipeGuard() { ::signal(SIGPIPE, SIG_IGN); }
} g_sigPipeGuard;

std::string socketPath(const char* name)
{
    const char* dir = std::getenv("ATC_IPC_DIR");
    if (!dir || !*dir) dir = "/tmp";
    return std::string(dir) + "/atc_" + name + ".sock";
}

std::shared_ptr<Channel> findChannel(int chid)
{
    std::lock_guard<std::mutex> lk(g_tableMtx);
    auto it = g_channels.find(chid);
    return it == g_channels.end() ? std::shared_ptr<Channel>() : it->second;
}

std::shared_ptr<Conn> findConn(int coid)
{
    std::lock_guard<std::mutex> lk(g_tableMtx);
    auto it = g_conns.find(coid);
    return it == g_conns.end() ? std::shared_ptr<Conn>() : it->second;
}

bool writeAll(int fd, const void* p, std::size_t n)
{
    const char* c = static_cast<const char*>(p);
    while (n) {
        ssize_t w = ::write(fd, c, n);
        if (w > 0) { c += w; n -= static_cast<std::size_t>(w); continue; }
        if (w < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

bool readAll(int fd, void* p, std::size_t n)
{
    char* c = static_cast<char*>(p);
    while (n) {
        ssize_t r = ::read(fd, c, n);
        if (r > 0) { c += r; n -= static_cast<std::size_t>(r); continue; }
        if (r == 0) return false;                      /* peer closed        */
        if (r < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

/* One frame == 4-byte little-endian length followed by that many bytes.  The
 * length prefix is what lets a reply be truncated to the sender's buffer
 * without ever leaving unread bytes in the stream. */
bool sendFrame(int fd, const void* p, std::size_t n)
{
    if (n > MAX_FRAME) n = MAX_FRAME;
    std::vector<char> frame(4 + n);
    const std::uint32_t len = static_cast<std::uint32_t>(n);
    frame[0] = static_cast<char>( len        & 0xFF);
    frame[1] = static_cast<char>((len >>  8) & 0xFF);
    frame[2] = static_cast<char>((len >> 16) & 0xFF);
    frame[3] = static_cast<char>((len >> 24) & 0xFF);
    if (n && p) std::memcpy(frame.data() + 4, p, n);
    return writeAll(fd, frame.data(), frame.size());
}

/* 1 = frame read, 0 = peer closed, -1 = error */
int recvFrame(int fd, std::vector<char>& out)
{
    unsigned char hdr[4];
    if (!readAll(fd, hdr, 4)) return 0;
    const std::uint32_t len = static_cast<std::uint32_t>(hdr[0])
                            | (static_cast<std::uint32_t>(hdr[1]) <<  8)
                            | (static_cast<std::uint32_t>(hdr[2]) << 16)
                            | (static_cast<std::uint32_t>(hdr[3]) << 24);
    if (len > MAX_FRAME) return -1;
    out.resize(len);
    if (len && !readAll(fd, out.data(), len)) return 0;
    return 1;
}

/* Core of MsgReceive.  `chid` rather than a Channel* is taken deliberately: the
 * channel is re-resolved on every iteration so a concurrent ChannelDestroy()
 * ends the receive instead of corrupting it.  `timeout_ms` is a DEADLINE for
 * the whole call, not a per-poll timeout, so housekeeping iterations (a peer
 * connecting or disconnecting) cannot extend it indefinitely.
 * timeout_ms < 0 blocks until something arrives. */
int receiveOn(int chid, void* msg, std::size_t bytes, int timeout_ms,
              bool pulseOnly)
{
    const double deadline = (timeout_ms >= 0)
        ? atc_monotonic_seconds() + timeout_ms / 1000.0
        : 0.0;

    for (;;) {
        std::shared_ptr<Channel> ch = findChannel(chid);
        if (!ch || ch->destroyed.load()) { errno = ESRCH; return -1; }

        int wait_ms = -1;
        if (timeout_ms >= 0) {
            const double left = deadline - atc_monotonic_seconds();
            if (left <= 0.0) { errno = ETIMEDOUT; return -1; }
            wait_ms = static_cast<int>(left * 1000.0);
            if (wait_ms < 1) wait_ms = 1;
        }

        /* Snapshot the descriptor set under the lock, then poll WITHOUT it so
         * a peer connecting or disconnecting is never blocked by a reader. */
        std::vector<pollfd> pfds;
        std::vector<int>    clientSnapshot;
        bool havePulse = false, haveListen = false;
        {
            std::lock_guard<std::mutex> lk(ch->mtx);
            if (ch->pulse_r >= 0) {
                pfds.push_back({ch->pulse_r, POLLIN, 0});
                havePulse = true;
            }
            if (!pulseOnly) {
                if (ch->listen_fd >= 0) {
                    pfds.push_back({ch->listen_fd, POLLIN, 0});
                    haveListen = true;
                }
                clientSnapshot = ch->clients;
                for (int fd : clientSnapshot) pfds.push_back({fd, POLLIN, 0});
            }
        }
        if (pfds.empty()) { errno = ESRCH; return -1; }

        int rc = ::poll(pfds.data(), pfds.size(), wait_ms);
        if (rc < 0) { if (errno == EINTR) continue; return -1; }
        if (rc == 0) {
            if (timeout_ms >= 0) { errno = ETIMEDOUT; return -1; }
            continue;
        }
        if (ch->destroyed.load()) { errno = ESRCH; return -1; }

        std::size_t idx = 0;

        /* 1. A timer pulse releases the task; QNX reports pulses as rcvid 0. */
        if (havePulse) {
            if (pfds[idx].revents & POLLIN) {
                char b;
                ssize_t n = ::read(ch->pulse_r, &b, 1);
                if (n <= 0) { errno = ESRCH; return -1; }
                return 0;
            }
            if (pfds[idx].revents & (POLLERR | POLLNVAL)) { errno = ESRCH; return -1; }
            ++idx;
        }
        if (pulseOnly) continue;

        /* 2. A new peer: accept it and resume polling. */
        if (haveListen) {
            if (pfds[idx].revents & POLLIN) {
                int cfd = ::accept(ch->listen_fd, nullptr, nullptr);
                if (cfd >= 0) {
                    std::lock_guard<std::mutex> lk(ch->mtx);
                    if (ch->destroyed.load()) { ::close(cfd); errno = ESRCH; return -1; }
                    ch->clients.push_back(cfd);
                }
                continue;
            }
            if (pfds[idx].revents & (POLLERR | POLLNVAL)) { errno = ESRCH; return -1; }
            ++idx;
        }

        /* 3. A request from a connected peer. */
        for (std::size_t i = 0; i < clientSnapshot.size(); ++i, ++idx) {
            if (!(pfds[idx].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL))) continue;
            const int fd = clientSnapshot[i];

            std::vector<char> frame;
            const int r = recvFrame(fd, frame);
            if (r <= 0) {                       /* peer gone: forget it      */
                {
                    std::lock_guard<std::mutex> lk(ch->mtx);
                    for (auto it = ch->clients.begin(); it != ch->clients.end(); ++it)
                        if (*it == fd) { ch->clients.erase(it); break; }
                }
                ::close(fd);
                break;                          /* re-poll with a fresh set  */
            }
            const std::size_t n = frame.size() < bytes ? frame.size() : bytes;
            if (n && msg) std::memcpy(msg, frame.data(), n);
            return RCVID_BASE + fd;
        }
    }
}

} /* anonymous namespace */

/* ----------------------------------------------------------- name service - */

name_attach_t* name_attach(void* /*dispatch*/, const char* name, unsigned /*flags*/)
{
    if (!name) { errno = EINVAL; return nullptr; }

    const std::string path = socketPath(name);
    if (path.size() >= sizeof(sockaddr_un::sun_path)) { errno = ENAMETOOLONG; return nullptr; }

    int lfd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (lfd < 0) return nullptr;

    ::unlink(path.c_str());   /* clear a socket left by an earlier crash */

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);

    if (::bind(lfd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(lfd, 64) < 0) {
        ::close(lfd);
        return nullptr;
    }

    int pipefd[2];
    if (::pipe(pipefd) < 0) { ::close(lfd); ::unlink(path.c_str()); return nullptr; }

    std::shared_ptr<Channel> ch(new Channel());
    ch->listen_fd = lfd;
    ch->path      = path;
    ch->pulse_r   = pipefd[0];
    ch->pulse_w   = pipefd[1];
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        ch->chid = g_nextChid++;
        g_channels[ch->chid] = ch;
    }

    name_attach_t* at = new name_attach_t();
    at->chid = ch->chid;
    at->dpp  = 0;
    std::strncpy(at->name, name, sizeof(at->name) - 1);
    return at;
}

int name_detach(name_attach_t* attach, unsigned /*flags*/)
{
    if (!attach) { errno = EINVAL; return -1; }
    ChannelDestroy(attach->chid);
    delete attach;
    return 0;
}

int name_open(const char* name, int /*flags*/)
{
    if (!name) { errno = EINVAL; return -1; }

    const std::string path = socketPath(name);
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;          /* caller decides whether to retry, as on QNX */
    }

    std::shared_ptr<Conn> c(new Conn());
    c->fd = fd;
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        c->coid = g_nextCoid++;
        g_conns[c->coid] = c;
    }
    return c->coid;
}

int name_close(int coid) { return ConnectDetach(coid); }

/* --------------------------------------------------------------- channels - */

int ChannelCreate(unsigned /*flags*/)
{
    int pipefd[2];
    if (::pipe(pipefd) < 0) return -1;

    std::shared_ptr<Channel> ch(new Channel());
    ch->pulse_r = pipefd[0];
    ch->pulse_w = pipefd[1];
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        ch->chid = g_nextChid++;
        g_channels[ch->chid] = ch;
    }
    return ch->chid;
}

int ChannelDestroy(int chid)
{
    std::shared_ptr<Channel> ch;
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        auto it = g_channels.find(chid);
        if (it == g_channels.end()) { errno = ESRCH; return -1; }
        ch = it->second;
        g_channels.erase(it);
    }

    /* Mark first, then close: a receiver blocked in poll() re-checks the flag
     * as soon as poll returns and leaves without touching a stale descriptor.
     * The Channel itself stays alive until the last shared_ptr goes away. */
    ch->destroyed.store(true);

    std::lock_guard<std::mutex> lk(ch->mtx);
    for (int fd : ch->clients) ::close(fd);
    ch->clients.clear();
    if (ch->listen_fd >= 0) { ::close(ch->listen_fd); ch->listen_fd = -1; }
    if (!ch->path.empty())  { ::unlink(ch->path.c_str()); ch->path.clear(); }
    if (ch->pulse_w >= 0)   { ::close(ch->pulse_w); ch->pulse_w = -1; }
    if (ch->pulse_r >= 0)   { ::close(ch->pulse_r); ch->pulse_r = -1; }
    return 0;
}

int ConnectAttach(std::uint32_t /*nd*/, pid_t /*pid*/, int chid,
                  unsigned /*index*/, int /*flags*/)
{
    if (!findChannel(chid)) { errno = ESRCH; return -1; }

    std::shared_ptr<Conn> c(new Conn());
    c->isPulse   = true;
    c->pulseChid = chid;
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        c->coid = g_nextCoid++;
        g_conns[c->coid] = c;
    }
    return c->coid;
}

int ConnectDetach(int coid)
{
    std::shared_ptr<Conn> c;
    {
        std::lock_guard<std::mutex> lk(g_tableMtx);
        auto it = g_conns.find(coid);
        if (it == g_conns.end()) { errno = ESRCH; return -1; }
        c = it->second;
        g_conns.erase(it);
    }
    std::lock_guard<std::mutex> lk(c->mtx);
    if (c->fd >= 0) { ::close(c->fd); c->fd = -1; }
    return 0;
}

/* -------------------------------------------------------------- messaging - */

int MsgSend(int coid, const void* smsg, std::size_t sbytes,
            void* rmsg, std::size_t rbytes)
{
    std::shared_ptr<Conn> c = findConn(coid);
    if (!c) { errno = ESRCH; return -1; }

    if (c->isPulse) return MsgSendPulse(coid, 0, 0, 0);

    /* One rendezvous at a time per connection: send the request, then stay
     * blocked until the peer replies -- QNX SEND-blocked then REPLY-blocked. */
    std::lock_guard<std::mutex> lk(c->mtx);

    if (!sendFrame(c->fd, smsg, sbytes)) return -1;

    std::vector<char> reply;
    const int r = recvFrame(c->fd, reply);
    if (r <= 0) { errno = (r == 0) ? ECONNRESET : errno; return -1; }

    if (rmsg && rbytes) {
        const std::size_t n = reply.size() < rbytes ? reply.size() : rbytes;
        if (n) std::memcpy(rmsg, reply.data(), n);
    }
    /* A reply longer than rbytes is discarded here, exactly as QNX truncates. */
    return 0;
}

int MsgReceive(int chid, void* msg, std::size_t bytes, void* /*info*/)
{
    return receiveOn(chid, msg, bytes, -1, false);
}

int MsgReceivePulse(int chid, void* pulse, std::size_t bytes, void* /*info*/)
{
    return receiveOn(chid, pulse, bytes, -1, true);
}

int MsgReply(int rcvid, long /*status*/, const void* msg, std::size_t bytes)
{
    if (rcvid < RCVID_BASE) { errno = EINVAL; return -1; }
    const int fd = rcvid - RCVID_BASE;
    return sendFrame(fd, msg, bytes) ? 0 : -1;
}

int MsgSendPulse(int coid, int /*priority*/, int /*code*/, int /*value*/)
{
    std::shared_ptr<Conn> c = findConn(coid);
    if (!c || !c->isPulse) { errno = EINVAL; return -1; }
    std::shared_ptr<Channel> ch = findChannel(c->pulseChid);
    if (!ch || ch->destroyed.load()) { errno = ESRCH; return -1; }

    std::lock_guard<std::mutex> lk(ch->mtx);
    if (ch->pulse_w < 0) { errno = ESRCH; return -1; }

    const char b = 1;
    return writeAll(ch->pulse_w, &b, 1) ? 0 : -1;
}

/* ------------------------------------------------------------ pulse timer - */

void atc_compat_pulse_trampoline(union sigval value)
{
    MsgSendPulse(value.sival_int, 0, 0, 0);
}

/* ---------------------------------------------------------- cycle counter - */

atc_qtime_entry atc_compat_qtime = { 1000000000ULL };

std::uint64_t ClockCycles(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL
         + static_cast<std::uint64_t>(ts.tv_nsec);
}

/* --------------------------------------------------- timed receive (host) - */

int atc_MsgReceiveTimeout(int chid, void* buf, std::size_t bytes, int timeout_ms)
{
    return receiveOn(chid, buf, bytes, timeout_ms, false);
}

#endif /* !ATC_ON_QNX */
