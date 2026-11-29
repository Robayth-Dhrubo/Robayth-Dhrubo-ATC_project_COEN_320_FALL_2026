/*
 * ============================================================================
 *  qnx_compat.h  --  QNX Neutrino services re-implemented on plain POSIX
 * ----------------------------------------------------------------------------
 *  Compiled ONLY on non-QNX hosts (see ATCPlatform.h).  It exists so the
 *  marked deliverable and the runnable terminal demonstration are the same
 *  source files.
 *
 *  What is emulated, and how:
 *
 *    name_attach / name_detach     a named AF_UNIX listening socket under
 *                                  $ATC_IPC_DIR (default /tmp)
 *    name_open   / name_close      connect() / close() to that socket
 *    MsgSend                       send one framed request, then BLOCK until
 *                                  the peer's MsgReply frame arrives -- the
 *                                  same send-blocked rendezvous QNX provides
 *    MsgReceive                    poll() over the listening socket, every
 *                                  connected peer and an internal pulse pipe;
 *                                  returns a positive rcvid for a message and
 *                                  0 for a pulse, exactly as Neutrino does
 *    MsgReply                      send one framed reply to that rcvid's peer
 *    ChannelCreate / ConnectAttach an unnamed channel carrying only pulses
 *    SIGEV_PULSE_INIT + timer_*    a POSIX timer whose expiry handler pushes a
 *                                  pulse into the channel's pipe
 *    ClockCycles / SYSPAGE_ENTRY   CLOCK_MONOTONIC in nanoseconds, 1e9 "cycles"
 *
 *  Messages are length-prefixed, so a reply larger than the sender's reply
 *  buffer is truncated and discarded rather than desynchronising the stream --
 *  matching QNX, where MsgSend() with a zero-length reply buffer is legal even
 *  though the receiver replies with data.
 * ============================================================================
 */
#ifndef QNX_COMPAT_H_
#define QNX_COMPAT_H_

#if defined(__QNX__) || defined(__QNXNTO__)
#  error "qnx_compat.h must not be compiled on QNX; include ATCPlatform.h instead"
#endif

#include <csignal>
#include <ctime>
#include <cstddef>
#include <cstdint>

/* --------------------------------------------------------------------------
 * Named-channel handle.  Mirrors the QNX type, including the `chid` member
 * that the project reads directly (Radar_channel->chid).
 * -------------------------------------------------------------------------- */
struct _name_attach {
    int  chid;      /* channel identifier                                  */
    int  dpp;       /* unused, present for source compatibility            */
    char name[128]; /* registered name                                     */
};
typedef struct _name_attach name_attach_t;

/* Flags accepted and ignored, for source compatibility with Neutrino. */
#define _NTO_SIDE_CHANNEL        0
#define SIGEV_PULSE_PRIO_INHERIT (-1)
#define ND_LOCAL_NODE            0

/* ------------------------------- name service ---------------------------- */
name_attach_t* name_attach(void* dispatch, const char* name, unsigned flags);
int            name_detach(name_attach_t* attach, unsigned flags);
int            name_open  (const char* name, int flags);
int            name_close (int coid);

/* ------------------------------ channels --------------------------------- */
int ChannelCreate (unsigned flags);
int ChannelDestroy(int chid);
int ConnectAttach (std::uint32_t nd, pid_t pid, int chid, unsigned index, int flags);
int ConnectDetach (int coid);

/* ------------------------------ messaging -------------------------------- */
/* `info` is accepted and ignored; this project never inspects _msg_info. */
int MsgSend       (int coid, const void* smsg, std::size_t sbytes,
                   void* rmsg, std::size_t rbytes);
int MsgReceive    (int chid, void* msg, std::size_t bytes, void* info);
int MsgReply      (int rcvid, long status, const void* msg, std::size_t bytes);
int MsgReceivePulse(int chid, void* pulse, std::size_t bytes, void* info);
int MsgSendPulse  (int coid, int priority, int code, int value);

/* ------------------------------- pulse timers ---------------------------- *
 * SIGEV_PULSE is emulated with SIGEV_THREAD: the expiry handler drops one
 * pulse into the pipe belonging to the channel behind `coid`, so a task
 * blocked in MsgReceive()/MsgReceivePulse() is released exactly as it would be
 * by a Neutrino pulse.
 * ------------------------------------------------------------------------- */
void atc_compat_pulse_trampoline(union sigval value);

#define SIGEV_PULSE_INIT(ev, coid_, prio, code_, value_)                   \
    do {                                                                   \
        (ev)->sigev_notify            = SIGEV_THREAD;                      \
        (ev)->sigev_value.sival_int   = (coid_);                           \
        (ev)->sigev_notify_function   = atc_compat_pulse_trampoline;       \
        (ev)->sigev_notify_attributes = nullptr;                           \
        (void)(prio); (void)(code_); (void)(value_);                       \
    } while (0)

/* ----------------------------- cycle counter ----------------------------- */
std::uint64_t ClockCycles(void);

struct atc_qtime_entry { std::uint64_t cycles_per_sec; };
extern atc_qtime_entry atc_compat_qtime;
/* Only ever used as SYSPAGE_ENTRY(qtime)->cycles_per_sec. */
#define SYSPAGE_ENTRY(which) (&atc_compat_qtime)

#endif /* QNX_COMPAT_H_ */
