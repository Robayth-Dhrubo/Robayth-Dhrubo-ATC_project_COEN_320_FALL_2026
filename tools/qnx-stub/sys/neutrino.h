/* Stub declaring the REAL QNX Neutrino 7.x signatures, to type-check the
 * project's QNX code paths off-target. Signatures copied from the QNX SDP
 * headers / docs; bodies deliberately absent (link is not attempted). */
#ifndef _STUB_NEUTRINO_H
#define _STUB_NEUTRINO_H
#include <stdint.h>
#include <sys/types.h>
#include <signal.h>
#include <time.h>

#ifdef __APPLE__
typedef int timer_t;
struct itimerspec {
    struct timespec it_interval, it_value;
};
extern "C" {
int timer_create(clockid_t, struct sigevent*, timer_t*);
int timer_settime(timer_t, int, const struct itimerspec*, struct itimerspec*);
int timer_delete(timer_t);
}
#endif

struct _msg_info {
    uint32_t nd, srcnd; pid_t pid; int32_t tid, chid, scoid, coid;
    int32_t msglen, srcmsglen, dstmsglen; int16_t priority, flags;
    uint32_t reserved;
};
struct _pulse {
    uint16_t type, subtype; int8_t code; uint8_t zero[3];
    union sigval value; int32_t scoid;
};

#define _NTO_SIDE_CHANNEL        0x40000000
#define _NTO_TIMEOUT_RECEIVE     (1 << 1)
#define SIGEV_PULSE_PRIO_INHERIT (-1)

#ifdef __cplusplus
extern "C" {
#endif
int  ChannelCreate(unsigned __flags);
int  ChannelDestroy(int __chid);
int  ConnectAttach(uint32_t __nd, pid_t __pid, int __chid, unsigned __index, int __flags);
int  ConnectDetach(int __coid);
int  MsgSend(int __coid, const void *__smsg, size_t __sbytes, void *__rmsg, size_t __rbytes);
int  MsgReceive(int __chid, void *__msg, size_t __bytes, struct _msg_info *__info);
int  MsgReceivePulse(int __chid, void *__pulse, size_t __bytes, struct _msg_info *__info);
int  MsgReply(int __rcvid, long __status, const void *__msg, size_t __bytes);
int  MsgSendPulse(int __coid, int __priority, int __code, int __value);
int  TimerTimeout(clockid_t __id, int __flags, const struct sigevent *__notify,
                  const uint64_t *__ntime, uint64_t *__otime);
uint64_t ClockCycles(void);
#ifdef __cplusplus
}
#endif

/* QNX defines this as a macro over sigevent's pulse fields. */
#define SIGEV_PULSE_INIT(ev, coid, prio, code, value) \
    do { (ev)->sigev_notify = SIGEV_SIGNAL; \
         (ev)->sigev_signo = (coid); \
         (ev)->sigev_value.sival_int = (value); \
         (void)(prio); (void)(code); } while (0)
#endif
