/*
 * ============================================================================
 *  ATCPlatform.h  --  single switch between native QNX and the host shim
 * ----------------------------------------------------------------------------
 *  The deliverable targets QNX Neutrino (SDP 7.0+) and is built with the QNX
 *  Momentics IDE; on that platform this header simply pulls in the real
 *  Neutrino headers and NOTHING in this project is emulated.
 *
 *  When the same sources are compiled with a host compiler (g++/clang on
 *  Linux) the header instead pulls in qnx_compat.h, which re-implements the
 *  handful of Neutrino services this project uses -- named channels, message
 *  passing and pulse timers -- on top of plain POSIX.  That is what makes the
 *  terminal visualisation runnable on a workstation that is not currently
 *  booted into QNX, without forking the source tree: Aircraft.cpp, Radar.cpp,
 *  ComputerSystem.cpp and Display.cpp are byte-for-byte the same files in both
 *  builds.
 *
 *  Every QNX-specific line in this project lives either here or in
 *  qnx_compat.{h,cpp}.  No subsystem contains a platform conditional.
 * ============================================================================
 */
#ifndef ATCPLATFORM_H_
#define ATCPLATFORM_H_

#if defined(__QNX__) || defined(__QNXNTO__) || defined(ATC_QNX_STUB_CHECK)
#  define ATC_ON_QNX 1
#else
#  define ATC_ON_QNX 0
#endif

#if ATC_ON_QNX
/* ----------------------------- native QNX Neutrino ----------------------- */
#  include <sys/dispatch.h>
#  include <sys/neutrino.h>
#  include <sys/netmgr.h>
#  include <sys/siginfo.h>
#  include <sys/syspage.h>
#  include <sync.h>
#  include <time.h>
#else
/* --------------------------- host compatibility shim --------------------- */
#  include "qnx_compat.h"
#endif

#include <cstddef>
#include <cstdint>

/* ---------------------------------------------------------------------------
 * Services provided on BOTH platforms by qnx_compat.cpp.
 * ------------------------------------------------------------------------- */

/* Raise the calling thread to a fixed real-time priority under SCHED_FIFO.
 * On QNX this directly installs the rate-monotonic priority from ATCConfig.h.
 * On a host it is attempted and, if the process lacks the privilege, reported
 * once on stderr; the system then runs correctly but without timing
 * guarantees.  Returns true when the policy was installed. */
bool atc_set_priority(int priority);

/* Receive on `chid`, giving up after `timeout_ms`.
 *   >0  a message was received, the value is the rcvid to reply to
 *    0  a timer pulse was received (nothing to reply to)
 *   -1  the timeout elapsed, or the channel was torn down
 * This is the mechanism that keeps every periodic task on its own cadence
 * instead of blocking indefinitely on a peer that may never send. */
int atc_MsgReceiveTimeout(int chid, void* buf, std::size_t bytes, int timeout_ms);

/* Monotonic seconds since an arbitrary epoch; used for execution-time
 * measurement and for the wall-clock column in the logs. */
double atc_monotonic_seconds();

/* Sleep for a relative interval, restarting across signal interruptions. */
void atc_sleep_ms(int milliseconds);

#endif /* ATCPLATFORM_H_ */
