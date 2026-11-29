#ifndef _STUB_SYSPAGE_H
#define _STUB_SYSPAGE_H
#include <stdint.h>
struct qtime_entry { uint64_t cycles_per_sec; uint64_t nsec; };
extern struct qtime_entry *__stub_qtime;
#define SYSPAGE_ENTRY(which) (__stub_qtime)
#endif
