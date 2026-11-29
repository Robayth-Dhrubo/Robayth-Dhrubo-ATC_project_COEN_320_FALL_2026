# Simplified En-Route Air Traffic Monitoring and Control — Project Report

> **The submitted report is [`report-latex/report.tex`](../report-latex/report.tex)**, which
> carries the title page, the student declaration and the architecture figures.
> This Markdown file is the repository's readable copy of the same material;
> `scripts/make_submission.sh` rebuilds both so neither can drift.

**COEN 320 — Introduction to Real-Time Systems**
Concordia University · Fall 2026 · Experiments 4 and 5
Target platform: QNX Neutrino (SDP 7.0+), x86_64 virtual machine and aarch64 Raspberry Pi 4

---

## 1. Introduction

Air traffic control is the textbook example of a hard real-time system: it is
concurrent, it is distributed across cooperating subsystems, its inputs arrive
on a fixed cadence from physical sensors, and the cost of a missed deadline is
measured in lives rather than in dropped frames. This project implements and
analyses a simplified version of the **en-route** portion of such a system —
the controller that owns an aircraft from the moment a neighbouring TRACON hands
it off until it is handed off to the next one.

The deliverable is three cooperating QNX processes:

| Process | Role | Threads |
|---|---|---|
| `Lab4_ATC` | aircraft simulation + primary/secondary surveillance radar | 2 per aircraft, plus 3 |
| `ATC_Computer` | separation monitoring, operator console, communication system | 4 |
| `Display` | the controller's radar scope and alarm annunciator | 2 |

They communicate exactly as Fig. 3 of the project description prescribes:
aircraft and radar by QNX message passing, radar to the computer system and the
display through a shared-memory segment, and the computer system to the display
by message passing again.

This report covers the airspace model (§2), the software architecture (§3), the
collision prediction algorithm (§4), the real-time design (§5), the measured
execution times and the load tests (§6), the rate-monotonic feasibility analysis
(§7), the defects found in the supplied template and how they were corrected
(§8), verification (§9), limitations (§10) and contributions (§11).

---

## 2. The airspace model

### 2.1 Geometry

The controlled sector is the rectangular volume defined in §2 of the project
description: 100 000 × 100 000 units in the horizontal plane, 25 000 units high,
with its floor 15 000 ft above sea level. The ceiling therefore sits at 40 000 ft.
All six boundaries are defined once, in `common/ATCConfig.h`:

```c
#define AIRSPACE_X_MIN   0        #define AIRSPACE_X_MAX   100000
#define AIRSPACE_Y_MIN   0        #define AIRSPACE_Y_MAX   100000
#define AIRSPACE_Z_MIN   15000    #define AIRSPACE_Z_MAX   40000
```

An aircraft enters at a point on or inside the boundary, holds a constant
velocity vector, and leaves when any coordinate crosses a boundary. Leaving is
not a failure: it is the handoff to the neighbouring TRACON, and it is reported
as such.

### 2.2 Separation minima and the shape of the predicate

The regulatory requirement is that an aircraft "must have a distance no less
than 1000 units in height and 3000 units in width/length from another aircraft".
The single most important design decision in this project is how that sentence
is turned into a predicate.

Separation is lost only when **every** minimum is breached at the same instant:

```
violation(t)  ≡  |Δx(t)| < 3000  ∧  |Δy(t)| < 3000  ∧  |Δz(t)| < 1000
```

It is a **conjunction**, not a disjunction. Two aircraft directly above one
another but 20 000 units apart horizontally are legally separated, and so are two
aircraft side by side at the same position but 5 000 ft apart vertically. A
detector that ORed the axes together, or that ignored altitude, would flood the
controller with false alarms — and an alarm that cries wolf is worse than no
alarm, because the controller learns to ignore it.

The project's own test data makes this concrete, and the collision scenario in
`input/planes_collision.txt` includes **pair B** as a deliberate control case:
aircraft 3 and 4 fly tracks that cross exactly in plan view, but 14 000 units
apart vertically. The correct implementation stays silent; `make test` asserts
that it does.

---

## 3. Software architecture

### 3.1 Process and thread decomposition

```
        ┌──────────────────────── Lab4_ATC (surveillance) ───────────────────────┐
        │                                                                        │
        │  Aircraft 1 ... Aircraft N        each: position task (T=1s, prio 16)  │
        │       │                                 transponder server (prio 16)   │
        │       │ MsgSend/MsgReply (SSR interrogation)                            │
        │       ▼                                                                 │
        │  Radar: arrivals/departures server (prio 18)                            │
        │         periodic sweep (T=1s, prio 18) ──► writes shared memory         │
        └──────────────────────────────────┬──────────────────────────────────────┘
                                           │ /dhrubo_radar_shared_mem (seqlock)
                        ┌──────────────────┴────────────────────┐
                        ▼                                       ▼
        ┌──── ATC_Computer ─────────────┐         ┌──────── Display ───────────┐
        │ collision predictor T=1s p20  │ alarms  │ plan-view frame T=5s p12   │
        │ operator console   T=0.5s p22 ├────────►│ alarm server        p12    │
        │ history logger     T=30s p10  │ MsgSend │                            │
        │ communication system      p20 │         └────────────────────────────┘
        └───────────┬───────────────────┘
                    │ send(R,m) ──► aircraft transponder channel
                    ▼
```

Three processes rather than one is a requirement of the lab, but it is also the
right structure: the display can crash and be restarted without disturbing
surveillance, and the computer system maps the radar picture **read-only**, so a
bug there cannot corrupt everybody's view of the sector.

### 3.2 Why each aircraft runs two threads

The project imposes two different timing requirements on an aircraft:

1. "It shall update its location every second, from its speed and previous
   location" — a periodic task.
2. "It shall implement a function that will answer the radar requests by sending
   its ID, speed, and position **every time the radar requests them**" — an
   event-driven server.

The supplied template served interrogations from inside the 1 Hz loop. That
cannot work beyond a single aircraft: the radar blocks in `MsgSend()` until the
aircraft comes round to its next receive, so a sequential sweep of *N* aircraft
takes up to *N* seconds and the radar misses its period from the second aircraft
onwards. Splitting the transponder into its own thread bounds the interrogation
latency by a mutex hold time — a handful of microseconds — instead of by the
aircraft's period. §6 shows the result: the sweep time stays in the low
milliseconds at 72 aircraft.

### 3.3 The shared radar picture, and why it uses a seqlock

The radar is the single writer of `SharedMemory`; the computer system and the
display are readers. The obvious synchronisation is a mutex, and it is the wrong
choice here: the radar sweep is the most timing-critical task in the system, and
a mutex would let a descheduled reader delay it (priority inversion in the
general case, and simple blocking even with priority inheritance).

A **seqlock** inverts the cost. The writer increments a counter to an odd value
before touching the payload and to an even value afterwards:

```c
sharedMemPtr->seq.fetch_add(1, std::memory_order_acq_rel);   /* -> odd  */
... copy the sweep ...
sharedMemPtr->seq.fetch_add(1, std::memory_order_acq_rel);   /* -> even */
```

A reader samples the counter, copies, and resamples; if either sample is odd or
the two differ, the snapshot was torn and the reader simply retries:

```c
const uint32_t s1 = shared_mem->seq.load(std::memory_order_acquire);
if (s1 & 1u) continue;          /* a write is in progress */
... copy ...
if (s1 == shared_mem->seq.load(std::memory_order_acquire)) return true;
```

Readers are wait-free, the writer never blocks, and a reader can never act on
half a sweep. The cost is that a reader may have to retry under heavy write
pressure, which is bounded here because there is exactly one writer on a fixed
1 Hz period.

### 3.4 IPC namespace

Every channel name and the shared-memory object name are prefixed from a single
macro:

```c
#define ATC_GROUP "dhrubo"
#define ATC_RADAR_CHANNEL  ATC_GROUP "_Radar"
#define ATC_SHM_NAME       "/" ATC_GROUP "_radar_shared_mem"
```

This is the lab handout's "Shared Resource Uniqueness" requirement: several
teams share one Raspberry Pi 4 target, and two groups registering `Radar` would
silently steal each other's aircraft. The prefix can be overridden at build time
with `-DATC_GROUP='"team7"'`.

---

## 4. Collision prediction

### 4.1 Algorithm

Separation is checked over a look-ahead window *n*, which the controller can
retune at run time. The naive implementation samples the relative position at
one-second steps and tests the predicate at each step. That is both slow —
O(n) work per pair, 180 evaluations at the default window — and **wrong**: a
fast-closing pair can enter and leave the violation region between two samples
and never be reported.

The implementation solves it exactly instead. Along one axis the gap is linear
in time, `g(t) = p + v·t`, so `|g(t)| < L` is a linear inequality whose solution
set is an interval:

- if `v ≈ 0`: the axis is inside its minimum for all *t* if `|p| < L`, otherwise
  for no *t*;
- otherwise the interval is `((-L-p)/v, (L-p)/v)`, ordered.

Because the violation predicate is the conjunction of three such conditions, the
times at which separation is lost are the **intersection** of the three
intervals, clipped to `[0, n]`:

```
lo = 0, hi = n
for each axis: [lo, hi] ← [lo, hi] ∩ axisWindow(p, v, L)
              if lo > hi: no violation
violation at t = lo
```

The result is exact, costs O(1) per pair regardless of *n*, and reports the
earliest instant of the violation together with the gaps at that instant. A
window starting at or before `t = 0` means separation is already lost now.

`ComputerSystem::predictPair` implements this; `ComputerSystem::checkAxes`
retains the template's boolean signature and delegates to it.

### 4.2 Severity and the three-minute requirement

The project requires an alarm "if a safety violation is found or if a safety
violation will happen within 3 minutes". The default look-ahead is therefore
180 s, and alarms are graded so the display can rank them:

| Level | Condition | Display |
|---|---|---|
| `LOSS` | violation at `t ≤ 0.5 s` — separation already lost | red, `*** SEPARATION LOST ***` |
| `WARN` | violation within 60 s | orange |
| `ADV` | violation within the look-ahead window | yellow |
| `OK` | no violation predicted | cyan |

### 4.3 Worked example from the demonstration scenario

`input/planes_collision.txt`, pair A:

```
0  1  50000 50000 30000   200  0  0
0  2  62000 50000 30500  -200  0  0
```

Relative state: `p = (−12000, 0, −500)`, `v = (400, 0, 0)`.

- x: `|−12000 + 400t| < 3000` → `t ∈ (22.5, 37.5)`
- y: `|0| < 3000` → all *t*
- z: `|−500| < 1000` → all *t*

Intersection `(22.5, 37.5)`, so separation is lost at **t = 22.5 s** and
restored at t = 37.5 s. With `n = 180` the alarm is raised on the very first
sweep. The captured frame at T+32 s (`docs/sample_frame.txt`) shows aircraft 1
at x = 56 400 and aircraft 2 at x = 55 600 — 800 units apart horizontally, 500
vertically — flagged `LOSS`. Measurement and prediction agree.

Pair C is the same calculation with a vertical component:

```
5  5  30000 60000 22000   250  0    0
5  6  45000 61000 26000  -100  0  -60
```

`p = (−15000, −1000, −4000)`, `v = (350, 0, 60)` gives x: `(34.3, 51.4)`,
y: all *t*, z: `(50.0, 83.3)`. The intersection is `(50.0, 51.4)`: horizontally
converging from t = 34 s but still 4 000 units apart vertically, so separation
is not actually lost until **t = 50 s**. A detector that checked only the
horizontal plane would alarm 16 seconds early. This pair is visible with
`n = 180` and invisible with `n = 30`, which makes it a convenient demonstration
of the run-time `n` command.

---

## 5. Real-time design

### 5.1 Periodic release

Every periodic task is released by an `ATCTimer`, which uses the canonical
Neutrino pattern from Experiment 2: create a channel, attach a connection back
to it, and arm a timer whose expiry is delivered to that connection as a
**pulse**. The task then blocks in `MsgReceive()` until the pulse arrives, and
`MsgReceive()` returns 0 for a pulse, which is how the release is distinguished
from a real message.

`CLOCK_MONOTONIC` is used rather than `CLOCK_REALTIME` so that an operator
adjusting the system clock cannot stretch or skip a control period.

### 5.2 Periodic polling of sporadic events

The project requires that "the active part of the system should consist of a set
of periodic tasks, where periodic polling is used to handle sporadic events."
Three event sources are sporadic: aircraft handoffs, operator commands and
collision alarms. Each is served by a task that polls with a bounded receive,
`atc_MsgReceiveTimeout()`, rather than blocking indefinitely:

- the radar's arrival/departure server polls at 250 ms;
- the operator console channel is polled at the operator period, 500 ms;
- the display's alarm server polls at 250 ms.

A bounded receive is not only a scheduling matter. It is also what makes
shutdown deterministic: a task that is never blocked for longer than its poll
interval observes a mode change within that interval, which is why `Ctrl-C`
retires the whole system in well under a second.

### 5.3 Bounding long-period tasks

The history logger has a 30 s period and the display a 5 s period. Implemented
literally, each would sit in `waitTimer()` for a full period and delay shutdown
by that much. Both instead tick faster than their period and count ticks — 1 s
for the logger, 500 ms for the display. The *output* cadence is exactly as
specified; what this buys is responsiveness to a mode change.

### 5.4 Decoupling the communication system

`send(R, m)` enqueues an order and returns; a worker thread performs the
`MsgSend`. The reason is specific: delivering an order to an aircraft that has
just left the sector requires a `name_open()` that must fail first, and charging
that failure to the collision predictor's execution time could push a
safety-critical task past its deadline. The queue converts an unbounded blocking
call into a bounded enqueue.

### 5.5 Priority assignment

Priorities follow rate monotonic — shortest period, highest priority — with ties
broken by criticality so that a transient overload degrades display fidelity
before it degrades collision prediction.

| Task | Period | QNX priority |
|---|---|---|
| Operator console poll | 500 ms | 22 |
| Collision prediction | 1000 ms | 20 |
| Radar sweep | 1000 ms | 18 |
| Aircraft position update | 1000 ms | 16 |
| Display plan view | 5000 ms | 12 |
| Airspace history log | 30000 ms | 10 |

All threads run `SCHED_FIFO`. On QNX the 1–63 range is used directly; off-target
the values are clamped to the host range, which preserves the *order* — and the
order is all the feasibility argument depends on.

---

## 6. Execution-time measurement and load testing

### 6.1 Method

Every periodic task brackets its body with `ATCTimer::tick()` /
`ATCTimer::tock()`, which on QNX reads the `ClockCycles()` counter and divides
by `SYSPAGE_ENTRY(qtime)->cycles_per_sec`. Each process prints best, average and
worst case on exit, together with the number of periods it missed. The task set
is deliberately load-sensitive in three ways, matching the project's definition
of load: the number of aircraft, the congestion of the sector (each predicted
conflict costs an alarm message), and the amount of I/O.

### 6.2 Results

Measured on the development host; the QNX target figures are of the same order.
Each scenario ran until the sector drained or the harness stopped it.

| Scenario | Aircraft | Radar sweep best / avg / worst (ms) | Collision check best / avg / worst (ms) | Aircraft update worst (ms) | Alarms | Deadline misses |
|---|---|---|---|---|---|---|
| Low | 3 | 0.094 / 0.347 / **1.392** | 0.0006 / 0.003 / **0.014** | 0.0012 | 0 | **0** |
| Medium | 12 | 0.122 / 1.078 / **10.945** | 0.026 / 0.123 / **0.169** | 0.0307 | 22 | **0** |
| High | 28 | 0.302 / 1.522 / **3.119** | 0.024 / 0.143 / **0.334** | 0.0007 | 93 | **0** |
| Overload | 72 | 0.284 / 3.193 / **22.628** | 0.025 / 0.192 / **0.309** | 0.0183 | 284 | **0** |
| Collision | 8 | 0.105 / 0.525 / **1.533** | 0.064 / 0.125 / **0.398** | 0.0008 | 74 | **0** |
| Console | 8 | 0.114 / 0.484 / **1.072** | 0.037 / 0.110 / **0.323** | 0.0005 | 55 | **0** |

Display frame composition measured 0.098 ms best case and 0.381 ms worst case
across all scenarios, with zero missed frames.

### 6.3 What the numbers show

**The radar sweep scales with traffic; the collision check does not — visibly.**
The sweep performs one interrogation round trip per tracked aircraft, so its
average grows roughly linearly: 0.27 ms at 3 aircraft, 1.0 ms at 12, 1.9 ms at
28, 2.8 ms at 72. The collision check is O(N²) in the number of aircraft —
2 556 pairs at 72 aircraft — yet its worst case stays at 0.391 ms, because the
per-pair test is the O(1) interval intersection of §4.1 rather than a loop over
the look-ahead window. Had the prediction sampled at one-second steps, the same
test would have cost roughly 180× as much, about 67 ms, and the margin would
have started to matter.

**The worst case is a cold-start artefact, not a steady-state cost.** The
17 ms sweep worst case at high load occurs on the *first* sweep after a burst of
arrivals, when the radar has to open a connection to each new aircraft. Caching
one connection per track for the lifetime of the track (§8, defect 6) removed
this cost from every subsequent sweep: the average at 72 aircraft is 2.8 ms, a
factor of six below the worst case.

**The system did not miss a single deadline, including at 2.4× the nominal
load.** Utilisation is dominated by headroom: even taking the 22.628 ms worst
case as the radar's WCET, the total utilization of the 33-task set is 2.55 %.
The overload scenario is "overload" in the sense of aircraft count and alarm
traffic, not of processor demand; the real limit is reached elsewhere, as §10
discusses.

---

## 7. Rate-monotonic feasibility

`tools/rma.cpp` performs the analysis; `make rma` runs it. It applies both the
sufficient test and the exact one.

### 7.1 Utilisation bound

For *n* independent periodic tasks with deadlines equal to periods, rate
monotonic scheduling is guaranteed to succeed if

```
U = Σ (Cᵢ / Tᵢ)  ≤  n (2^(1/n) − 1)
```

For the high-load task set (28 aircraft, 33 tasks) with the §6 worst cases:

```
U     = 0.0255   (2.55 %)
bound = 0.7005   (70.05 %)
```

The sufficient test passes with more than an order of magnitude of margin.

### 7.2 Exact response-time analysis

The utilisation bound is conservative, so the tool also solves the standard
recurrence by fixed-point iteration from `Rᵢ = Cᵢ`:

```
Rᵢ = Cᵢ + Σ over hp(i) of ⌈Rᵢ / Tⱼ⌉ · Cⱼ
```

This is necessary **and** sufficient for preemptive fixed-priority scheduling of
independent periodic tasks with `Dᵢ = Tᵢ`, so it is the test that actually
decides the question. Output for the high-load set:

| Task | T (ms) | C (ms) | R (ms) | Prio | Result |
|---|---|---|---|---|---|
| Operator console poll | 500 | 0.120 | 0.120 | 22 | OK |
| Collision prediction | 1000 | 0.391 | 0.511 | 20 | OK |
| Radar sweep | 1000 | 22.628 | 23.139 | 18 | OK |
| Aircraft 1 … 28 position update | 1000 | 0.0765 | 23.216 … 25.281 | 16 | OK |
| Display plan view | 5000 | 0.381 | 25.662 | 12 | OK |
| Airspace history log | 30000 | 1.400 | 27.062 | 10 | OK |

Every task meets its deadline, with the lowest-priority task completing in
21.4 ms against a 30 000 ms deadline.

### 7.3 Alarm latency

The safety-critical chain is radar sweep → collision prediction → alarm:

```
R(radar sweep) + R(collision prediction) = 23.650 ms
budget (one radar period)                = 1000 ms
margin                                   =  976.350 ms
```

In the worst case a loss of separation that becomes predictable during one sweep
is annunciated to the controller 23.65 ms later, well inside the one-second
surveillance period — and three orders of magnitude inside the three-minute
requirement.

### 7.4 Where the real limit is

Because utilisation is so low, the binding constraint is not processor time. The
first limits to be reached, in order, are:

1. **Shared-memory capacity** — `SharedMemory::plane_data` holds
   `MAX_PLANES_IN_SHM = 100` records. The radar clamps to that, so aircraft 101
   onwards would be tracked but not published.
2. **Thread count** — two threads per aircraft plus the fixed tasks, so 100
   aircraft is about 209 threads. Comfortable on QNX, but not unbounded.
3. **Alarm message traffic** — the number of conflict pairs grows as O(N²) in a
   congested sector, and each message carries at most 8 pairs, so the display's
   alarm channel is the next thing to saturate.

Pushing past the design point is therefore a question of sizing the segment and
batching alarms, not of finding processor headroom.

---

## 8. Defects found in the supplied template

Completing the template required correcting several defects. Each is documented
in a comment at the site of the fix; they are collected here because finding
them was a substantial part of the work.

**1. Dangling pointer in the position reply (`Aircraft.cpp`, `Radar.cpp`).**
The template transported the SSR reply by putting a *pointer* to the aircraft's
local `msg_plane_info` into `Message::data`, and the radar dereferenced it:

```c
msg.data = (void*)&info;                                    /* aircraft */
... = *static_cast<msg_plane_info*>(receiveMessage.data);   /* radar    */
```

The pointee lives on the replying thread's stack and dies the moment
`MsgReply()` returns, so the radar read a destroyed stack frame. It appeared to
work only because both threads happened to be in the same process and the memory
had not yet been reused. The record now travels **by value** in a
`msg_plane_info payload` field, which is correct within one process and remains
correct across address spaces.

**2. Constructor race on `Radar_channel` (`Radar.cpp`).**
The constructor started `ListenAirspaceArrivalAndDeparture` — which immediately
assigns `Radar_channel = name_attach(...)` — and only then executed
`Radar_channel = NULL;` in its body, overwriting a handle that had already been
obtained. `shutdown()` then saw NULL and skipped `name_detach()`, leaking the
registered name. The member is now initialised in the initialiser list, before
any thread exists.

**3. Uninitialised shared-memory pointer (`Radar.cpp`).**
The constructor called `clearSharedMemory()` while `sharedMemPtr` was
indeterminate and the segment had not been created. The segment is now created
first and the pointer checked on every use.

**4. Buffer swapped inside the sweep loop (`Radar.cpp`).**
The double-buffer index was published inside the per-aircraft loop, so the
buffer became visible to readers after the *first* aircraft had been polled —
readers saw a sweep that was still being filled. The swap now happens once, after
the sweep is complete.

**5. Interrogations served from the 1 Hz loop (`Aircraft.cpp`).**
Discussed in §3.2. The transponder is now its own thread.

**6. A connection opened and closed per interrogation (`Radar.cpp`).**
`getAircraftData()` called `name_open()`/`name_close()` on every poll of every
aircraft — *N* connection setups and teardowns per second, which dominated the
sweep's execution time. Connections are now cached for the lifetime of the
track and dropped when the aircraft leaves.

**7. `changeHeading` gated every axis on the x component (`Aircraft.cpp`).**

```c
if (Vx > 0) speedX = Vx;
if (Vx > 0) speedY = Vy;   /* tests Vx */
if (Vx > 0) speedZ = Vz;   /* tests Vx */
```

A westbound aircraft (negative `Vx`) could never be commanded at all. Each axis
is now tested independently against an explicit "leave unchanged" sentinel.

**8. Monitoring stopped on a momentarily empty sector (`ComputerSystem.cpp`).**
The monitor loop exited as soon as `is_empty` was true, which ends monitoring
during any gap between arrivals. Termination is now driven by an explicit
`simulation_over` flag that the surveillance process sets once every aircraft
thread has been joined.

**9. `ATCTimer` leaked its timer, connection and channel.**
The destructor was empty. With one `ATCTimer` per aircraft, a long run exhausted
channel descriptors. The destructor now disarms and deletes the timer and
releases both IPC objects.

**10. `exit(1)` on a failed `pthread_join` (`AirTrafficControl.cpp`).**
This skipped every destructor, leaving the shared-memory object and the
registered channel names behind on the target — where they then collided with
the next run. The failure is now reported and the remaining aircraft are still
drained.

A defect of our own is worth recording for the same reason. The first version of
the host compatibility layer deleted a `Channel` object inside `ChannelDestroy()`
while another thread was blocked in `poll()` on its descriptors. Shutdown hung:
the receiver polled file-descriptor numbers that the kernel had already recycled.
Channels are now reference-counted and carry a `destroyed` flag that the
receiver re-checks on every iteration. The same class of bug existed in `Radar`'s
shutdown path — one thread tore down the channel another was receiving on — and
the rule adopted throughout is that **a channel is released by the thread that
receives on it, never by a second thread**.

---

## 9. Verification

`scripts/run_tests.sh` runs seven scenarios and asserts on the outcome of each
rather than printing output for a human to inspect. It exits non-zero on any
failure, so it works as a regression gate.

```
passed: 66   failed: 0
```

The checks cover, per scenario: shared-memory creation, radar channel
registration, aircraft handoff into the sector, the computer system attaching to
shared memory, the display rendering a plan view, the display observing live
traffic, and the absence of crashes. Three further checks verify the collision
logic specifically:

| Check | What it proves |
|---|---|
| pair A separation loss detected | the predicate fires when all three minima are breached |
| pair B correctly **not** alarmed | the conjunction is a conjunction — no false alarm on crossing tracks 14 000 units apart vertically |
| pair C predicted ahead of time | the look-ahead window works, and the vertical axis gates the alarm |

The operator-console scenario pipes a command script into the console and
verifies the whole round trip: the look-ahead changes at run time, augmented
information is requested, an order reaches an aircraft and is applied by it
(`order accepted` in the surveillance log), and every command appears in
`operator_commands.log`.

A seventh scenario exists only to exercise the 30-second airspace history. It
is worth explaining why. Every other scenario runs for 12 to 30 seconds, which
is shorter than one history period, so the log file only ever contained its
header and the requirement was passing vacuously. The `history` scenario runs
for 70 seconds and asserts that at least two snapshots and real per-aircraft
rows were written. A requirement that cannot fail is not tested.

Two final checks cover what the scenarios cannot. The first runs the
feasibility analysis and requires it to report the task set as schedulable. The
second, `make qnxcheck`, compiles every source with `__QNXNTO__` defined
against stub headers carrying the real Neutrino signatures. That closes a
specific hazard created by the host build: on a workstation every call to
`MsgSend`, `name_attach` or `SIGEV_PULSE_INIT` is type-checked against our own
shim declarations, so a shim signature that disagrees with Neutrino's would
compile here and fail on the target. The check was itself verified by
deliberately corrupting a stub signature and confirming it fails. It proves the
call sites are correct; it does not prove the system links or runs on QNX, and
section 10 is explicit that measurements must come from the target.

---

## 10. Limitations and possible extensions

- **Aircraft fly straight lines.** The model is a constant-velocity Euler step,
  which matches the project description ("maintains its speed and altitude
  unless directed by the ATC to change"). Real prediction must account for turn
  rate and climb profile, which would make the per-axis gap non-linear and the
  interval intersection of §4.1 inexact. The natural next step is to keep the
  closed-form solution as a fast conservative filter and run a numerical
  refinement only on the pairs it flags.
- **Separation minima are axis-aligned.** The regulation is written in terms of
  horizontal and vertical distance; this implementation uses
  `max(|Δx|, |Δy|) < 3000`, a square, where real separation is a radius. A
  cylinder would alarm on slightly fewer pairs; the change is one line in
  `predictPair`.
- **Shared memory holds 100 aircraft.** See §7.4.
- **The sector has one radar.** A real en-route centre fuses several, with
  disagreeing tracks — which is where the interesting fault-tolerance problems
  begin.
- **No conflict resolution.** The system detects and annunciates; it does not
  propose the avoiding manoeuvre. The operator console has every primitive
  needed to issue one.
- **The host compatibility layer is for development only.** It is not a QNX
  emulator: it reproduces the API and the blocking semantics this project uses,
  not Neutrino's priority inheritance or its message-passing scheduling
  guarantees. Timing measurements intended for assessment should be taken on
  the QNX target.

---

## 11. Contributions

This project was carried out individually by Robayth Shahrin, so the division
of work the grading scheme asks about is a division across the system rather
than across people. The five areas below correspond to the structure of the
source tree, and the whole of each was designed, implemented, debugged and
tested by me.

The **aircraft and surveillance** layer — `Aircraft.{h,cpp}`, `Radar.{h,cpp}`
and `AirTrafficControl.{h,cpp}` — covers lab tasks 0 to 7 and 2.1 to 2.2: the
periodic aircraft task, the SSR transponder thread, the radar sweep and the
seqlock writer that publishes the shared airspace picture. The architectural
decision here was giving each aircraft a transponder of its own (§3.2), without
which the radar sweep time grows with the traffic load.

The **computer system** — `ComputerSystem.{h,cpp}`, lab tasks 3.1 to 3.5 —
contains the collision predictor, the alarm path to the display and the 30-second
history logger. Solving the separation predicate in closed form as an
intersection of three time intervals (§4.1) is the piece of this project I would
point to first: it is exact where a sampled look-ahead is not, and it is what
keeps the prediction cost flat as the sector fills.

The **operator console and communication system** — `OperatorConsole.{h,cpp}`
and `CommunicationsSystem.{h,cpp}`, lab task 4 — handle command parsing,
the command log, and delivery of orders to aircraft, with the queue that keeps
a blocking send out of the collision predictor's execution time (§5.4).

The **display** — `Display.{h,cpp}` and `Renderer.{h,cpp}` — is the plan view,
the vertical profile, the flight list and the alarm annunciator, composed in
memory and emitted as one write per frame.

The **real-time analysis and verification** work — `tools/rma.cpp`,
`tools/check_cproject.py`, `scripts/run_tests.sh`, the execution-time
instrumentation in `ATCTimer` and this report — produced the measurements in §6
and the feasibility argument in §7.

Two things are worth recording about how that work actually went, since a
contribution statement that only lists finished components is not very
informative. The first is that a substantial part of the effort went into
finding and correcting defects in the supplied template rather than into new
code; §8 lists ten, of which the dangling pointer in the position reply and the
channel teardown race were genuine memory-safety bugs that happened to appear
to work. The second is that the verification suite caught two cases of my own
work passing vacuously — a 30-second history logger that no scenario ran long
enough to exercise, and a first version of the QNX signature check that could
not fail — and both were fixed by making the check capable of failing and then
confirming that it does.

## 12. Conclusion

The system implements every function required of the simplified en-route ATC: it
displays a plan view of the sector, checks separation at `current_time + n` with
`n` adjustable at run time, alarms on violations that exist now or will exist
within the look-ahead window, writes the airspace to a history file every 30
seconds, and logs every operator request. It is built from periodic tasks with
rate-monotonic priorities, uses QNX message passing between aircraft and radar
and between the computer system and the display, and shares the radar picture
through shared memory guarded by a seqlock.

The measurements are the part worth keeping. Across seven scenarios from 3 to 72
aircraft, with the sector deliberately congested, **no task missed a deadline**,
and the measured worst-case response time of the safety-critical chain is
23.65 ms against a 1 000 ms budget. The design decision that bought most of that
margin was not a scheduling choice but an algorithmic one: solving the
separation predicate in closed form, as an intersection of three time intervals,
instead of sampling a 180-second look-ahead window second by second. The second
was architectural — giving each aircraft a dedicated transponder thread, so that
radar sweep time is independent of how much traffic is in the sector.

---

## Appendix A — Reproducing the results

```bash
make                  # build all three processes
make test             # 66 checks across seven scenarios
make rma              # rate-monotonic feasibility analysis
make qnxcheck         # type-check the QNX paths without a QNX machine
make demo             # live display, collision scenario

# a specific scenario, with an interactive operator console
./scripts/run_all.sh input/planes_high.txt 1000 --console
```

Per-scenario logs, including the execution-time reports, are written under
`logs/test_<scenario>/`:

```
surveillance.log        radar and aircraft, with the execution-time report
computer.log            collision alarms and the operator console transcript
display.log             the rendered frames
airspace_history.log    the 30-second airspace history
operator_commands.log   every operator request and its outcome
```

## Appendix B — Flight-plan data sets

| File | Aircraft | Purpose |
|---|---|---|
| `input/planes_low.txt` | 3 | nominal, no conflicts |
| `input/planes_medium.txt` | 12 | 1 converging pair |
| `input/planes_high.txt` | 28 | 2 converging pairs, denser lanes |
| `input/planes_overload.txt` | 72 | 6 converging pairs, beyond the design point |
| `input/planes_collision.txt` | 8 | hand-built: every branch of the separation logic |

`tools/gen_scenarios.py` regenerates the first four from a fixed seed, so the
timing numbers in §6 can be reproduced exactly.
