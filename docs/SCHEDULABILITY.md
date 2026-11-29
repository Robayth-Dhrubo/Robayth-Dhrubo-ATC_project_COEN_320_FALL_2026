# Rate-monotonic schedulability analysis

The project requires the execution time of each process to be measured and the
task set to be tested "for scheduling feasibility using rate monotonic
fixed-priority assignment". This document states the model, the tests and the
result. `tools/rma.cpp` performs the computation; `make rma` runs it.

---

## 1. Model

- Single processor, preemptive, fixed priority (QNX `SCHED_FIFO`).
- Independent periodic tasks; sporadic events are handled by periodic polling,
  so every active task in the system is periodic by construction.
- Deadline equal to period for every task: `Dᵢ = Tᵢ`.
- Priorities assigned by rate monotonic — shortest period, highest priority.
  Ties on the period are broken by criticality, so a transient overload degrades
  display fidelity before it degrades collision prediction.

## 2. Task set

Periods and priorities are defined once, in `common/ATCConfig.h`.

| Task | Tᵢ (ms) | QNX prio | Count |
|---|---|---|---|
| Operator console poll | 500 | 22 | 1 |
| Collision prediction | 1000 | 20 | 1 |
| Radar sweep | 1000 | 18 | 1 |
| Aircraft position update | 1000 | 16 | N |
| Display plan view | 5000 | 12 | 1 |
| Airspace history log | 30000 | 10 | 1 |

Each aircraft is a genuine independent periodic task with its own timer, so the
analysis enumerates all N of them rather than lumping them together.

## 3. Measured execution times

Worst cases from the HIGH LOAD scenario, 28 aircraft (REPORT.md §6.2):

| Task | Cᵢ (ms) |
|---|---|
| Operator console poll | 0.120 |
| Collision prediction | 0.391 |
| Radar sweep | 22.628 |
| Aircraft position update | 0.0765 |
| Display plan view | 0.381 |
| Airspace history log | 1.400 |

The radar figure is deliberately pessimistic: 22.628 ms is the cold-start sweep
that opens a connection to each newly arrived aircraft, against a steady-state
average of 3.193 ms. Using the worst observed value rather than the average is
the right choice for a feasibility argument.

## 4. Sufficient test — utilisation bound

For *n* independent periodic tasks with `Dᵢ = Tᵢ`, rate monotonic is guaranteed
to succeed if

```
U = Σ (Cᵢ / Tᵢ)  ≤  n (2^(1/n) − 1)
```

With 28 aircraft the task set has 33 tasks:

```
U     = 0.0255   (2.55 %)
bound = 0.7005   (70.05 %)
```

The test **passes**, with more than an order of magnitude of margin. Note that
the bound tends to ln 2 ≈ 0.693 as *n* grows, so adding aircraft lowers the
bound slightly while raising U by only 0.0765 ms / 1000 ms each.

## 5. Exact test — response-time analysis

The utilisation bound is only sufficient, so the tool also solves

```
Rᵢ = Cᵢ + Σ over hp(i) of ⌈Rᵢ / Tⱼ⌉ · Cⱼ
```

by fixed-point iteration from `Rᵢ = Cᵢ`. For preemptive fixed-priority
scheduling of independent periodic tasks with `Dᵢ = Tᵢ` this is **necessary and
sufficient**, so it is the test that decides the question. A task is feasible
iff `Rᵢ ≤ Tᵢ`.

Current output:

```
TASK                             T (ms)    C (ms)    R (ms)   PRIO RESULT
------------------------------------------------------------------------------
Operator console poll               500     0.120     0.120     22 OK
Collision prediction               1000     0.391     0.511     20 OK
Radar sweep                        1000    22.628    23.139     18 OK
Aircraft 1 position update         1000     0.076    23.216     16 OK
Aircraft 2 position update         1000     0.076    23.292     16 OK
  ... (identical aircraft)            -         -         -      - 
Aircraft 28 position update        1000     0.076    25.281     16 OK
Display plan view                  5000     0.381    25.662     12 OK
Airspace history log              30000     1.400    27.062     10 OK
```

Every task meets its deadline. The lowest-priority task, the 30-second history
logger, completes 27.1 ms after release against a 30 000 ms deadline.

## 6. Alarm latency

The property that actually matters to safety is how long it takes a predicted
loss of separation to reach the controller. The chain is radar sweep →
collision prediction → alarm message:

```
R(radar sweep)            = 23.139 ms
R(collision prediction)   =  0.511 ms
                            ---------
chain                     = 23.650 ms
budget (one radar period) = 1000    ms
margin                    =  976.350 ms
```

Against the three-minute requirement of the project description the margin is
four orders of magnitude.

## 7. Re-running with your own measurements

Each process prints its measured execution times on exit. Feed them in:

```bash
./build/rma --aircraft 28 --radar 22.6284 --computer 0.3908 \
            --display 0.3812 --operator 0.1200 --history 1.4000 --ac 0.0765
```

The tool exits non-zero if any task misses its deadline, which is why
`scripts/run_tests.sh` includes it as a check.

## 8. Where feasibility is not the binding constraint

Utilization is 2.55 %, so processor time is not what limits this system. In
order, the real limits are the 100-record shared-memory segment, the thread
count (two per aircraft), and the O(N²) growth of alarm traffic in a congested
sector. REPORT.md §7.4 discusses each.

An honest caveat: this analysis assumes independent tasks. The aircraft tasks
and the radar sweep are **not** fully independent — the sweep blocks on a reply
from each transponder. That coupling is why the transponder is a separate thread
at the same priority as its aircraft, and why the measured sweep time is
reported rather than derived: the measurement captures the blocking, and the
measured value is what feeds the analysis above. A fully rigorous treatment
would model it as a shared resource and add a blocking term `Bᵢ` to the
recurrence; with 981 ms of margin the conclusion does not change.
