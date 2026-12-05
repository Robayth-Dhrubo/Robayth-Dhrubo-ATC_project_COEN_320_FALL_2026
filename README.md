# Simplified En-Route Air Traffic Monitoring and Control (ATC)

**COEN 320 — Introduction to Real-Time Systems · Fall 2026 · Concordia University**
Experiments 4 and 5 — final project

A real-time air traffic control simulation for the **en-route** sector, built on
**QNX Neutrino** message passing, shared memory and rate-monotonic fixed-priority
scheduling. Three cooperating processes monitor a 3-D sector, predict losses of
separation before they happen, and drive a live terminal radar scope.

---

## What it does

The controlled airspace is the volume specified in the project description: a
100 000 × 100 000 rectangle starting 15 000 ft above sea level and 25 000 units
high, so the ceiling is at 40 000 ft. Aircraft are handed off into the sector by
a neighbouring TRACON, cross it at constant velocity, and are handed off out the
far side.

Separation is lost when two aircraft are **simultaneously** closer than 3 000
units horizontally **and** 1 000 units vertically. The system predicts that
condition over an operator-adjustable look-ahead window. Violations within
180 seconds raise a warning. A longer forecast also shows advisories.

| Requirement (project description §3) | Where it is implemented |
|---|---|
| Plan view of the sector every 5 s | `Display/src/Renderer.cpp` |
| Check separation at `current_time + n`, with `n` changeable at run time | `ComputerSystem::predictPair`, console command `n <seconds>` |
| Alarm on a violation now or within 3 minutes | `ComputerSystem::checkCollision` → Display |
| Airspace written to a history file every 30 s | `ComputerSystem::historyLogger` → `airspace_history.log` |
| Operator requests and commands logged | `OperatorConsole::logCommand` → `operator_commands.log` |
| Each aircraft a periodic task updating every second | `Aircraft::updatePosition` |
| Aircraft answers radar interrogations | `Aircraft::transponderLoop` |
| Radar learns positions by talking to each aircraft directly | `Radar::getAircraftData` (QNX `MsgSend`) |
| Periodic tasks, sporadic events by periodic polling | `ATCTimer` pulses; `atc_MsgReceiveTimeout` |
| Execution times measured, feasibility under rate monotonic | per-process reports + `tools/rma.cpp` |
| Tested at low, medium, high and overload | `scripts/run_tests.sh`, `input/planes_*.txt` |

---

## The display

One frame of the live scope, captured from the collision scenario at T+32 s
(`docs/sample_frame.txt`, rendered here in `--ascii` mode; the real display is
in colour):

```
+--------------------------------------------------------------------------------------------------+
| EN-ROUTE ATC  *  SECTOR 100000x100000x[15000..40000]   T+00:00:32   SWEEP 32                     |
| TRAFFIC 8   IN 8   OUT 0   ALARMS 2   LOOK-AHEAD n=180s   SEP 3000/1000                   [LIVE] |
+--------------------------------------------------------------------------------------------------+
 PLAN VIEW  x ->, y ^
+--------------------------------------------------------+
|.       .       .       .       .       .       .       | FLIGHT LIST
|                                                        |   #   ID      X        Y     FL   GS  ST
|                                                        |  1  1      56400    50000   300  200 LOSS
|             :4                                         |  2  2      55600    50000   305  200 LOSS
|.       .       .       .       .       .       .       |  5  5      36500    60000   220  250 WARN
|                                                        |  6  6      42400    61000   244  100 WARN
|                                                        |  3  3      24650    16200   200  250 OK
|                   :5  X:                               |  4  4      24650    83800   340  250 OK
|.       .       .       .       .       .       .       |  7  7      17600    50000   180  600 OK
|      ::::7                   :1:                       |  8  8      89500    30000   380  500 OK
+--------------------------------------------------------+
 VERTICAL PROFILE  x ->, z ^
FL400 |.       .       .       .       .       .       .8      |
      |.       .     4 .       .       .       .       .       |
      |.       .       .       .      1.       .       .       |
FL275 |.       .       .       .       .       .       .       |
      |.       .       .   5  6.       .       .       .       |
      |.       . 7   3 .       .       .       .       .       |
FL150 |.       .       .       .       .       .       .       |
 *** SEPARATION LOST: Aircraft 1 and 2  (horizontal 400, vertical 500) ***
 *** COLLISION WARNING: Aircraft 5 and 6 in 25 s  (horizontal 2500, vertical 1000) ***
```

Reading it:

- **Plan view** — `x` across, `y` up. Each aircraft is a one-character label;
  the flight list maps the label back to the real flight ID. Faint dots are the
  aircraft's own track history, and `X` marks a predicted conflict point.
- **Vertical profile** — the same sector seen edge-on, so an altitude conflict
  is visible as two labels in the same band. Aircraft 1 and 2 are both at
  FL300/FL305 and have converged; aircraft 3 and 4 cross horizontally but sit
  14 000 units apart vertically and are correctly **not** alarmed.
- **Flight list** — sorted worst-conflict-first. `ST` is `OK`, `NEW` (just
  handed off in), `ADV`, `WARN` or `LOSS`.
- Colour (in a real terminal) encodes separation state only: cyan nominal,
  yellow advisory, orange warning, red separation lost, green entering.

---

## Quick start

### On a Linux/macOS workstation (for development and demonstration)

```bash
make                                    # builds all three processes into build/
make demo                               # collision scenario with the live display
make test                               # the full verification suite
make rma                                # rate-monotonic feasibility analysis
make qnxcheck                           # type-check the QNX paths, no QNX machine needed
make projcheck                          # validate the Momentics project files
./scripts/make_submission.sh            # build and verify the submission zip
```

`make demo` starts the surveillance process and the computer system in the
background and the display in the foreground. Press `Ctrl-C` to stop; the
scripts clean up the shared-memory object and the IPC sockets for you.

To drive it interactively, with a real operator console:

```bash
./scripts/run_all.sh input/planes_collision.txt 1000 --console
```

With `tmux` installed this opens three panes (surveillance, display, console).
Without it the display logs to `logs/display.log` and the console takes the
terminal.

> The project mandates a 5-second plan view, which is the Display's own
> default. The scripts pass `1000` instead because the motion is far easier to
> follow in a demonstration. Pass `5000` to see the system exactly as specified.

### On QNX Neutrino (the graded target)

See **[docs/QNX_SETUP.md](docs/QNX_SETUP.md)** for the full procedure. In short:
import the three project folders into QNX Momentics and build. Both required
architectures are preconfigured — `x86_64` for a virtual machine and
`aarch64le` for the lab's Raspberry Pi 4 — so there is no architecture to set
by hand. Copy the binaries and one `input/planes_*.txt` to the target, then run
them in this order:

```
# terminal 1 — must be first: it creates the shared memory and the radar channel
./Lab4_ATC planes_collision.txt
# terminal 2
./ATC_Computer
# terminal 3
./Display --period 5000
```

---

## Operator console

| Command | Effect |
|---|---|
| `n <seconds>` | change the collision look-ahead *n* at run time |
| `info <id>` | show augmented information for one aircraft |
| `clear` | clear the augmented-information panel |
| `speed <id> <vx> <vy> <vz>` | order a new velocity vector |
| `alt <id> <z>` | order a new altitude |
| `pos <id> <x> <y> <z>` | order a new position |
| `help`, `quit` | — |

Use `-` for any component to leave that axis unchanged, e.g. `speed 3 - - 0`
levels aircraft 3 off. Every command is written to `operator_commands.log`
before it is transmitted, so an order is on record even if the aircraft has
already left the sector.

---

## Repository layout

```
Lab4_ATC/          QNX project 1 — surveillance process
  src/             Aircraft, Radar, AirTrafficControl, main
ATC_Computer/      QNX project 2 — computer system
  src/             ComputerSystem, OperatorConsole, CommunicationsSystem, main
Display/           QNX project 3 — data display
  src/             Display, Renderer, main
common/            canonical shared sources (synced into each project's src/)
  ATCConfig.h      airspace, separation minima, periods, priorities, IPC names
  Msg_structs.h    message formats and the shared-memory layout
  ATCTimer.{h,cpp} periodic release via QNX pulse timers
  ATCPlatform.h    the single QNX / host switch
  qnx_compat.{h,cpp}  QNX services re-implemented on POSIX, host builds only
input/             flight plans: low, medium, high, overload, collision
scripts/           run_all.sh, run_tests.sh, sync_common.sh
tools/             rma.cpp (feasibility analysis), gen_scenarios.py
docs/              REPORT.md, ARCHITECTURE.md, SCHEDULABILITY.md, QNX_SETUP.md
```

Each of the three project folders is **self-contained**: QNX Momentics imports
a directory as it stands, so the shared files are copied into every `src/`
rather than referenced from outside the project tree. `scripts/sync_common.sh`
refreshes those copies from `common/`; run it after editing anything there.

### Why the same sources build off-target

Everything QNX-specific is confined to `ATCPlatform.h` and
`qnx_compat.{h,cpp}`. On QNX the first pulls in the real Neutrino headers and
nothing is emulated. Off QNX it pulls in the compatibility layer, which
re-implements named channels, `MsgSend`/`MsgReceive`/`MsgReply` and pulse timers
on top of Unix domain sockets, pipes and POSIX timers. `Aircraft.cpp`,
`Radar.cpp`, `ComputerSystem.cpp` and `Display.cpp` are byte-for-byte identical
in both builds — no subsystem contains a platform conditional. That is what
makes the system demonstrable on a laptop while the graded artefact remains a
native QNX program.

---

## Flight-plan format

One aircraft per line, as specified in §4 of the project description.
Blank lines and `#` comments are ignored.

```
# Time  ID   X       Y       Z       SpeedX  SpeedY  SpeedZ
0       1    50000   50000   30000   200     0       0
```

`Time` is the moment the aircraft appears inside the sector; `X Y Z` its entry
coordinates; `SpeedX/Y/Z` its velocity in units per second. Malformed lines,
duplicate IDs, stationary aircraft and entry points outside the sector are
reported and skipped rather than silently corrupting the run.

---

## Verification

`make test` runs seven scenarios and asserts on the outcome of each — 66 checks
in total, covering shared-memory creation, channel registration, handoffs,
rendering, the three collision cases, the operator console round trip, command
logging, the 30-second airspace history, the QNX call-site signature check,
the Momentics project files, and rate-monotonic feasibility. See
**[docs/REPORT.md](docs/REPORT.md)** for the measured execution times, the
overload behaviour and the schedulability analysis.

---

## Code style

Four-space indentation, no tabs, braces on the next line for functions and on
the same line for control statements, and nothing wider than 95 columns so a
printed listing never wraps. `make stylecheck` enforces those invariants.

There is deliberately no `clang-format` configuration. The sources use column
alignment a general-purpose formatter cannot model -- aligned trailing comments
on member initialiser lists, aligned assignments across consecutive statements,
and short guard bodies kept on one line because they express a single idea.
Running `clang-format` over the tree was tried and measurably degraded it, so
the check verifies the objective invariants and leaves judgement alone.

## Submitting

```bash
./scripts/make_submission.sh
```

Regenerates the report PDF from `docs/REPORT.md`, validates the Momentics
project files and the QNX call sites, assembles source, sample flight plans,
scripts and documentation into `submission/COEN320_ATC_Dhrubo.zip`, and then
checks the archive actually contains what the project description asks for
rather than assuming it did.

`submission/` is not tracked in git: the package is derived, and a stale PDF
sitting next to an edited `REPORT.md` is exactly the failure worth preventing.
Build it fresh when you submit.

## Documents

- **[docs/REPORT.md](docs/REPORT.md)** — the project report: design, modelling,
  results, timing measurements, team contributions
- **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** — processes, threads, IPC
  paths, data structures, and the template defects that were corrected
- **[docs/SCHEDULABILITY.md](docs/SCHEDULABILITY.md)** — rate-monotonic
  assignment, utilisation bound and exact response-time analysis
- **[docs/QNX_SETUP.md](docs/QNX_SETUP.md)** — Momentics import, target
  deployment and troubleshooting
