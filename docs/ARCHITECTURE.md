# Architecture reference

Companion to [REPORT.md](REPORT.md), which carries the design rationale. This
document is the map: what each file contains, which thread runs it, and which
IPC path connects it to the rest.

---

## 1. Processes

| Binary | Project folder | Starts | Must start |
|---|---|---|---|
| `Lab4_ATC` | `Lab4_ATC/` | aircraft tasks + radar | **first** — it creates the shared memory and the radar channel |
| `ATC_Computer` | `ATC_Computer/` | collision predictor, operator console, comms | after `Lab4_ATC` |
| `Display` | `Display/` | plan view + alarm annunciator | any time; it waits for the segment |

All three tolerate being started early: they retry `shm_open` for 15 seconds and
report clearly if the segment never appears.

---

## 2. Threads

### Lab4_ATC

| Thread | Body | Period | Prio | Blocks on |
|---|---|---|---|---|
| main | `AirTrafficControl::startPlanes` | — | — | `pthread_join` per aircraft |
| tick | `timer_tick` | 1 s | 10 | timer pulse |
| watchdog | lambda in `main` | 200 ms | — | sleep |
| per aircraft ×N | `Aircraft::updatePosition` | 1 s | 16 | timer pulse |
| per aircraft ×N | `Aircraft::transponderLoop` | event | 16 | `MsgReceive` on own channel |
| radar | `Radar::ListenAirspaceArrivalAndDeparture` | 250 ms poll | 18 | `MsgReceive` on radar channel |
| radar | `Radar::ListenUpdatePosition` | 1 s | 18 | timer pulse |

### ATC_Computer

| Thread | Body | Period | Prio |
|---|---|---|---|
| main | waits in `joinThread()` | — | — |
| monitor | `ComputerSystem::monitorAirspace` | 1 s | 20 |
| operator server | `ComputerSystem::processMessage` | 500 ms poll | 22 |
| history | `ComputerSystem::historyLogger` | 1 s tick, acts every 30th | 10 |
| comms worker | `CommunicationsSystem::HandleCommunications` | queue-driven | 20 |
| console | `OperatorConsole::HandleConsoleInputs` | 500 ms poll on stdin | 22 |

### Display

| Thread | Body | Period | Prio |
|---|---|---|---|
| render | `Display::renderLoop` | 500 ms tick, frame every `--period` | 12 |
| alarm server | `Display::alertServer` | 250 ms poll | 12 |

---

## 3. IPC paths

```
aircraft ──ENTER_AIRSPACE / EXIT_AIRSPACE──► "<group>_Radar"        (MsgSend)
radar    ──REQUEST_POSITION────────────────► "<group>_plane<id>"    (MsgSend)
         ◄─POSITION_UPDATE (payload by value)
comms    ──REQUEST_CHANGE_*────────────────► "<group>_plane<id>"    (MsgSend)
operator ──CHANGE_TIME_CONSTRAINT /
           REQUEST_AUGMENTED_INFO /
           REQUEST_CHANGE_* / EXIT─────────► "<group>_computer"     (MsgSend)
computer ──COLLISION_DETECTED / notices────► "<group>_display"      (MsgSend)
radar    ══ SharedMemory ══════════════════► computer, display      (mmap, seqlock)
```

Channel names are built in `common/ATCConfig.h` from `ATC_GROUP`; see
REPORT.md §3.4 for why.

---

## 4. Data structures

### `msg_plane_info` — the unit of surveillance

```c
typedef struct {
    int    id;
    double PositionX, PositionY, PositionZ;
    double VelocityX, VelocityY, VelocityZ;
} msg_plane_info;
```

Exactly what an SSR transponder returns, and the record stored in shared memory.

### `Message` — intra-process control message

Carries `payload` (a `msg_plane_info` **by value**) in addition to the
template's `data` pointer. REPORT.md §8 defect 1 explains why the pointer could
not be used. Nothing in this project dereferences `data`.

### `Message_inter_process` — cross-process message

`data` is a fixed 256-byte inline array rather than a pointer, so it survives
crossing an address-space boundary. The computer system packs `CollisionPair`
records into it (8 per message, chunked when there are more); the communication
system packs a `msg_change_heading` or `msg_change_position`.

### `SharedMemory` — the radar picture

```c
struct SharedMemory {
    msg_plane_info      plane_data[100];
    int                 count;
    std::atomic<bool>   is_empty;
    bool                start;
    uint64_t            timestamp;        /* simulation tick of this sweep */
    /* extensions */
    std::atomic<uint32_t> seq;            /* seqlock: even == stable       */
    uint64_t            scan_count;
    int                 total_entered, total_exited;
    std::atomic<bool>   simulation_over;
};
```

The first five members keep the template's names and meanings so template code
compiles unchanged. Single writer (radar), many readers, seqlock-synchronised —
REPORT.md §3.3.

---

## 5. Shared source layer

| File | Contents |
|---|---|
| `ATCConfig.h` | airspace geometry, separation minima, periods, priorities, IPC names, log file names, the `ATC_KEEP` order sentinel |
| `Msg_structs.h` | message formats, `SharedMemory`, `CollisionPair` |
| `ATCTimer.{h,cpp}` | periodic release by QNX pulse timer; `tick()`/`tock()` execution-time measurement; `cancel()` for clean shutdown |
| `ATCPlatform.h` | the **only** QNX/host switch in the project, plus `atc_set_priority`, `atc_MsgReceiveTimeout`, `atc_monotonic_seconds`, `atc_sleep_ms` |
| `qnx_compat.{h,cpp}` | host builds only: Neutrino named channels, message passing and pulse timers on AF_UNIX sockets, pipes and POSIX timers |

`common/` holds the canonical copies; `scripts/sync_common.sh` copies them into
each project's `src/`. The duplication is deliberate — Momentics imports a
project directory as it stands, so a project reaching outside its own tree for
headers would need manual include-path configuration on every machine. Run the
sync script after editing anything in `common/`.

---

## 6. Lab task index

Where each "Coen320 lab task" from the template is completed. Every site also
carries a `[Lab4 Task n]` or `[Task n.n]` comment.

| Task | File | What it does |
|---|---|---|
| Lab4 Task 0 | `Aircraft.cpp`, `Radar.cpp` | group-prefixed channel names |
| Lab4 Task 1 | `Aircraft.cpp` ctor | `pthread_create` of the position task |
| Lab4 Task 2 | `Aircraft.cpp` | `createEnterAirspaceMessage` (template's example) |
| Lab4 Task 3 | `Aircraft.cpp` | `createExitAirspaceMessage` |
| Lab4 Task 4 | `Aircraft.cpp` | `createPositionUpdateMessage` — by value, not by pointer |
| Lab4 Task 5 | `Aircraft.cpp` | `name_open` to the radar, with bounded retry |
| Lab4 Task 6 | `Aircraft.cpp` | build the handoff message |
| Lab4 Task 7 | `Aircraft.cpp` | `MsgSend` of the handoff |
| Lab4_5 (commands) | `Aircraft.cpp` `transponderLoop` | `REQUEST_CHANGE_OF_HEADING / _ALTITUDE / _POSITION`, `REQUEST_AUGMENTED_INFO`, `EXIT` |
| Task 2.1 | `Radar.cpp` | create the segment and publish each sweep |
| Task 2.2 | `Radar.cpp` | clear, then `munmap` + `shm_unlink` at shutdown |
| Task 3.1 | `ComputerSystem.cpp` | display channel name |
| Task 3.2 | `ComputerSystem.cpp` | `shm_open` with retry |
| Task 3.3 | `ComputerSystem.cpp` | `mmap` read-only |
| Task 3.4 | `ComputerSystem.cpp` | `predictPair` / `checkAxes` |
| Task 3.5 | `ComputerSystem.cpp` | `sendCollisionToDisplay` |
| Task 4 | `OperatorConsole.cpp`, `CommunicationsSystem.cpp` | console, command log, `send(R,m)` |
| Display (2.3) | `Display.cpp`, `Renderer.cpp` | shared-memory reader, alarm IPC server, plan view |

---

## 7. Shutdown protocol

Learned the hard way (REPORT.md §8, last paragraph). Two rules hold everywhere:

1. **A channel is released by the thread that receives on it**, never by another
   thread. Tearing down a channel while a peer is blocked in `MsgReceive()` on
   it is a use-after-free.
2. **Every blocking receive is bounded.** A task therefore observes a mode
   change within one poll interval, so clearing a flag is sufficient to retire
   it; nothing has to be forcibly unblocked.

Sequence on `Ctrl-C`:

```
signal handler            sets an atomic flag only (async-signal-safe)
watchdog / main           calls requestShutdown() / stop()
each periodic task        sees the flag within one period, leaves its loop
each server thread        sees the flag within its poll interval, detaches its channel
main                      joins, prints the execution-time report
destructors               munmap + shm_unlink, name_close, timer_delete
```
