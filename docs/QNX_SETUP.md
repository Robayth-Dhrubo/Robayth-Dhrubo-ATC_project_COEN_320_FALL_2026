# Building and running on QNX Neutrino

The graded artefact is the QNX build. This is the procedure.

---

## 1. Requirements

- QNX Software Development Platform **7.0 or later** with the Momentics IDE.
- A QNX Neutrino target: either a Raspberry Pi 4 (`aarch64le`) or an x86_64
  virtual machine (`x86_64`), reachable over the network from Momentics.
- The sources need **C++11 or later** (`std::thread`, `std::atomic`,
  `std::shared_ptr`). They compile cleanly at C++11, C++14 and C++17.

> If the build fails with errors about `std::thread` or `std::atomic` being
> unavailable, the toolchain has defaulted to an older standard. Set it
> explicitly: project **Properties → QNX C/C++ Project → Compiler → Other
> options**, add `-std=gnu++14`. Do this for each of the three projects.

---

## 2. Importing into Momentics

1. **File → Import → General → Existing Projects into Workspace.**
2. Select the repository root as the root directory.
3. Momentics finds all three projects: `Lab4_ATC`, `ATC_Computer`, `Display`.
   Import all three. Leave *Copy projects into workspace* unchecked so the
   repository stays the single source of truth.
4. For each project, set the target architecture to match the target:
   **Properties → QNX C/C++ Project → Build Variants** — `aarch64le` for the
   Raspberry Pi, `x86_64` for a virtual machine.
5. **Project → Build All.**

Each project is self-contained; there are no cross-project include paths to
configure. The shared files are present in all three `src/` folders, kept in
step by `scripts/sync_common.sh` (run it after editing anything in `common/`).

### Building from the command line instead

Each project also carries a `Makefile.qcc` for shell builds. Momentics does not
use it — managed build generates its own makefiles — but it is handy on the
target or in a script:

```bash
source /path/to/qnx710/qnxsdp-env.sh
make -f Makefile.qcc CPU=aarch64le       # or CPU=x86_64
```

---

## 3. Deploying to the target

Copy the three binaries and one flight plan to the same directory on the
target:

```bash
scp Lab4_ATC/build-aarch64le/Lab4_ATC          root@TARGET:/tmp/atc/
scp ATC_Computer/build-aarch64le/ATC_Computer  root@TARGET:/tmp/atc/
scp Display/build-aarch64le/Display            root@TARGET:/tmp/atc/
scp input/planes_collision.txt                 root@TARGET:/tmp/atc/
```

With Momentics managed build the binaries are under
`<project>/aarch64le-debug/` instead; adjust the paths. The IDE's **Target File
System Navigator** can also drag them across.

---

## 4. Running

Order matters: `Lab4_ATC` creates the shared-memory object and registers the
radar channel, so it must be up before the other two attach. The others retry
for 15 seconds, so a couple of seconds of slack is fine.

Three terminals (or three `qconn` sessions):

```bash
# terminal 1 - surveillance: aircraft tasks and radar
cd /tmp/atc && ./Lab4_ATC planes_collision.txt

# terminal 2 - computer system, with the interactive operator console
cd /tmp/atc && ./ATC_Computer

# terminal 3 - the controller's display
cd /tmp/atc && ./Display --period 5000
```

`--period 5000` is the plan-view refresh the project mandates and the Display's
own default. Pass `--period 1000` for a demonstration: the motion of the
aircraft is much easier to follow. `--ascii` turns off colour and box-drawing
characters for a terminal that cannot render UTF-8.

### Run as root

The rate-monotonic priorities in `ATCConfig.h` are installed with
`pthread_setschedparam(SCHED_FIFO)`, which an unprivileged process may not do.
Without the privilege each process prints one warning and continues under the
default policy — functionally identical, but the timing guarantees are not
enforced, so **timing measurements must be taken as root**.

---

## 5. Verifying the shared memory

As the lab handout asks:

1. In Momentics open the **Target File System Navigator**.
2. Navigate to `/dev/shmem` on the target.
3. `dhrubo_radar_shared_mem` appears while `Lab4_ATC` is running and disappears
   when it exits cleanly.

To watch the thread states the handout mentions, open the **Process Information**
view and select the `Lab4_ATC` process: aircraft transponder threads sit in
`RECEIVE` between interrogations, the radar sweep thread moves to `SEND` while
it interrogates, and the timer-driven tasks sit in `RECEIVE` on their pulse
channels.

---

## 6. Sharing one target with other groups

Every channel name and the shared-memory object name are prefixed with
`ATC_GROUP`, which defaults to `dhrubo`. To change it, add to each project's
compiler options:

```
-DATC_GROUP='"yourgroup"'
```

Nothing else needs touching; `ATCConfig.h` derives every name from it.

---

## 7. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `shared memory '/dhrubo_radar_shared_mem' never appeared` | `Lab4_ATC` is not running, or exited. Start it first and check its console. |
| `Failed to create channel for Radar` | A previous run is still alive, or another group is using the same `ATC_GROUP`. `slay Lab4_ATC`, or change the prefix (§6). |
| `Display is not running; alarms are reported on this console only` | Informational. Start `Display`; the computer system reconnects on its next alarm. |
| `SCHED_FIFO priority N refused` | Not running as root. See §4. |
| Aircraft appear but never move | The radar is not interrogating them. Check that `Lab4_ATC` printed `Plane <id> added to airspace`, and that the plane channel names match on both sides. |
| Stale segment after a crash | `rm /dev/shmem/dhrubo_radar_shared_mem` before the next run. Clean exits and `Ctrl-C` both release it; only `SIGKILL` leaves it behind. |
| Build errors about `std::thread` | Compiler defaulted to an older C++ standard. See §1. |

---

## 8. Checking the QNX build without a QNX machine

```bash
make qnxcheck
```

This compiles every source with `__QNXNTO__` defined, against stub headers that
declare the real Neutrino signatures (`tools/qnx-stub/`). It selects the QNX
code paths, excludes the POSIX shim, and type-checks every QNX call site
against the genuine API — which is the one class of error the host build cannot
catch, because on the host those calls resolve to our own shim declarations.

It proves the call sites are correct. It does not prove the project links or
runs, and it says nothing about timing. Build on the target before trusting any
measurement.

## 9. Off-target development

The same sources build and run on a Linux or macOS workstation:

```bash
make && make demo
```

Everything QNX-specific lives in `common/ATCPlatform.h` and
`common/qnx_compat.{h,cpp}`; the latter re-implements named channels, message
passing and pulse timers on AF_UNIX sockets, pipes and POSIX timers. The
subsystem sources are byte-for-byte identical in both builds.

This is a development and demonstration convenience, **not** a QNX emulator. It
reproduces the API and the blocking semantics this project uses, not Neutrino's
priority inheritance or its message-passing scheduling guarantees. Figures
intended for assessment should come from the QNX target.
