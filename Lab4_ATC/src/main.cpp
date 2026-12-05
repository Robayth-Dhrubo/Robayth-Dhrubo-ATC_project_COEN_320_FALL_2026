/*
 * ============================================================================
 *  Lab4_ATC/main.cpp  --  surveillance process
 * ----------------------------------------------------------------------------
 *  Hosts the aircraft tasks and the radar. This is the process that must be
 *  started first: it creates the shared-memory segment that ATC_Computer and
 *  Display attach to, and registers the radar channel the aircraft hand off
 *  to.
 *
 *  Usage:  Lab4_ATC [flight-plan file]      (default: planes.txt)
 * ============================================================================
 */
#include "AirTrafficControl.h"
#include "Radar.h"
#include "ATCTimer.h"
#include "ATCConfig.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>
#include <cstdio>

/* Simulation time in seconds, published with every radar sweep so that the
 * downstream processes and the history log share one time base. */
static std::atomic<std::uint64_t> tick_counter{0};
std::atomic<bool> running(true);

static void timer_tick()
{
    atc_set_priority(PRIO_HISTORY);
    ATCTimer ticker(1, 0);
    while (running.load()) {
        if (!ticker.waitTimer()) break;
        tick_counter.fetch_add(1, std::memory_order_relaxed);
    }
}

/* A signal handler may only touch async-signal-safe state, so it does nothing
 * but set this flag; a watchdog thread notices it and performs the actual
 * shutdown, which involves locks and I/O. */
static std::atomic<bool> shutdownRequested(false);
static void onSignal(int) { shutdownRequested.store(true); }

int main(int argc, char** argv)
{
    /* Line-buffer stdout. When this process is started by a script its output
     * is a file, which glibc would otherwise buffer in 4 KB blocks: a run
     * ended with a signal then loses its whole operational log. For a
     * real-time system the log is evidence, so it is flushed line by line. */
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    const std::string planFile = (argc > 1) ? argv[1] : "planes.txt";

    /* Ctrl-C must still release the shared-memory object and the channels. */
    std::signal(SIGINT,  onSignal);
    std::signal(SIGTERM, onSignal);

    std::cout << "============================================================\n"
              << " COEN 320 - Simplified En-Route ATC : Surveillance process\n"
              << " Sector " << AIRSPACE_X_MAX << " x " << AIRSPACE_Y_MAX
              << " x [" << AIRSPACE_Z_MIN << ".." << AIRSPACE_Z_MAX << "]\n"
              << " Separation minima: " << SEPARATION_X << " horizontal, "
              << SEPARATION_Z << " vertical\n"
              << " IPC namespace: '" << ATC_GROUP << "'\n"
              << "============================================================\n";

    AirTrafficControl atc;
    if (atc.readPlanesFromFile(planFile) == 0) {
        std::cerr << "No usable aircraft in '" << planFile << "'. Nothing to do.\n";
        return EXIT_FAILURE;
    }

    /* The radar is created BEFORE the aircraft: it must own its channel and
     * the shared-memory segment before the first handoff arrives. */
    Radar radar(tick_counter);

    std::thread timer_thread(timer_tick);

    /* Watchdog: turns a signal into an orderly retirement of every aircraft. */
    std::thread watchdog([&atc]() {
        while (running.load()) {
            if (shutdownRequested.load()) {
                std::cout << "\nShutdown requested: retiring all aircraft.\n";
                atc.requestShutdown();
                return;
            }
            atc_sleep_ms(200);
        }
    });

    atc.startPlanes();          /* blocks until the sector has drained      */

    /* Tell the downstream processes that no further traffic is coming, so they
     * can shut down cleanly instead of polling an empty sector for ever. */
    radar.markSimulationOver();

    running.store(false);
    if (watchdog.joinable())     watchdog.join();
    if (timer_thread.joinable()) timer_thread.join();

    /* --------------------------------------------------------------------- *
     *  Execution-time report. The project requires the execution time of each
     *  process to be measured (best and worst case) and the task set to be
     *  checked for feasibility under rate-monotonic priority assignment;
     *  tools/rma.cpp consumes these numbers.
     * --------------------------------------------------------------------- */
    std::cout << "\n------------------- EXECUTION TIME REPORT -------------------\n"
              << std::fixed << std::setprecision(4);
    std::cout << "  Radar sweep   (T=" << PERIOD_RADAR_MS << " ms)"
              << "  n=" << radar.sweeps()
              << "  best=" << radar.bestSweepMs()  << " ms"
              << "  avg="  << radar.avgSweepMs()   << " ms"
              << "  worst="<< radar.worstSweepMs() << " ms\n";
    std::cout << "  Aircraft upd. (T=" << PERIOD_AIRCRAFT_MS << " ms)"
              << "  worst=" << atc.worstAircraftUpdateMs() << " ms"
              << "  (" << atc.plannedCount() << " aircraft)\n";
    std::cout << "  Radar deadline misses: " << radar.sweepOverruns() << "\n";
    std::cout << "  Simulated time: " << tick_counter.load() << " s\n";
    std::cout << "------------------------------------------------------------\n";

    std::cout << "\nSurveillance process exiting.\n";
    return 0;
}
