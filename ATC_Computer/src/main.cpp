/*
 * ============================================================================
 *  ATC_Computer/main.cpp  --  computer system process
 * ----------------------------------------------------------------------------
 *  Runs the separation monitor, the operator console and the communication
 *  system. Start it AFTER the Lab4_ATC surveillance process, which owns the
 *  shared-memory segment this process attaches to.
 *
 *  Usage:  ATC_Computer [--no-console]
 *            --no-console   do not read the operator console from stdin, for
 *                           unattended runs and the automated tests
 * ============================================================================
 */
#include "ComputerSystem.h"
#include "OperatorConsole.h"
#include "CommunicationsSystem.h"
#include "ATCConfig.h"

#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <cstdio>

static ComputerSystem* g_system  = nullptr;
static OperatorConsole* g_console = nullptr;

/* A signal handler must stay async-signal-safe, so it only clears atomic run
 * flags. The threads observe them within one period and main() does the
 * joining. The earlier version called stop(), which joins threads from inside
 * the handler. */
static void onSignal(int)
{
    if (g_console) g_console->requestStop();
    if (g_system)  g_system->stop();
}

int main(int argc, char** argv)
{
    /* See the note in Lab4_ATC/src/main.cpp: the operational log must survive
     * a run that ends with a signal. */
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    bool withConsole = true;
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--no-console") == 0) withConsole = false;

    std::signal(SIGINT,  onSignal);
    std::signal(SIGTERM, onSignal);

    std::cout << "============================================================\n"
              << " COEN 320 - Simplified En-Route ATC : Computer System\n"
              << " Separation minima: " << CONSTRAINT_X << " x " << CONSTRAINT_Y
              << " horizontal, " << CONSTRAINT_Z << " vertical\n"
              << " Alarm horizon: violations now or within the look-ahead n\n"
              << " IPC namespace: '" << ATC_GROUP << "'\n"
              << "============================================================\n";

    ComputerSystem computerSystem;
    g_system = &computerSystem;

    if (!computerSystem.startMonitoring()) {
        std::cerr << "Failed to start monitoring." << std::endl;
        return EXIT_FAILURE;
    }

    /* Task 4: the operator console and the communication system. The console
     * is a separate object with its own thread so that a controller typing a
     * command can never delay the periodic collision check. */
    OperatorConsole console;
    if (withConsole) {
        g_console = &console;
        console.start();
    } else {
        std::cout << "Operator console disabled (--no-console).\n";
    }

    computerSystem.joinThread();     /* blocks until monitoring ends        */

    if (withConsole) console.stop();
    g_console = nullptr;
    g_system  = nullptr;

    std::cout << "\n------------------- EXECUTION TIME REPORT -------------------\n"
              << std::fixed << std::setprecision(4);
    std::cout << "  Collision check (T=" << PERIOD_COMPUTER_MS << " ms)"
              << "  n=" << computerSystem.checks()
              << "  best=" << computerSystem.bestCheckMs()  << " ms"
              << "  avg="  << computerSystem.avgCheckMs()   << " ms"
              << "  worst="<< computerSystem.worstCheckMs() << " ms\n";
    std::cout << "  Alarms raised: " << computerSystem.alarmsRaised() << "\n";
    std::cout << "  Final look-ahead n: " << computerSystem.lookahead() << " s\n";
    std::cout << "  Logs: " << ATC_HISTORY_LOG << ", " << ATC_COMMAND_LOG << "\n";
    std::cout << "------------------------------------------------------------\n";

    std::cout << "Monitoring stopped. Exiting main." << std::endl;
    return 0;
}
