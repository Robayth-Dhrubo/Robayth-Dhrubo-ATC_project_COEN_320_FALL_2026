/*
 * ============================================================================
 *  rma.cpp  --  rate-monotonic feasibility analysis for the ATC task set
 * ----------------------------------------------------------------------------
 *  "Measure the execution times of each process (best and worst case if
 *   possible). Test for scheduling feasibility using rate monotonic
 *   fixed-priority assignment."
 *
 *  This tool performs the second half of that requirement. It takes the
 *  worst-case execution times measured by the three processes (each prints
 *  them in its EXECUTION TIME REPORT on exit) and answers two questions:
 *
 *    1. the Liu & Layland sufficient test
 *           U <= n (2^(1/n) - 1)
 *       which is conservative: failing it does not prove infeasibility;
 *
 *    2. exact response-time analysis
 *           R_i = C_i + SUM over hp(i) of ceil(R_i / T_j) * C_j
 *       solved by fixed-point iteration from R_i = C_i. This is both
 *       necessary and sufficient for fixed-priority preemptive scheduling of
 *       independent periodic tasks with deadlines equal to periods, so it is
 *       the test that actually decides the question.
 *
 *  Priorities are assigned strictly by period (shortest period, highest
 *  priority), which is what makes the assignment rate-monotonic. Ties on the
 *  period are broken by criticality, matching the priorities in ATCConfig.h.
 *
 *  Usage:
 *    rma [--aircraft N] [--radar C] [--computer C] [--display C]
 *        [--operator C] [--history C] [--ac C]
 *  with every C a worst-case execution time in milliseconds.
 * ============================================================================
 */
#include "ATCConfig.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Task {
    std::string name;
    double T;        /* period = deadline, ms            */
    double C;        /* worst-case execution time, ms    */
    int    prio;     /* QNX priority, for reporting      */
    double R;        /* computed worst-case response time */
    bool   feasible;
};

double llBound(std::size_t n)
{
    return static_cast<double>(n) * (std::pow(2.0, 1.0 / static_cast<double>(n)) - 1.0);
}

/* Exact response-time analysis. `tasks` must already be sorted from highest
 * to lowest priority. */
void responseTimes(std::vector<Task>& tasks)
{
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        double R = tasks[i].C;
        for (int iter = 0; iter < 10000; ++iter) {
            double next = tasks[i].C;
            for (std::size_t j = 0; j < i; ++j)
                next += std::ceil(R / tasks[j].T) * tasks[j].C;

            if (std::fabs(next - R) < 1e-9) { R = next; break; }
            R = next;
            if (R > tasks[i].T) break;        /* diverged past the deadline */
        }
        tasks[i].R        = R;
        tasks[i].feasible = (R <= tasks[i].T);
    }
}

} /* namespace */

int main(int argc, char** argv)
{
    /* Defaults are worst-case execution times measured on the development host
     * under the HIGH LOAD scenario; see docs/REPORT.md. Override any of them
     * to re-run the analysis against your own measurements. */
    /* Worst value observed for each task across all scenarios of one
     * scripts/run_tests.sh session, which is the pessimistic choice and the
     * right one for a feasibility argument. The radar figure comes from the
     * overload run, where a burst of arrivals forces a connection setup per
     * new track on a single sweep. */
    int    nAircraft = 28;
    double cRadar    = 22.6284;
    double cComputer =  0.3908;
    double cDisplay  =  0.3812;
    double cOperator =  0.1200;
    double cHistory  =  1.4000;
    double cAircraft =  0.0765;

    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const bool hasVal = (i + 1 < argc);
        if      (!std::strcmp(a, "--aircraft") && hasVal) nAircraft = std::atoi(argv[++i]);
        else if (!std::strcmp(a, "--radar")    && hasVal) cRadar    = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--computer") && hasVal) cComputer = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--display")  && hasVal) cDisplay  = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--operator") && hasVal) cOperator = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--history")  && hasVal) cHistory  = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--ac")       && hasVal) cAircraft = std::atof(argv[++i]);
        else {
            std::printf("usage: rma [--aircraft N] [--radar C] [--computer C] "
                        "[--display C] [--operator C] [--history C] [--ac C]\n"
                        "       C values are worst-case execution times in ms\n");
            return (std::strcmp(a, "--help") == 0) ? 0 : EXIT_FAILURE;
        }
    }
    if (nAircraft < 0) nAircraft = 0;

    std::vector<Task> tasks;
    tasks.push_back(Task{"Operator console poll",
                         PERIOD_OPERATOR_MS, cOperator, PRIO_OPERATOR, 0, false});
    tasks.push_back(Task{"Collision prediction",
                         PERIOD_COMPUTER_MS, cComputer, PRIO_COMPUTER, 0, false});
    tasks.push_back(Task{"Radar sweep",
                         PERIOD_RADAR_MS,    cRadar,    PRIO_RADAR,    0, false});
    for (int i = 0; i < nAircraft; ++i) {
        char nm[64];
        std::snprintf(nm, sizeof(nm), "Aircraft %d position update", i + 1);
        tasks.push_back(Task{nm,
                             PERIOD_AIRCRAFT_MS, cAircraft, PRIO_AIRCRAFT, 0, false});
    }
    tasks.push_back(Task{"Display plan view",
                         PERIOD_DISPLAY_MS,  cDisplay,  PRIO_DISPLAY,  0, false});
    tasks.push_back(Task{"Airspace history log",
                         PERIOD_HISTORY_MS,  cHistory,  PRIO_HISTORY,  0, false});

    /* Rate-monotonic ordering: shortest period first. std::stable_sort keeps
     * the criticality-based tie-break already encoded in the insertion order
     * above, which is exactly how the QNX priorities in ATCConfig.h are laid
     * out. */
    std::stable_sort(tasks.begin(), tasks.end(),
                     [](const Task& a, const Task& b) { return a.T < b.T; });

    double U = 0.0;
    for (const auto& t : tasks) U += t.C / t.T;

    responseTimes(tasks);

    std::printf("================================================================\n");
    std::printf(" RATE-MONOTONIC FEASIBILITY ANALYSIS - COEN 320 ATC\n");
    std::printf("================================================================\n");
    std::printf(" Task set: %zu periodic tasks (%d aircraft)\n", tasks.size(), nAircraft);
    std::printf(" Single processor, preemptive fixed priority, D_i = T_i\n\n");

    std::printf(" %-30s %8s %9s %9s %6s %s\n",
                "TASK", "T (ms)", "C (ms)", "R (ms)", "PRIO", "RESULT");
    std::printf(" %s\n", std::string(78, '-').c_str());

    bool allFeasible = true;
    std::size_t shown = 0;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        const Task& t = tasks[i];
        if (!t.feasible) allFeasible = false;

        /* A long list of identical aircraft tasks is collapsed: the first two
         * and the last are enough to see the trend. */
        const bool isAc = t.name.rfind("Aircraft ", 0) == 0;
        if (isAc) {
            ++shown;
            if (shown == 3 && nAircraft > 4) {
                std::printf(" %-30s %8s %9s %9s %6s %s\n",
                            "  ... (identical aircraft)", "-", "-", "-", "-", "");
                continue;
            }
            if (shown > 3 && shown < static_cast<std::size_t>(nAircraft)) continue;
        }

        std::printf(" %-30s %8.0f %9.3f %9.3f %6d %s\n",
                    t.name.c_str(), t.T, t.C, t.R, t.prio,
                    t.feasible ? "OK" : "MISSED DEADLINE");
    }

    const double bound = llBound(tasks.size());
    std::printf("\n Total utilisation            U = %.4f  (%.2f%%)\n", U, U * 100.0);
    std::printf(" Liu & Layland bound  n(2^(1/n)-1) = %.4f  (%.2f%%)\n",
                bound, bound * 100.0);

    if (U <= bound)
        std::printf(" Sufficient test: PASSED - U is below the bound, so the task\n"
                    "                  set is schedulable under rate monotonic.\n");
    else if (U <= 1.0)
        std::printf(" Sufficient test: inconclusive - U exceeds the Liu & Layland\n"
                    "                  bound but is below 1, so the exact test decides.\n");
    else
        std::printf(" Sufficient test: FAILED - U > 1, the task set cannot be\n"
                    "                  scheduled on one processor by any algorithm.\n");

    std::printf(" Exact response-time analysis: %s\n",
                allFeasible ? "FEASIBLE - every task meets its deadline"
                            : "INFEASIBLE - at least one task misses its deadline");

    std::printf("\n Worst-case response time of the safety-critical chain\n");
    double chain = 0.0;
    for (const auto& t : tasks)
        if (t.name == "Radar sweep" || t.name == "Collision prediction") chain += t.R;
    std::printf("   radar sweep + collision prediction = %.3f ms\n", chain);
    std::printf("   alarm latency budget (one radar period)    = %d ms\n", PERIOD_RADAR_MS);
    std::printf("   margin                                     = %.3f ms\n",
                static_cast<double>(PERIOD_RADAR_MS) - chain);
    std::printf("================================================================\n");

    return allFeasible ? 0 : 1;
}
