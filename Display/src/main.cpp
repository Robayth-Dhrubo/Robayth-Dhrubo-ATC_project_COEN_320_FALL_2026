/*
 * ============================================================================
 *  Display/main.cpp  --  Data Display process
 * ----------------------------------------------------------------------------
 *  Usage:  Display [options]
 *            --period <ms>   plan-view refresh period
 *                            (default 5000 ms, the value the project mandates;
 *                             1000 ms makes the motion easier to watch during
 *                             a demonstration)
 *            --ascii         no colour and no box-drawing characters, for
 *                            capturing the display into a log file
 *            --frames <n>    draw n frames and exit, for the automated tests
 * ============================================================================
 */
#include "Display.h"

#include <csignal>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <iostream>

static Display* g_display = nullptr;
static void onSignal(int) { if (g_display) g_display->stop(); }

int main(int argc, char** argv)
{
    /* The display writes whole frames with fwrite+fflush, but its diagnostics
     * go through printf; line-buffer them so a redirected run keeps them. */
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    Display::Options opt;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--period") == 0 && i + 1 < argc) {
            opt.periodMs = std::atoi(argv[++i]);
            if (opt.periodMs < 100) opt.periodMs = 100;
        } else if (std::strcmp(argv[i], "--ascii") == 0) {
            opt.ascii = true;
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            opt.maxFrames = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--help") == 0) {
            std::printf("Usage: %s [--period ms] [--ascii] [--frames n]\n", argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Display: unknown option '%s' (try --help)\n", argv[i]);
            return EXIT_FAILURE;
        }
    }

    std::signal(SIGINT,  onSignal);
    std::signal(SIGTERM, onSignal);

    Display display(opt);
    g_display = &display;

    if (!display.start()) {
        std::fprintf(stderr, "Display: failed to start.\n");
        return EXIT_FAILURE;
    }
    display.run();
    g_display = nullptr;

    std::printf("\n------------------- EXECUTION TIME REPORT -------------------\n");
    std::printf("  Plan view frame (T=%d ms)  n=%llu  best=%.4f ms"
                "  avg=%.4f ms  worst=%.4f ms\n",
                opt.periodMs,
                static_cast<unsigned long long>(display.framesDrawn()),
                display.bestFrameMs(), display.avgFrameMs(), display.worstFrameMs());
    std::printf("  Display deadline misses: %llu\n",
                static_cast<unsigned long long>(display.frameOverruns()));
    std::printf("------------------------------------------------------------\n");
    std::printf("Display exiting after %llu frame(s).\n",
                static_cast<unsigned long long>(display.framesDrawn()));
    return 0;
}
