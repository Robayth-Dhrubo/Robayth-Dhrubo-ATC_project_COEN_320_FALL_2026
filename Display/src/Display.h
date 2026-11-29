/*
 * ============================================================================
 *  Display.h  --  the Data Display process
 * ----------------------------------------------------------------------------
 *  Runs independently of the Radar and the Computer System, as the Lab5
 *  handout requires, and takes its two inputs from two different places:
 *
 *    - aircraft positions are READ from the radar's shared memory, using the
 *      seqlock the Radar publishes, so the display never blocks surveillance;
 *    - collision alarms ARRIVE as messages on this process's own named
 *      channel, sent by the Computer System.
 *
 *  Two threads:
 *    renderThread   periodic, default 5 s ("display a plan view of the space
 *                   every five seconds"), composes and emits one frame
 *    alertThread    serves the alarm channel and folds each alarm into the
 *                   state the next frame will draw
 * ============================================================================
 */
#ifndef DISPLAY_H_
#define DISPLAY_H_

#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ATCPlatform.h"
#include "ATCConfig.h"
#include "Msg_structs.h"
#include "Renderer.h"

class Display {
public:
    struct Options {
        int  periodMs  = PERIOD_DISPLAY_MS;  /* plan-view refresh period    */
        bool ascii     = false;              /* no colour, no box drawing   */
        int  maxFrames = 0;                  /* 0 == until the sim ends     */
    };

    explicit Display(const Options& opt);
    ~Display();

    Display(const Display&)            = delete;
    Display& operator=(const Display&) = delete;

    bool start();
    void run();                 /* blocks until the simulation ends        */
    void stop();

    std::uint64_t framesDrawn() const { return frames; }

    /* Execution time of one frame: snapshot, event diff and composition.
     * The project requires the execution time of each process to be measured,
     * and this is the Display's periodic task. */
    double bestFrameMs()  const { return frameSamples ? bestMs : 0.0; }
    double worstFrameMs() const { return worstMs; }
    double avgFrameMs()   const { return frameSamples ? totalMs / frameSamples : 0.0; }
    std::uint64_t frameOverruns() const { return overruns; }

private:
    void renderLoop();
    void alertServer();

    bool initSharedMemory();
    void cleanupSharedMemory();
    bool readSnapshot(std::vector<msg_plane_info>& out, std::uint64_t& simTime,
                      std::uint64_t& sweep, int& entered, int& exited,
                      bool& empty, bool& over);

    void foldAlert(const Message_inter_process& msg);
    void pushEvent(const std::string& text);

    /* Identity of a conflict pair, lower ID first so A/B ordering from the
     * Computer System cannot create duplicate entries. */
    static std::uint64_t pairKey(int a, int b);

    Options  opt;
    Renderer renderer;

    int           shm_fd;
    SharedMemory* shared_mem;

    name_attach_t* alertChannel;

    std::thread renderThread;
    std::thread alertThread;
    std::atomic<bool> running;
    /* Look-ahead window reported by the Computer System; it changes whenever
     * the operator retunes n at run time. */
    std::atomic<int>  lookahead;

    /* State the alert server writes and the renderer reads. */
    std::mutex stateMutex;
    struct HeldAlert { AlertView view; double lastSeen; };
    std::map<std::uint64_t, HeldAlert> alerts;
    std::deque<std::string>            events;
    std::string                        augmented;

    /* Trails and arrival/departure detection, owned by the render thread. */
    std::map<int, std::deque<std::pair<double, double> > > trails;
    std::vector<int> previousIds;

    std::atomic<std::uint64_t> alarmTotal;
    std::uint64_t frames;

    /* Frame execution-time accumulators. */
    std::uint64_t frameSamples;
    double        bestMs, worstMs, totalMs;
    std::uint64_t overruns;

    static const std::size_t MAX_EVENTS = 64;
    static const std::size_t MAX_TRAIL  = 14;
};

#endif /* DISPLAY_H_ */
