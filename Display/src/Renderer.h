/*
 * ============================================================================
 *  Renderer.h  --  the controller's radar scope, drawn in a terminal
 * ----------------------------------------------------------------------------
 *  "Display a plan view of the space every five (5) seconds showing the
 *   current position of each aircraft."
 *
 *  The Lab5_Display README is explicit that raw prints are not acceptable, so
 *  the renderer composes a complete frame in memory and emits it in one
 *  write(), repositioning the cursor instead of clearing the screen. One
 *  atomic write per frame is what keeps the picture from tearing while the
 *  alert server is printing on the same terminal, and it is also why the
 *  display never flickers.
 *
 *  The frame carries four views of the same sector:
 *     - a PLAN VIEW   (x across, y up)  with heading ticks and fading trails
 *     - a VERTICAL PROFILE (x across, z up) so altitude conflicts are visible
 *     - a FLIGHT LIST with flight level, ground speed and per-aircraft state
 *     - an EVENT/ALERT feed carrying handoffs in and out and every alarm
 *
 *  Colour encodes separation state only, never decoration:
 *     cyan    nominal
 *     yellow  loss of separation predicted inside the look-ahead window
 *     orange  predicted inside 60 s
 *     red     separation lost right now
 *     green   handed off into the sector on this sweep
 *     blue    handed off out of the sector on this sweep
 * ============================================================================
 */
#ifndef RENDERER_H_
#define RENDERER_H_

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

/* Severity of a predicted or actual loss of separation. */
enum class AlertLevel : int {
    None     = 0,
    Advisory = 1,   /* inside the look-ahead window            */
    Warning  = 2,   /* inside 60 s                             */
    Critical = 3    /* separation already lost                  */
};

/* One aircraft as the display knows it. */
struct TrackView {
    int        id = 0;
    double     x = 0, y = 0, z = 0;
    double     vx = 0, vy = 0, vz = 0;
    AlertLevel level = AlertLevel::None;
    bool       isNew = false;      /* appeared on this sweep   */
    std::deque<std::pair<double, double> > trail;
};

/* One predicted loss of separation. */
struct AlertView {
    int    idA = 0, idB = 0;
    double timeToViolation = 0;
    double horizontalGap = 0;
    double verticalGap = 0;
};

/* Everything one frame needs. */
struct FrameData {
    std::uint64_t simTime   = 0;
    std::uint64_t sweep     = 0;
    int           entered   = 0;
    int           exited    = 0;
    int           lookahead = 0;
    std::uint64_t alarmTotal = 0;
    bool          simOver   = false;
    bool          radarLive = false;

    std::vector<TrackView>  tracks;
    std::vector<AlertView>  alerts;
    std::deque<std::string> events;     /* newest last           */
    std::string             augmented;  /* operator's detail line */
};

class Renderer {
public:
    /* ascii: draw with plain ASCII and no colour, for log capture and for
     * terminals that cannot render UTF-8 box characters. */
    explicit Renderer(bool ascii = false);

    /* Enter and leave the alternate screen buffer, so the controller's shell
     * scrollback survives the session untouched. */
    std::string begin() const;
    std::string end()   const;

    /* One complete frame, cursor-positioned, ready for a single write(). */
    std::string render(const FrameData& f) const;

    /* Short label for an aircraft inside a one-character grid cell: 0-9 then
     * A-Z, so up to 36 aircraft stay individually identifiable on the scope
     * and the flight list resolves the label back to the real ID. */
    static char glyphFor(int id);

private:
    std::string eol()    const;
    std::string colour(AlertLevel lvl) const;
    std::string reset() const;
    std::string dim()   const;
    std::string bold()  const;

    std::string planView(const FrameData& f) const;
    std::string profileView(const FrameData& f) const;
    std::string flightList(const FrameData& f) const;
    std::string feed(const FrameData& f) const;
    std::string header(const FrameData& f) const;

    bool ascii_;

    /* Grid geometry. Chosen so the whole frame fits an 80-column terminal and
     * looks right on 100+. */
    static const int PLAN_W    = 56;
    static const int PLAN_H    = 19;
    static const int PROFILE_H = 7;
};

#endif /* RENDERER_H_ */
