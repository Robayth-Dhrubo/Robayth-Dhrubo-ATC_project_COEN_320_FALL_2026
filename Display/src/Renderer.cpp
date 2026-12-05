/* Renderer.cpp -- frame composition for the radar scope. See Renderer.h. */
#include "Renderer.h"
#include "ATCConfig.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <vector>

namespace {

/* Visible width of the flight-list column. */
const int FLIST_W   = 42;
/* Width of the altitude-label gutter beside the vertical profile. */
const int LABEL_W   = 7;

std::string padTo(const std::string& s, int w)
{
    if (static_cast<int>(s.size()) >= w) return s.substr(0, static_cast<std::size_t>(w));
    return s + std::string(static_cast<std::size_t>(w) - s.size(), ' ');
}

std::string hhmmss(std::uint64_t secs)
{
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%02llu:%02llu:%02llu",
                  static_cast<unsigned long long>(secs / 3600),
                  static_cast<unsigned long long>((secs / 60) % 60),
                  static_cast<unsigned long long>(secs % 60));
    return std::string(buf);
}

} /* namespace */

Renderer::Renderer(bool ascii) : ascii_(ascii) {}

char Renderer::glyphFor(int id)
{
    const int v = ((id % 36) + 36) % 36;
    return (v < 10) ? static_cast<char>('0' + v)
                    : static_cast<char>('A' + (v - 10));
}

/* ------------------------------------------------------------------ colour */

/* End of a frame line. With ANSI available the rest of the line is erased so
 * a shorter line cannot leave debris from the previous frame behind; in ASCII
 * mode a bare newline is all that may be emitted. */
std::string Renderer::eol() const { return ascii_ ? "\n" : "\x1b[K\r\n"; }

std::string Renderer::reset() const { return ascii_ ? "" : "\x1b[0m"; }
std::string Renderer::dim()   const { return ascii_ ? "" : "\x1b[2;90m"; }
std::string Renderer::bold()  const { return ascii_ ? "" : "\x1b[1m"; }

std::string Renderer::colour(AlertLevel lvl) const
{
    if (ascii_) return "";
    switch (lvl) {
    case AlertLevel::Critical: return "\x1b[1;97;41m";  /* white on red     */
    case AlertLevel::Warning:  return "\x1b[1;38;5;208m";/* orange          */
    case AlertLevel::Advisory: return "\x1b[1;93m";      /* yellow          */
    case AlertLevel::None:
    default:                   return "\x1b[96m";        /* cyan            */
    }
}

std::string Renderer::begin() const
{
    if (ascii_) return "";
    /* Alternate screen buffer + hidden cursor: the controller's scrollback is
     * left exactly as it was when the display exits. */
    return "\x1b[?1049h\x1b[?25l\x1b[2J";
}

std::string Renderer::end() const
{
    if (ascii_) return "";
    return "\x1b[0m\x1b[?25h\x1b[?1049l";
}

/* ------------------------------------------------------------------ header */

std::string Renderer::header(const FrameData& f) const
{
    const char* tl = ascii_ ? "+" : "┌";
    const char* tr = ascii_ ? "+" : "┐";
    const char* bl = ascii_ ? "+" : "└";
    const char* br = ascii_ ? "+" : "┘";
    const char* hz = ascii_ ? "-" : "─";
    const char* vt = ascii_ ? "|" : "│";

    /* Must equal the width of a body row: border + plan grid + border +
     * flight-list column. A mismatch here is immediately visible as a ragged
     * right edge. */
    const int W = 1 + PLAN_W + 1 + FLIST_W;

    std::ostringstream hbar;
    for (int i = 0; i < W - 2; ++i) hbar << hz;

    std::ostringstream l1, l2;
    l1 << "EN-ROUTE ATC  " << (ascii_ ? "*" : "·")
       << "  SECTOR " << AIRSPACE_X_MAX << "x" << AIRSPACE_Y_MAX
       << "x[" << AIRSPACE_Z_MIN << ".." << AIRSPACE_Z_MAX << "]"
       << "   T+" << hhmmss(f.simTime)
       << "   SWEEP " << f.sweep;

    l2 << "TRAFFIC " << f.tracks.size()
       << "   IN " << f.entered
       << "   OUT " << f.exited
       << "   ALARMS " << f.alarmTotal
       << "   LOOK-AHEAD n=" << f.lookahead << "s"
       << "   SEP " << static_cast<int>(SEPARATION_X) << "/"
       << static_cast<int>(SEPARATION_Z);

    std::string state;
    if (f.simOver)        state = ascii_ ? "[ENDED]" : "■ ENDED";
    else if (f.radarLive) state = ascii_ ? "[LIVE]"  : "● LIVE";
    else                  state = ascii_ ? "[WAIT]"  : "○ WAITING";

    std::ostringstream os;
    os << bold() << tl << hbar.str() << tr << reset() << eol();
    os << bold() << vt << reset() << " " << bold()
       << padTo(l1.str(), W - 4) << reset() << " " << bold() << vt << reset() << eol();

    /* The state badge is right-aligned on the second line. */
    const int room = W - 4 - static_cast<int>(state.size()) - 1;
    os << bold() << vt << reset() << " "
       << padTo(l2.str(), room) << " ";
    if (!ascii_ && f.simOver)             os << "\x1b[1;90m";
    else if (!ascii_ && f.radarLive)      os << "\x1b[1;92m";
    else if (!ascii_)                     os << "\x1b[1;93m";
    os << state << reset() << " " << bold() << vt << reset() << eol();
    os << bold() << bl << hbar.str() << br << reset() << eol();
    return os.str();
}

/* --------------------------------------------------------------- plan view */

std::string Renderer::planView(const FrameData& f) const
{
    /* Character grid plus a parallel severity grid, so each cell can be
     * coloured independently when the frame is serialised. */
    std::vector<std::string> cell(PLAN_H, std::string(PLAN_W, ' '));
    std::vector<std::vector<int> > lvl(PLAN_H, std::vector<int>(PLAN_W, -1));

    const double spanX = AIRSPACE_X_MAX - AIRSPACE_X_MIN;
    const double spanY = AIRSPACE_Y_MAX - AIRSPACE_Y_MIN;

    auto toCol = [&](double x) {
        int c = static_cast<int>((x - AIRSPACE_X_MIN) / spanX * (PLAN_W - 1) + 0.5);
        return std::max(0, std::min(PLAN_W - 1, c));
    };
    /* y is inverted: north is up, as on any controller's scope. */
    auto toRow = [&](double y) {
        int r = static_cast<int>((y - AIRSPACE_Y_MIN) / spanY * (PLAN_H - 1) + 0.5);
        return std::max(0, std::min(PLAN_H - 1, PLAN_H - 1 - r));
    };

    /* Reference lattice, so distances can be judged by eye. */
    for (int r = 0; r < PLAN_H; r += 4)
        for (int c = 0; c < PLAN_W; c += 8)
            { cell[r][c] = ascii_ ? '.' : '+'; lvl[r][c] = -2; }

    /* Trails first, so a live target always paints over its own history. */
    for (const auto& t : f.tracks) {
        for (const auto& p : t.trail) {
            const int r = toRow(p.second), c = toCol(p.first);
            if (cell[r][c] == ' ' || lvl[r][c] == -2) {
                cell[r][c] = ascii_ ? ':' : '.';
                lvl[r][c]  = -2;
            }
        }
    }

    /* Predicted conflict points. */
    for (const auto& a : f.alerts) {
        const TrackView* ta = nullptr; const TrackView* tb = nullptr;
        for (const auto& t : f.tracks) {
            if (t.id == a.idA) ta = &t;
            if (t.id == a.idB) tb = &t;
        }
        if (!ta || !tb) continue;
        const double tv = std::max(0.0, a.timeToViolation);
        const double mx = ((ta->x + ta->vx * tv) + (tb->x + tb->vx * tv)) / 2.0;
        const double my = ((ta->y + ta->vy * tv) + (tb->y + tb->vy * tv)) / 2.0;
        const int r = toRow(my), c = toCol(mx);
        cell[r][c] = 'X';
        lvl[r][c] = static_cast<int>(AlertLevel::Critical);
    }

    /* Aircraft. The highest severity wins a contested cell, because the one
     * thing the controller must never lose sight of is the conflict. */
    for (const auto& t : f.tracks) {
        const int r = toRow(t.y), c = toCol(t.x);
        const int want = static_cast<int>(t.level);
        if (cell[r][c] != ' ' && lvl[r][c] > want && lvl[r][c] >= 0) continue;
        cell[r][c] = glyphFor(t.id);
        lvl[r][c] = t.isNew && t.level == AlertLevel::None ? -3 : want;
    }

    /* Serialise with per-cell colour. */
    std::vector<std::string> out;
    out.reserve(PLAN_H);
    for (int r = 0; r < PLAN_H; ++r) {
        std::ostringstream row;
        for (int c = 0; c < PLAN_W; ++c) {
            const int l = lvl[r][c];
            if (cell[r][c] == ' ')      { row << ' '; continue; }
            if (l == -2)                { row << dim() << cell[r][c] << reset(); continue; }
            if (l == -3)                { row << (ascii_ ? "" : "\x1b[1;92m")
                                              << cell[r][c] << reset(); continue; }
            row << colour(static_cast<AlertLevel>(std::max(0, l)))
                << cell[r][c] << reset();
        }
        out.push_back(row.str());
    }

    std::ostringstream os;
    for (const auto& s : out) os << s << "\n";
    return os.str();
}

/* -------------------------------------------------------- vertical profile */

std::string Renderer::profileView(const FrameData& f) const
{
    std::vector<std::string> cell(PROFILE_H, std::string(PLAN_W, ' '));
    std::vector<std::vector<int> > lvl(PROFILE_H, std::vector<int>(PLAN_W, -1));

    const double spanX = AIRSPACE_X_MAX - AIRSPACE_X_MIN;
    const double spanZ = AIRSPACE_Z_MAX - AIRSPACE_Z_MIN;

    auto toCol = [&](double x) {
        int c = static_cast<int>((x - AIRSPACE_X_MIN) / spanX * (PLAN_W - 1) + 0.5);
        return std::max(0, std::min(PLAN_W - 1, c));
    };
    auto toRow = [&](double z) {
        int r = static_cast<int>((z - AIRSPACE_Z_MIN) / spanZ * (PROFILE_H - 1) + 0.5);
        return std::max(0, std::min(PROFILE_H - 1, PROFILE_H - 1 - r));
    };

    for (int r = 0; r < PROFILE_H; ++r)
        for (int c = 0; c < PLAN_W; c += 8)
            { cell[r][c] = '.'; lvl[r][c] = -2; }

    for (const auto& t : f.tracks) {
        const int r = toRow(t.z), c = toCol(t.x);
        const int want = static_cast<int>(t.level);
        if (cell[r][c] != ' ' && lvl[r][c] > want && lvl[r][c] >= 0) continue;
        cell[r][c] = glyphFor(t.id);
        lvl[r][c]  = want;
    }

    std::ostringstream os;
    const char* vt = ascii_ ? "|" : "│";
    for (int r = 0; r < PROFILE_H; ++r) {
        /* Altitude gutter: flight level at the top, bottom and middle rows. */
        std::string label;
        if (r == 0)                  label = "FL" + std::to_string(AIRSPACE_Z_MAX / 100);
        else if (r == PROFILE_H - 1) label = "FL" + std::to_string(AIRSPACE_Z_MIN / 100);
        else if (r == PROFILE_H / 2)
            label = "FL" + std::to_string((AIRSPACE_Z_MIN + AIRSPACE_Z_MAX) / 200);

        os << dim() << padTo(label, LABEL_W - 1) << reset() << vt;
        for (int c = 0; c < PLAN_W; ++c) {
            const int l = lvl[r][c];
            if (cell[r][c] == ' ') { os << ' '; continue; }
            if (l == -2) {
                os << dim() << (ascii_ ? "." : "·") << reset();
                continue;
            }
            os << colour(static_cast<AlertLevel>(std::max(0, l))) << cell[r][c] << reset();
        }
        os << vt << "\n";
    }
    return os.str();
}

/* ------------------------------------------------------------ flight list */

std::string Renderer::flightList(const FrameData& f) const
{
    std::vector<std::string> rows;
    rows.reserve(PLAN_H);

    std::ostringstream h1;
    h1 << " " << bold() << padTo("FLIGHT LIST", FLIST_W - 1) << reset();
    rows.push_back(h1.str());

    std::ostringstream h2;
    h2 << " " << dim()
       << padTo("  #   ID      X        Y     FL   GS  ST", FLIST_W - 1) << reset();
    rows.push_back(h2.str());

    /* Sort by severity, then by ID: whatever is in conflict is at the top of
     * the strip where the controller is already looking. */
    std::vector<const TrackView*> sorted;
    for (const auto& t : f.tracks) sorted.push_back(&t);
    std::sort(sorted.begin(), sorted.end(),
              [](const TrackView* a, const TrackView* b) {
                  if (a->level != b->level) return a->level > b->level;
                  return a->id < b->id;
              });

    const std::size_t room = static_cast<std::size_t>(PLAN_H) - rows.size();
    for (std::size_t i = 0; i < sorted.size() && i < room; ++i) {
        const TrackView* t = sorted[i];
        const double gs = std::sqrt(t->vx * t->vx + t->vy * t->vy);

        const char* st = "OK ";
        switch (t->level) {
        case AlertLevel::Critical: st = "LOSS"; break;
        case AlertLevel::Warning:  st = "WARN"; break;
        case AlertLevel::Advisory: st = "ADV "; break;
        default:                   st = t->isNew ? "NEW " : "OK  "; break;
        }

        const char* vs = (t->vz > 1.0) ? (ascii_ ? "^" : "↑")
                       : (t->vz < -1.0) ? (ascii_ ? "v" : "↓")
                       : (ascii_ ? "-" : "→");

        char line[160];
        std::snprintf(line, sizeof(line),
                      "  %c  %-4d %7.0f %8.0f %5d %4.0f %s%s",
                      glyphFor(t->id), t->id, t->x, t->y,
                      static_cast<int>(t->z / 100.0 + 0.5), gs, st, vs);

        std::ostringstream row;
        row << colour(t->level) << padTo(line, FLIST_W) << reset();
        rows.push_back(row.str());
    }

    if (sorted.empty()) {
        std::ostringstream row;
        row << dim() << padTo("   (sector empty)", FLIST_W) << reset();
        rows.push_back(row.str());
    }

    /* Augmented information panel, pinned to the bottom of the strip. */
    if (!f.augmented.empty() && rows.size() + 3 <= static_cast<std::size_t>(PLAN_H)) {
        while (rows.size() < static_cast<std::size_t>(PLAN_H) - 3)
            rows.push_back(std::string(static_cast<std::size_t>(FLIST_W), ' '));
        std::ostringstream a1, a2;
        a1 << " " << bold() << padTo("AUGMENTED INFO", FLIST_W - 1) << reset();
        rows.push_back(a1.str());
        std::string s = f.augmented;
        if (static_cast<int>(s.size()) > FLIST_W - 2)
            s = s.substr(0, static_cast<std::size_t>(FLIST_W) - 2);
        a2 << " " << (ascii_ ? "" : "\x1b[96m") << padTo(s, FLIST_W - 1) << reset();
        rows.push_back(a2.str());
    }

    while (rows.size() < static_cast<std::size_t>(PLAN_H))
        rows.push_back(std::string(static_cast<std::size_t>(FLIST_W), ' '));

    std::ostringstream os;
    for (const auto& r : rows) os << r << "\n";
    return os.str();
}

/* ------------------------------------------------------------- event feed */

std::string Renderer::feed(const FrameData& f) const
{
    std::ostringstream os;

    /* Alerts first and in full: this is the mandated alarm. */
    if (!f.alerts.empty()) {
        for (std::size_t i = 0; i < f.alerts.size() && i < 4; ++i) {
            const AlertView& a = f.alerts[i];
            const bool nowv = a.timeToViolation <= 0.5;
            const bool alarm = a.timeToViolation <= ALARM_LOOKAHEAD_S;
            const int lo = std::min(a.idA, a.idB);
            const int hi = std::max(a.idA, a.idB);
            char line[200];
            /* Gaps are those at the onset of the violation, so the
             * breaching axis necessarily sits at its minimum; the wording
             * says so rather than inviting a "3000 < 3000" misreading. */
            if (nowv)
                std::snprintf(line, sizeof(line),
                    " *** SEPARATION LOST: Aircraft %d and %d  "
                    "at onset h=%.0f v=%.0f (minima %.0f/%.0f) ***",
                    lo, hi, a.horizontalGap, a.verticalGap,
                    SEPARATION_X, SEPARATION_Z);
            else
                std::snprintf(line, sizeof(line),
                    " *** %s: Aircraft %d and %d in %.0f s  "
                    "at onset h=%.0f v=%.0f (minima %.0f/%.0f) ***",
                    alarm ? "COLLISION WARNING" : "SEPARATION ADVISORY",
                    lo, hi, a.timeToViolation,
                    a.horizontalGap, a.verticalGap,
                    SEPARATION_X, SEPARATION_Z);
            AlertLevel level = AlertLevel::Advisory;
            if (nowv) level = AlertLevel::Critical;
            else if (alarm) level = AlertLevel::Warning;
            os << colour(level)
               << line << reset() << "\n";
        }
        if (f.alerts.size() > 4)
            os << colour(AlertLevel::Warning) << " *** and "
               << (f.alerts.size() - 4) << " further conflict pair(s) ***"
               << reset() << "\n";
    } else {
        os << (ascii_ ? "" : "\x1b[92m")
           << " separation nominal - no conflict predicted within the look-ahead"
           << reset() << "\n";
    }

    os << dim() << " EVENTS" << reset() << "\n";
    const std::size_t show = 5;
    const std::size_t start = f.events.size() > show ? f.events.size() - show : 0;
    for (std::size_t i = start; i < f.events.size(); ++i)
        os << "   " << f.events[i] << "\n";
    for (std::size_t i = f.events.size(); i < show; ++i) os << "\n";

    return os.str();
}

/* ----------------------------------------------------------------- render */

std::string Renderer::render(const FrameData& f) const
{
    const char* tl = ascii_ ? "+" : "┌";
    const char* tr = ascii_ ? "+" : "┐";
    const char* bl = ascii_ ? "+" : "└";
    const char* br = ascii_ ? "+" : "┘";
    const char* hz = ascii_ ? "-" : "─";
    const char* vt = ascii_ ? "|" : "│";

    std::ostringstream hbar;
    for (int i = 0; i < PLAN_W; ++i) hbar << hz;

    std::ostringstream os;
    /* Home the cursor rather than clearing: a cleared screen between frames
     * is what makes a terminal dashboard flicker. */
    if (!ascii_) os << "\x1b[H";

    os << header(f);

    /* Plan view and flight list are composed independently and zipped, so one
     * panel growing can never shift the other. */
    std::vector<std::string> planRows, listRows;
    {
        std::istringstream ps(planView(f));
        std::string l;
        while (std::getline(ps, l)) planRows.push_back(l);
        std::istringstream ls(flightList(f));
        while (std::getline(ls, l)) listRows.push_back(l);
    }

    os << " " << bold() << "PLAN VIEW" << reset() << dim()
       << "  x " << (ascii_ ? "->" : "→") << ", y "
       << (ascii_ ? "^" : "↑") << reset() << "\r\n";
    os << tl << hbar.str() << tr << "\r\n";
    for (std::size_t i = 0; i < planRows.size(); ++i) {
        os << vt << planRows[i] << vt;
        if (i < listRows.size()) os << listRows[i];
        os << eol();
    }
    os << bl << hbar.str() << br << eol();

    os << " " << bold() << "VERTICAL PROFILE" << reset() << dim()
       << "  x " << (ascii_ ? "->" : "→") << ", z "
       << (ascii_ ? "^" : "↑") << reset() << "\r\n";
    {
        std::istringstream vs(profileView(f));
        std::string l;
        while (std::getline(vs, l)) os << l << eol();
    }

    {
        std::istringstream fs(feed(f));
        std::string l;
        while (std::getline(fs, l)) os << l << eol();
    }

    if (!ascii_) os << "\x1b[J";
    return os.str();
}
