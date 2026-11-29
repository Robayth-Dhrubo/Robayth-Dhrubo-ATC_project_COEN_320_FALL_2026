/* OperatorConsole.cpp -- command parsing, logging and transmission. */
#include "OperatorConsole.h"

#include <cmath>
#include <cstring>
#include <cerrno>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <vector>
#include <poll.h>
#include <unistd.h>

OperatorConsole::OperatorConsole()
    : running(false), exitFlag(false), computerConn(-1)
{
    commandLog.open(ATC_COMMAND_LOG, std::ios::out | std::ios::app);
    if (!commandLog.is_open())
        std::cerr << "OperatorConsole: cannot open " << ATC_COMMAND_LOG << "\n";
    else
        commandLog << "# ==== operator session started "
                   << static_cast<long>(std::time(nullptr)) << " ====\n" << std::flush;
}

OperatorConsole::~OperatorConsole()
{
    stop();
    if (computerConn != -1) { name_close(computerConn); computerConn = -1; }
    if (commandLog.is_open()) {
        commandLog << "# ==== operator session ended ====\n";
        commandLog.close();
    }
}

void OperatorConsole::start()
{
    if (running.exchange(true)) return;
    Operator_Console = std::thread(&OperatorConsole::HandleConsoleInputs, this);
}

void OperatorConsole::stop()
{
    running.store(false);
    if (Operator_Console.joinable()) Operator_Console.join();
}

void OperatorConsole::logCommand(const std::string& command,
                                 const std::string& outcome)
{
    if (!commandLog.is_open()) return;
    commandLog << static_cast<long>(std::time(nullptr)) << "  \""
               << command << "\"  -> " << outcome << "\n" << std::flush;
}

void OperatorConsole::printHelp() const
{
    std::cout <<
      "\n--------------------- OPERATOR CONSOLE ---------------------\n"
      "  n <seconds>                 set the collision look-ahead n\n"
      "  info <id>                   show augmented info for an aircraft\n"
      "  clear                       clear the augmented-info panel\n"
      "  speed <id> <vx> <vy> <vz>   order a new velocity vector\n"
      "  alt   <id> <z>              order a new altitude\n"
      "  pos   <id> <x> <y> <z>      order a new position\n"
      "  help                        this list\n"
      "  quit                        shut the ATC system down\n"
      "\n  Use '-' for a velocity or position component to leave it\n"
      "  unchanged, e.g.  speed 3 - - 0   levels aircraft 3 off.\n"
      "------------------------------------------------------------\n\n"
      "atc> " << std::flush;
}

/* Send one request to the Computer System and collect its reply. */
bool OperatorConsole::dispatch(const Message_inter_process& msg, int& reply)
{
    if (computerConn == -1) {
        /* Retry, for the same reason the aircraft retries its connection to
         * the radar. The console thread and the thread that registers the
         * operator channel are started back to back, and stdin may already
         * hold a queued command, so the first dispatch can arrive before
         * name_attach() has completed. Trying once and giving up silently
         * dropped every command typed or piped in during the first few
         * milliseconds of a run. */
        for (int attempt = 0; attempt < 50; ++attempt) {
            computerConn = name_open(ATC_COMPUTER_CHANNEL, 0);
            if (computerConn != -1) break;
            usleep(100000);                    /* 100 ms between attempts   */
        }
        if (computerConn == -1) {
            std::cerr << "OperatorConsole: computer system unreachable: "
                      << std::strerror(errno) << "\n";
            return false;
        }
    }
    if (MsgSend(computerConn, &msg, sizeof(msg), &reply, sizeof(reply)) == -1) {
        std::cerr << "OperatorConsole: send failed: " << std::strerror(errno) << "\n";
        name_close(computerConn);
        computerConn = -1;
        return false;
    }
    return true;
}

/* Parse one numeric field, honouring '-' as "leave unchanged". */
static bool field(const std::string& tok, double& out)
{
    if (tok == "-") { out = ATC_KEEP; return true; }
    try { out = std::stod(tok); } catch (...) { return false; }
    return true;
}

bool OperatorConsole::parseAndSend(const std::string& line)
{
    std::istringstream ss(line);
    std::string verb;
    if (!(ss >> verb)) return true;                 /* blank line           */

    for (char& c : verb) c = static_cast<char>(std::tolower(c));

    Message_inter_process msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.header = true;

    int reply = 0;

    if (verb == "help" || verb == "?") { printHelp(); return true; }

    if (verb == "quit" || verb == "exit" || verb == "q") {
        msg.type    = MessageType::EXIT;
        msg.planeID = -1;
        const bool ok = dispatch(msg, reply);
        logCommand(line, ok ? "shutdown requested" : "shutdown request FAILED");
        exitFlag.store(true);
        running.store(false);
        return true;
    }

    if (verb == "n") {
        int n = 0;
        if (!(ss >> n)) {
            std::cout << "usage: n <seconds>\n";
            logCommand(line, "rejected: bad syntax");
            return false;
        }
        msg.type     = MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS;
        msg.planeID  = -1;
        msg.dataSize = sizeof(int);
        std::memcpy(msg.data.data(), &n, sizeof(int));
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "look-ahead n is now " + std::to_string(reply) + " s"
                         : "command failed") << "\n";
        logCommand(line, ok ? "accepted, n=" + std::to_string(reply) : "FAILED");
        return ok;
    }

    if (verb == "info") {
        int id = 0;
        if (!(ss >> id)) {
            std::cout << "usage: info <aircraft id>\n";
            logCommand(line, "rejected: bad syntax");
            return false;
        }
        msg.type    = MessageType::REQUEST_AUGMENTED_INFO;
        msg.planeID = id;
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "augmented info requested for aircraft " + std::to_string(id)
                         : "command failed") << "\n";
        logCommand(line, ok ? "accepted" : "FAILED");
        return ok;
    }

    if (verb == "clear") {
        msg.type    = MessageType::REQUEST_AUGMENTED_INFO;
        msg.planeID = -1;
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "augmented-info panel cleared" : "command failed") << "\n";
        logCommand(line, ok ? "accepted" : "FAILED");
        return ok;
    }

    if (verb == "speed") {
        int id = 0; std::string a, b, c;
        if (!(ss >> id >> a >> b >> c)) {
            std::cout << "usage: speed <id> <vx> <vy> <vz>   ('-' keeps an axis)\n";
            logCommand(line, "rejected: bad syntax");
            return false;
        }
        msg_change_heading order{};
        order.ID = id;
        order.altitude = ATC_KEEP;
        if (!field(a, order.VelocityX) || !field(b, order.VelocityY) ||
            !field(c, order.VelocityZ)) {
            std::cout << "speed: components must be numbers or '-'\n";
            logCommand(line, "rejected: bad numbers");
            return false;
        }
        msg.type     = MessageType::REQUEST_CHANGE_OF_HEADING;
        msg.planeID  = id;
        msg.dataSize = sizeof(order);
        std::memcpy(msg.data.data(), &order, sizeof(order));
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "velocity order queued for aircraft " + std::to_string(id)
                         : "command failed") << "\n";
        logCommand(line, ok ? "accepted" : "FAILED");
        return ok;
    }

    if (verb == "alt") {
        int id = 0; double z = 0.0;
        if (!(ss >> id >> z)) {
            std::cout << "usage: alt <id> <altitude>\n";
            logCommand(line, "rejected: bad syntax");
            return false;
        }
        if (z < AIRSPACE_Z_MIN || z > AIRSPACE_Z_MAX) {
            std::cout << "alt: " << z << " is outside the sector ["
                      << AIRSPACE_Z_MIN << ".." << AIRSPACE_Z_MAX << "]\n";
            logCommand(line, "rejected: outside sector");
            return false;
        }
        msg_change_heading order{};
        order.ID        = id;
        order.VelocityX = order.VelocityY = order.VelocityZ = ATC_KEEP;
        order.altitude  = z;
        msg.type     = MessageType::REQUEST_CHANGE_ALTITUDE;
        msg.planeID  = id;
        msg.dataSize = sizeof(order);
        std::memcpy(msg.data.data(), &order, sizeof(order));
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "altitude order queued for aircraft " + std::to_string(id)
                         : "command failed") << "\n";
        logCommand(line, ok ? "accepted" : "FAILED");
        return ok;
    }

    if (verb == "pos") {
        int id = 0; std::string a, b, c;
        if (!(ss >> id >> a >> b >> c)) {
            std::cout << "usage: pos <id> <x> <y> <z>   ('-' keeps an axis)\n";
            logCommand(line, "rejected: bad syntax");
            return false;
        }
        msg_change_position order{};
        if (!field(a, order.x) || !field(b, order.y) || !field(c, order.z)) {
            std::cout << "pos: components must be numbers or '-'\n";
            logCommand(line, "rejected: bad numbers");
            return false;
        }
        msg.type     = MessageType::REQUEST_CHANGE_POSITION;
        msg.planeID  = id;
        msg.dataSize = sizeof(order);
        std::memcpy(msg.data.data(), &order, sizeof(order));
        const bool ok = dispatch(msg, reply);
        std::cout << (ok ? "position order queued for aircraft " + std::to_string(id)
                         : "command failed") << "\n";
        logCommand(line, ok ? "accepted" : "FAILED");
        return ok;
    }

    std::cout << "unknown command '" << verb << "' (try 'help')\n";
    logCommand(line, "rejected: unknown command");
    return false;
}

void OperatorConsole::HandleConsoleInputs()
{
    atc_set_priority(PRIO_OPERATOR);
    printHelp();

    std::string pending;

    while (running.load()) {
        /* stdin is polled rather than read blocking, so that a shutdown
         * triggered elsewhere (the sector draining, or SIGINT) retires this
         * thread instead of leaving it parked in getline() for ever. This is
         * the "periodic polling to handle sporadic events" the project asks
         * for, applied to the console. */
        struct pollfd pfd { STDIN_FILENO, POLLIN, 0 };
        const int rc = ::poll(&pfd, 1, PERIOD_OPERATOR_MS);
        if (rc <= 0) continue;

        char buf[512];
        const ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
        if (n <= 0) {
            /* End of input (the console was piped a script, or detached). */
            running.store(false);
            break;
        }

        for (ssize_t i = 0; i < n; ++i) {
            if (buf[i] != '\n') { pending.push_back(buf[i]); continue; }
            parseAndSend(pending);
            pending.clear();
            if (running.load()) std::cout << "atc> " << std::flush;
        }
    }
}
