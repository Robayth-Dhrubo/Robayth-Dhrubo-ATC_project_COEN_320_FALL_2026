/*
 * ============================================================================
 *  OperatorConsole.h  --  the controller's working position
 * ----------------------------------------------------------------------------
 *  "Operator console: Enables the controller to send commands to the aircraft.
 *   The command that can be sent is to request the aircraft to change its
 *   speed, altitude, and/or position. Moreover, the operator console can be
 *   used by the controller to request augmented information about a specific
 *   aircraft to be shown in the radar display."
 *
 *  Every request is written to the command log before it is transmitted, which
 *  satisfies "Store the operator requests and commands in a log file" and
 *  means an order is on record even if the aircraft has already left the
 *  sector and the transmission fails.
 *
 *  Orders are not sent to aircraft directly: they go to the Computer System,
 *  which relays them through the Communication System. That is the data path
 *  in Fig. 3 of the project description, and it is also what keeps the command
 *  log, the alarm state and the augmented-info selection in one place.
 * ============================================================================
 */
#ifndef OPERATORCONSOLE_H_
#define OPERATORCONSOLE_H_

#include <iostream>
#include <string>
#include <thread>
#include <atomic>
#include <fstream>

#include "ATCPlatform.h"
#include "ATCConfig.h"
#include "Msg_structs.h"

class OperatorConsole {
public:
    OperatorConsole();
    ~OperatorConsole();

    OperatorConsole(const OperatorConsole&)            = delete;
    OperatorConsole& operator=(const OperatorConsole&) = delete;

    void start();

    /* Signal-safe: only clears the run flag. The console thread notices it
     * within one poll period and retires itself. */
    void requestStop() { running.store(false); }

    /* Clears the flag AND joins. Must not be called from a signal handler. */
    void stop();
    bool exitRequested() const { return exitFlag.load(); }

private:
    void HandleConsoleInputs();
    void logCommand(const std::string& command, const std::string& outcome);
    bool dispatch(const Message_inter_process& msg, int& reply);
    void printHelp() const;

    /* Returns true when the line was understood. */
    bool parseAndSend(const std::string& line);

    std::thread       Operator_Console;
    std::atomic<bool> running;
    std::atomic<bool> exitFlag;

    int           computerConn;
    std::ofstream commandLog;
};

#endif /* OPERATORCONSOLE_H_ */
