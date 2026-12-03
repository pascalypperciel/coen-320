#ifndef OPERATORCONSOLE_H_
#define OPERATORCONSOLE_H_

#include <iostream>
#include <atomic>
#include <sys/dispatch.h>
#include <thread>
#include "Msg_structs.h"

class OperatorConsole {
public:
	explicit OperatorConsole(int channelId);
    ~OperatorConsole();

private:
    void HandleConsoleInputs(int channelId);
    void logCommand(const std::string& command);
    std::thread Operator_Console;
    std::atomic<bool> stopRequested{false};
};



#endif /* OPERATORCONSOLE_H_ */
