#include "OperatorConsole.h"

#include <cerrno>
#include <cstdio>
#include <sstream>
#include <string>
#include <cstring>
#include <sys/netmgr.h>
#include <sys/neutrino.h>
#include <poll.h>
#include <unistd.h>

OperatorConsole::OperatorConsole(int channelId) {
    Operator_Console = std::thread(&OperatorConsole::HandleConsoleInputs, this, channelId);
}

OperatorConsole::~OperatorConsole() {
    stopRequested.store(true);
    if (Operator_Console.joinable()) {
        Operator_Console.join();
    }
}

void OperatorConsole::HandleConsoleInputs(int channelId) {
    int computerChannel = ConnectAttach(ND_LOCAL_NODE, 0, channelId, _NTO_SIDE_CHANNEL, 0);
    if (computerChannel == -1) {
        std::perror("Connect to ComputerSystem");
        return;
    }
    std::cout << "Enter: velocity [id] [x] [y] [z], or quit.\n";
    std::string line;

    struct pollfd keyboard{STDIN_FILENO, POLLIN, 0};
    while (!stopRequested.load()) {
        const int ready = poll(&keyboard, 1, 200);
        if ((ready == -1 && errno != EINTR) || (keyboard.revents & (POLLERR | POLLNVAL))) {
            break;
        }
        if (ready <= 0) {
            continue;
        }

        // Read one character at a time so an unfinished line can't block shutdown.
        char character;
        const auto bytes = read(STDIN_FILENO, &character, 1);
        if (bytes == -1 || (bytes == 0 && line.empty())) {
            break;
        }
        if (bytes > 0 && character != '\n') {
            line += character;
            continue;
        }

        std::istringstream input(line);
        line.clear();
        std::string command;

        if (!(input >> command)) { //fail
            continue;
        }
        if (command == "quit") { // quit command
            break;
        }

        int id;
        double x, y, z;
        std::string extra;

        if (command != "velocity" || !(input >> id >> x >> y >> z) || (input >> extra)) {
            std::cout << "Wrong input\n";
            continue;
        }

        std::cout << "Plane " << id << " requested velocity (" << x << ", " << y << ", " << z << ")\n";

        Message_inter_process commandMsg{};
        msg_change_heading headingData{};
        headingData.ID = id;
        headingData.VelocityX = x;
        headingData.VelocityY = y;
        headingData.VelocityZ = z;
        size_t dataSize = sizeof(msg_change_heading);

        commandMsg.header = true;
        commandMsg.type = MessageType::REQUEST_CHANGE_OF_HEADING;
        commandMsg.planeID = id;
        commandMsg.dataSize = dataSize;
        std::memcpy(commandMsg.data.data(), &headingData, dataSize);

        if (MsgSend(computerChannel, &commandMsg, sizeof(commandMsg), nullptr, 0) == -1) {
            std::perror("Velocity command failed");
        }
    }
    ConnectDetach(computerChannel);
}
