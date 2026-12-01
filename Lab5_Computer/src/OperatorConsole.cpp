#include "OperatorConsole.h"

#include <sstream>
#include <string>
#include <cstring>

OperatorConsole::OperatorConsole() {
    Operator_Console = std::thread(&OperatorConsole::HandleConsoleInputs, this);
}

OperatorConsole::~OperatorConsole() {
    if (Operator_Console.joinable()) {
        Operator_Console.join();
    }
}

void OperatorConsole::HandleConsoleInputs() {
    std::cout << "Enter: velocity [id] [x] [y] [z], or quit.\n";
    std::string line;

    while (std::getline(std::cin, line)) {
        std::istringstream input(line);
        std::string command;

        if (!(input >> command)) { //fail
            continue;
        }
        if (command == "quit") { // quit command
            return;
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

        std::string channelName = "plsnocrash" + std::to_string(id);
        const char* channelNameCStr = channelName.c_str();
        int planeChannel = name_open(channelNameCStr, 0);
        if (planeChannel == -1) {
            std::cerr << "Failed to open channel for plane " << id << std::endl;
            continue;
        }
        MsgSend(planeChannel, &commandMsg, sizeof(commandMsg), 0, 0);
        name_close(planeChannel);
    }
}
