#include "OperatorConsole.h"

#include <sstream>
#include <string>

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

        std::cout << "Plane " << id << " requested velocity ("
                  << x << ", " << y << ", " << z << ")\n";
    }
}
