#include <cmath>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>        // For std::time_t, std::localtime
#include <iostream>
#include <iomanip>      // For std::put_time
#include <type_traits>
#include <utility>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>

#include "../../Lab5_Computer/src/Msg_structs.h"
#define display_channel_name "displaycrash"

int main() {
    using AircraftPair = std::pair<int, int>;
    static_assert(std::is_standard_layout<AircraftPair>::value &&
                  sizeof(AircraftPair) == sizeof(int[2]) &&
                  offsetof(AircraftPair, second) == sizeof(int),
                  "Computer must send each pair as two consecutive aircraft IDs");  //maybe overkill/unnecessary..?

    // connect to display channel
    const char* channelName = "displaycrash";
    name_attach_t* channel = name_attach(nullptr, channelName, 0);
    if (channel == nullptr) {
        std::perror("Display name_attach");
        return EXIT_FAILURE;
    }

    //start listening for messages
    std::cout << "Display listening on " << channelName << std::endl;
    while (true) {
        Message_inter_process message {};
        struct _msg_info info {};

        // receive message
        const int rcvid = MsgReceive(channel->chid, &message, sizeof(message), &info);

        //checks
        if (rcvid == -1) { //fail
            if (errno == EINTR) {
                continue;
            }
            std::perror("Display MsgReceive");
            break;
        }
        if (rcvid == 0) { // pulse 
            struct _pulse pulse;
            std::memcpy(&pulse, &message, sizeof(pulse));
            if (pulse.code == _PULSE_CODE_DISCONNECT) { 
                ConnectDetach(pulse.scoid); //detach if it's a disconnect pulse
            }
            continue;
        }

        const auto received = static_cast<std::size_t>(info.msglen);
        if (received != sizeof(message)) { // if it's not a message we want
            std::uint16_t systemType;
            std::memcpy(&systemType, &message, sizeof(systemType));
            if (received >= sizeof(systemType) && systemType == _IO_CONNECT) {
                MsgReply(rcvid, EOK, nullptr, 0); // reply to IO_CONNECT to accept the connection with EOK
            } else {
                MsgError(rcvid, EINVAL);
            }
            continue;
        }

        if (static_cast<std::size_t>(info.srcmsglen) != received ||
            (message.type != MessageType::COLLISION_DETECTED && message.type != MessageType::REQUEST_POSITION) ||
            message.dataSize == 0 || message.dataSize > message.data.size() ||
            message.dataSize % sizeof(AircraftPair) != 0) { 
            MsgError(rcvid, EINVAL); // reply with error if any of the checks fail
            continue;
        }

        // print the collisions received (probably temporary, they want fancier display stuff later)
        for (std::size_t offset = 0; offset < message.dataSize; offset += sizeof(AircraftPair)) {
            int ids[2];
            std::memcpy(ids, message.data.data() + offset, sizeof(ids));
            std::cout << "Collision between aircraft " << ids[0] << " and " << ids[1] << std::endl;
        }

        //reply so that Lab5_Computer can resume sending messages
        MsgReply(rcvid, EOK, nullptr, 0);
    }

    name_detach(channel, 0);
    return EXIT_FAILURE;
}

