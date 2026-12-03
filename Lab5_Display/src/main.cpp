#include <cmath>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>        // For std::time_t, std::localtime
#include <iostream>
#include <iomanip>      // For std::put_time
#include <sstream>
#include <thread>
#include <type_traits>
#include <utility>
#include <fcntl.h>
#include <semaphore.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include "../../Lab5_Computer/src/Msg_structs.h"
#define display_channel_name "displaycrash"

static void showAircraftPositions(std::atomic<bool>& running) {
    int fd = shm_open("/radar_shared_mem.txt", O_RDONLY, 0);
    if (fd == -1) {
        std::perror("Display shm_open");
        return;
    }
    void* mapping = mmap(nullptr, sizeof(SharedMemory), PROT_READ, MAP_SHARED, fd, 0);
    if (mapping == MAP_FAILED) {
        std::perror("Display mmap");
        close(fd);
        return;
    }
    close(fd);

    sem_t* semaphore = sem_open("/radar_shm_sem", 0);
    if (semaphore == SEM_FAILED) {
        std::perror("Display sem_open");
        munmap(mapping, sizeof(SharedMemory));
        return;
    }

    const auto* shared = static_cast<const SharedMemory*>(mapping);
    constexpr std::size_t capacity = sizeof(shared->plane_data) / sizeof(msg_plane_info);
    msg_plane_info planes[capacity];
    int previousCount = -1;

    while (running.load()) {
        // Copy one Radar update under its semaphore. Print after releasing it.
        if (sem_trywait(semaphore) == 0) {
            if (shared->finished) {
                sem_post(semaphore);
                running.store(false);
                break;
            }
            int count = shared->count;
            if (count < 0 || static_cast<std::size_t>(count) > capacity) {
                sem_post(semaphore);
                std::cerr << "Display received an invalid aircraft count\n";
                break;
            }
            const auto bytes = static_cast<std::size_t>(count) * sizeof(msg_plane_info);
            const bool changed = count != previousCount ||
                                 std::memcmp(planes, shared->plane_data, bytes) != 0;
            if (changed) {
                std::memcpy(planes, shared->plane_data, bytes);
            }
            sem_post(semaphore);

            if (changed && count == 0) {
                std::cout << "No aircraft in airspace\n";
            } else if (changed) {
                std::ostringstream positions;
                positions << "\nAircraft positions\n" << std::left
                          << std::setw(10) << "ID" << std::setw(12) << "X"
                          << std::setw(12) << "Y" << "Z\n";
                for (int i = 0; i < count; ++i) {
                    const auto& plane = planes[i];
                    positions << std::setw(10) << plane.id << std::setw(12) << plane.PositionX
                              << std::setw(12) << plane.PositionY << plane.PositionZ << '\n';
                }
                std::cout << positions.str() << std::flush;
            }
            previousCount = count;
        } else if (errno != EAGAIN && errno != EINTR) {
            std::perror("Display sem_trywait");
            break;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    sem_close(semaphore);
    munmap(mapping, sizeof(SharedMemory));
}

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
    std::atomic<bool> running{true};
    std::thread positionThread([&running] { showAircraftPositions(running); });
    while (running.load()) {
        Message_inter_process message {};
        struct _msg_info info {};

        // receive message
        // Wake periodically to check whether the position thread has stopped.
        const uint64_t timeout = 1000000000;
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr) == -1) {
            std::perror("Display TimerTimeout");
            break;
        }
        const int rcvid = MsgReceive(channel->chid, &message, sizeof(message), &info);

        //checks
        if (rcvid == -1) { //fail
            if (errno == EINTR || errno == ETIMEDOUT) {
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
            message.type != MessageType::COLLISION_DETECTED ||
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

    const bool finished = !running.exchange(false);
    positionThread.join();
    name_detach(channel, 0);
    return finished ? EXIT_SUCCESS : EXIT_FAILURE;
}

