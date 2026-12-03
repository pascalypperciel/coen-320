#include "ComputerSystem.h"
#include "ATCTimer.h"
#include <cerrno>
#include <cstdio>
#include <ctime>        // For std::time_t, std::localtime
#include <iomanip>      // For std::put_time
#include <cmath>
#include <string>
#include <semaphore.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <cstring> // For memcpy
#include <sys/neutrino.h>
#include <cstdint>

// COEN320 Task 3.1, set the display channel name (it should be the same as the Coen320_Lab (Task0) Display channel name)
#define display_channel_name "displaycrash"


ComputerSystem::ComputerSystem() : shm_fd(-1), shared_mem(nullptr), running(false) {}

ComputerSystem::~ComputerSystem() {
    joinThread();
    cleanupSharedMemory();
}

bool ComputerSystem::initializeSharedMemory() {
	// Open the shared memory object
	while (true) {
        // COEN320 Task 3.2
		// Attempt to open the shared memory object (You need to use the same name as Task 2 in Radar)
        // In case of error, retry until successful
        // e.g. shm_open("/radar_shared_mem", O_RDONLY, 0666);
        // COEN320 Task 3.3
		// Map the shared memory object into the process's address space
        // The shared memory should be mapped to "shared_mem" (check for errors)

        // Open existing shared memory object (taken from lab 3)
        shm_fd = shm_open("/radar_shared_mem.txt", O_RDONLY, 0666);
        if (shm_fd == -1) {
            perror("shm_open (shared memory may not exist yet)");
            exit(EXIT_FAILURE);
        }

        // Map shared memory into process address space (also mostly taken from lab 3)
        shared_mem = (SharedMemory *)mmap(NULL, sizeof(SharedMemory), PROT_READ, MAP_SHARED, shm_fd, 0);
        if (shared_mem == MAP_FAILED) {
            perror("mmap");
            exit(EXIT_FAILURE);
        }

        std::cout << "Shared memory initialized successfully." << std::endl;
        return true;
	}
}

void ComputerSystem::cleanupSharedMemory() {
    if (shared_mem && shared_mem != MAP_FAILED) {
        munmap(shared_mem, sizeof(SharedMemory));
    }
    if (shm_fd != -1) {
        close(shm_fd);
    }
}

bool ComputerSystem::startMonitoring() {
    if (initializeSharedMemory()) {
        operatorChannelId = ChannelCreate(_NTO_CHF_PRIVATE);
        if (operatorChannelId == -1) {
            std::perror("Operator command channel");
            return false;
        }
        running = true; // will be used in monitorAirspace
        std::cout << "Starting monitoring thread." << std::endl;
        monitorThread = std::thread(&ComputerSystem::monitorAirspace, this);
        monitorOperatorInput = std::thread(&ComputerSystem::processMessage, this);
        return true;
    } else {
        std::cerr << "Failed to initialize shared memory. Monitoring not started.\n";
        return false;
    }
}

void ComputerSystem::joinThread() {
    if (monitorThread.joinable()) {
        monitorThread.join();
    }
    if (monitorOperatorInput.joinable()) {
        ChannelDestroy(operatorChannelId);
        monitorOperatorInput.join();
        operatorChannelId = -1;
    }
}

void ComputerSystem::processMessage() {
    while (true) {
        Message_inter_process command{};
        int rcvid = MsgReceive(operatorChannelId, &command, sizeof(command), nullptr);
        if (rcvid == -1) {
            if (errno == EINTR) {
                continue;
            }
            return;
        }
        if (rcvid == 0) {
            continue;
        }

        if (command.type != MessageType::REQUEST_CHANGE_OF_HEADING ||
            command.dataSize != sizeof(msg_change_heading)) {
            MsgError(rcvid, EINVAL);
            continue;
        }

        std::string channelName = "plsnocrash" + std::to_string(command.planeID);
        int planeChannel = name_open(channelName.c_str(), 0);
        if (planeChannel == -1) {
            MsgError(rcvid, errno);
            continue;
        }

        int status = MsgSend(planeChannel, &command, sizeof(command), nullptr, 0);
        int sendError = errno;
        name_close(planeChannel);
        if (status == -1) {
            MsgError(rcvid, sendError);
        } else {
            MsgReply(rcvid, status, nullptr, 0);
        }
    }
}

void ComputerSystem::monitorAirspace() {
    sem_t* semaphore = sem_open("/radar_shm_sem", 0);
    if (semaphore == SEM_FAILED) {
        std::perror("ComputerSystem sem_open");
        return;
    }
	//std::cout << "Initial is_empty value: " << shared_mem->is_empty.load() << std::endl;
	ATCTimer timer(1,0);
	// Vector to store plane data
	std::vector<msg_plane_info> plane_data_vector;
	constexpr std::size_t capacity = sizeof(SharedMemory::plane_data) / sizeof(msg_plane_info);
	plane_data_vector.reserve(capacity);
	uint64_t timestamp = 0;
    // Keep monitoring until Radar marks the simulation finished.
	while (running) {
        if (sem_trywait(semaphore) == -1) {
            if (errno != EAGAIN && errno != EINTR) {
                std::perror("ComputerSystem sem_trywait");
                break;
            }
            timer.waitTimer();
            continue;
        } else {
            if (shared_mem->finished) {
                sem_post(semaphore);
                //std::cout << "No planes in airspace. Stopping monitoring.\n";
                break;
            }
            const auto count = static_cast<std::size_t>(shared_mem->count);
            const auto bytes = count * sizeof(msg_plane_info);
            if (count == 0 || count > capacity ||
                (timestamp == shared_mem->timestamp && count == plane_data_vector.size() &&
                 std::memcmp(plane_data_vector.data(), shared_mem->plane_data, bytes) == 0)) {
                sem_post(semaphore);
                if (count == 0 && plane_data_vector.empty()) {
                    std::cout << "Waiting for planes in airspace...\n";
                }
                timer.waitTimer();
                continue;
            }
        	// Print separator and timestamp
            //std::cout << "\n================= Shared Memory Update =================\n";

            // Display the timestamp in a readable format
            timestamp = shared_mem->timestamp;
            //std::cout << "Last Update Timestamp: " << timestamp << "\n";
            //std::cout << "Number of planes in shared memory: " << shared_mem->count << "\n";

            plane_data_vector.resize(count);
            std::memcpy(plane_data_vector.data(), shared_mem->plane_data, bytes);
            sem_post(semaphore);
        }
		//**************Call Collision Detector*********************
		if (plane_data_vector.size()>1) {
	        sendCrashesThread = std::thread(&ComputerSystem::checkCollision, this, timestamp, plane_data_vector);
			sendCrashesThread.join();
		}
        //else { std::cout << "No collision possible with single plane\n"; }
        // Sleep for a short interval before the next poll
       timer.waitTimer();
    }
    sem_close(semaphore);
	running = false;
	std::cout << "Exiting monitoring loop." << std::endl;
}

void ComputerSystem::checkCollision(uint64_t currentTime, std::vector<msg_plane_info> planes) {
    //std::cout << "Checking for collisions at time: " << currentTime << std::endl;
    // COEN320 Task 3.4
    // detect collisions between planes in the airspace within the time constraint
    // You need to Iterate through each pair of planes and in case of collision,
    // store the pair of plane IDs that are predicted to collide
    // You can use the function checkAxes provided below to check if two planes will collide
    // COEN320 Task 3.5
    // in case of collision, send message to Display system
    /*
    HINT:
    In case of collision a Message (type Message_inter_process) should be sent to the Display system
    The data field of the message should contain the list of pairs of plane IDs that are predicted to collide
    Make sure to fill dataSize field of the message appropriately
    e.g. (here a std::pair<int,int> is used to represent a pair of colliding planes)

    */

    // Prepare the message
    Message_inter_process msg_to_send;
    std::vector<std::pair<int, int>> collisionPairs;

    for (int i = 0; i < planes.size(); ++i) {
        for (int j = i + 1; j < planes.size(); ++j) {
            if (checkAxes(planes[i], planes[j])) {
                //std::cout << "Collision predicted between plane " << planes[i].id << " and plane " << planes[j].id << std::endl;
                // Store the collision pair plane ID 0 and 1
                collisionPairs.emplace_back(planes[i].id, planes[j].id);
            }
        }
    }

    if (collisionPairs.empty()) {
        //std::cout << "No collisions predicted at this time." << std::endl;
        return;
    }

    // Serialize collisionPairs
    size_t numPairs = collisionPairs.size();
    size_t dataSize = numPairs * sizeof(std::pair<int, int>);

    msg_to_send.planeID = -1;
    msg_to_send.type = MessageType::COLLISION_DETECTED;
    msg_to_send.dataSize = dataSize;
    //std::cout << dataSize << " crash data size" << std::endl;
    std::memcpy(msg_to_send.data.data(), collisionPairs.data(), dataSize);
    sendCollisionToDisplay(msg_to_send);
}

bool ComputerSystem::checkAxes(msg_plane_info plane1, msg_plane_info plane2) {
    // COEN320 Task 3.4
    // A collision is defined as two planes entering the defined airspace constraints within the time constraint
    // You need to implement the logic to check if plane1 and plane2 will collide within the time constraint
    // Return true if they will collide, false otherwise
    // A simple approach is to just check if their positions will be within the defined constraints (e.g., CONSTRAINT_X, CONSTRAINT_Y, CONSTRAINT_Z)
    // A more accurate approach would involve calculating their future positions based on their velocities
    // and checking if those future positions will be within the defined constraints within the time constraint
    for (int i = 0; i <= timeConstraintCollisionFreq; ++i) {
        // plane 1
        double futurePosX1 = plane1.PositionX + plane1.VelocityX * i;
        double futurePosY1 = plane1.PositionY + plane1.VelocityY * i;
        double futurePosZ1 = plane1.PositionZ + plane1.VelocityZ * i;

        // plane 2
        double futurePosX2 = plane2.PositionX + plane2.VelocityX * i;
        double futurePosY2 = plane2.PositionY + plane2.VelocityY * i;
        double futurePosZ2 = plane2.PositionZ + plane2.VelocityZ * i;

        if (std::abs(futurePosX1 - futurePosX2) <= CONSTRAINT_X &&
            std::abs(futurePosY1 - futurePosY2) <= CONSTRAINT_Y &&
            std::abs(futurePosZ1 - futurePosZ2) <= CONSTRAINT_Z) {
            return true; // Collision predicted
        }
    }

    return false; // No collision predicted
}


void ComputerSystem::sendCollisionToDisplay(const Message_inter_process& msg){
	int display_channel = name_open(display_channel_name, 0);
	if (display_channel == -1) {
		if (errno != ENOENT) {
			perror("Computer system: Error occurred while attaching to display");
		}
		return;
	}
	int reply;

	int status = MsgSend(display_channel, &msg, sizeof(msg), &reply, sizeof(reply));
	if (status == -1) {
		perror("Computer system: Error occurred while sending message to display channel");
	}
	name_close(display_channel);
}

void ComputerSystem::sendPlaneDataToDisplay(uint64_t currentTime, std::vector<msg_plane_info> planes) {
	if (planes.size() == 0)
		return;

	int display_channel = name_open(display_channel_name, 0);
	if (display_channel == -1) {
		throw std::runtime_error("Computer system: Error occurred while attaching to display");
	}
	int reply;

	Message_inter_process msg_to_send;

    uint32_t count = static_cast<uint32_t>(planes.size());
    size_t payload_bytes = count * sizeof(planes);
    size_t dataSize = sizeof(count) + payload_bytes;
    std::cout << dataSize << std::endl;

	msg_to_send.header = false;
	msg_to_send.planeID = -1;
	msg_to_send.type = MessageType::REQUEST_POSITION;
	msg_to_send.dataSize = dataSize;
	std::memcpy(msg_to_send.data.data(), planes.data(), dataSize);
	std::cout << "sending data from planes to display system" << std::endl;
	int status = MsgSend(display_channel, &msg_to_send, sizeof(msg_to_send), &reply, sizeof(reply));
	if (status == -1) {
		perror("Computer system: Error occurred while sending plane data to display channel");
    }
}
