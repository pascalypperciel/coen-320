#include "Radar.h"
#include <sys/dispatch.h>
#include <process.h>


Radar::Radar(uint64_t& tick_counter) : tick_counter_ref(tick_counter), activeBufferIndex(0), timer(1,0), stopThreads(false) {
	shm_fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
	if (shm_fd == -1) {
		perror("shm_open");
		exit(EXIT_FAILURE);
	}
	else {
		std::cout << "Shared memory opened and stored into the fd" << std::endl;
	}
	// Set the size of shared memory
	if (ftruncate(shm_fd, SHARED_MEMORY_SIZE) == -1) {
		perror("ftruncate");
		exit(EXIT_FAILURE);
	}

	// Map shared memory into process address space
	shared_mem = (SharedMemory *)mmap(NULL, SHARED_MEMORY_SIZE, PROT_READ | PROT_WRITE,
	MAP_SHARED, shm_fd, 0);
	if (shared_mem == MAP_FAILED) {
		perror("shared_mem returned MAP_FAILED");
		exit(EXIT_FAILURE);
	}
	else {
		std::cout << "Mapped area of memory to shared_mem" << std::endl;
	}

	// Open or create named semaphore
	sem_unlink(SEM_NAME);
	sharedMemorySemaphore = sem_open(SEM_NAME, O_CREAT, 0666, 1);
	if (sharedMemorySemaphore == SEM_FAILED) {
		perror("sem_open");
		exit(EXIT_FAILURE);
	}
	else {
		std::cout << "Successfully opened sharedMemorySemaphore!" << std::endl;
	}

	//Initialize shared data
	sem_wait(sharedMemorySemaphore);
	std::cout << "Sem_wait executed successfully" << std::endl;

	std::memset(shared_mem->plane_data, 0, sizeof(shared_mem->plane_data));  // Clear plane data
	std::cout << "memset first thing :)" << std::endl;
	shared_mem->count = 0;  // No planes initially
	shared_mem->finished = false;
	shared_mem->is_empty.store(true);  // Set the is_empty flag to false to not block reader
	std::cout << "initialized shared data struct" << std::endl;
	sem_post(sharedMemorySemaphore);
	std::cout << "Relinquished semaphore control" << std::endl;
	// clearSharedMemory(); //For future Use
	// Start threads for listening to airspace events
    Radar_channel = name_attach(NULL, "plscrash", 0);
    if (Radar_channel == nullptr) {
        perror("Failed to attach Radar channel");
        exit(EXIT_FAILURE);
    }
	Arrival_Departure = std::thread(&Radar::ListenAirspaceArrivalAndDeparture, this);
    UpdatePosition = std::thread(&Radar::ListenUpdatePosition, this);
}

Radar::~Radar() {
    // Join threads to ensure proper cleanup
    shutdown();
    clearSharedMemory();//For future Use */
}

void Radar::shutdown() {
    // Set stop flag and wait for threads to complete
    stopThreads.store(true);

    // If the channel exists, close it properly
    if (Radar_channel) {
        name_detach(Radar_channel, 0);
    }

    if (Arrival_Departure.joinable()) {
        Arrival_Departure.join();
    }
    if (UpdatePosition.joinable()) {
        UpdatePosition.join();
    }
}


// Method to get the current active buffer
std::vector<msg_plane_info>& Radar::getActiveBuffer() {
    return planesInAirspaceData[activeBufferIndex];
}
//Coen320_Lab4 (Task0): Create channel to be reachable by radar that wants to poll the Airplane
//Radar Channel name should contain your group name
//To choose the channel with concatenating your group name with "Radar"
//Note: It is critical to not interfere with other groups
void Radar::ListenAirspaceArrivalAndDeparture() {
	//Radar_channel = name_attach(NULL, "plscrash", 0);
	if (Radar_channel == NULL) {
		std::cerr << errno << std::endl;
		std::cerr << "Failed to create channel for Radar" << std::endl;
		exit(EXIT_FAILURE);
	}
	// Simulated listening for aircraft arrivals and departures

    while (!stopThreads.load()) {
        // Replace with IPC
        Message msg;
//        std::cout << "Message size is: " << sizeof(msg) << std::endl;
//        std::cout << "channel id is: " << Radar_channel->chid << std::endl;
//        printf("PID: %d, TID: %d\n", getpid(), gettid());
        int rcvid = MsgReceive(Radar_channel->chid, &msg, sizeof(msg), nullptr); // Replace with actual channel ID
        if (rcvid == 0) {
        	std::cout << "rcvid returned 0 :)" << std::endl;
        	continue;
        }
        else if (rcvid == -1) {
        	// Silently skip if MsgReceive fails, but no crash happens
        	std::cerr << "Error receiving airspace message:" << strerror(errno) << std::endl;
        	continue;
        }

        // Reply back to the client
        int msg_ret = msg.planeID;
        MsgReply(rcvid, 0, &msg_ret, sizeof(msg_ret)); // Send plane's ID back to airplane
        switch (msg.type) {
        case MessageType::ENTER_AIRSPACE:
            addPlaneToAirspace(msg);
            break;
        case MessageType::EXIT_AIRSPACE:
            removePlaneFromAirspace(msg.planeID);
            break;
        default:
        	//All other messages dropped
            //std::cerr << "Unknown airspace message type" << std::endl;
        	break;
        }

    }
}

void Radar::ListenUpdatePosition() {

    while (!stopThreads.load()) {
    	timer.waitTimer(); // Wait for the next timer interval before polling again
    	// Only poll airspace if there are planes
    	bool isEmpty;
    	{
    	    std::lock_guard<std::mutex> lock(airspaceMutex);
    	    isEmpty = planesInAirspace.empty();
    	}
    	if (!isEmpty) {
            pollAirspace();  // Call pollAirspace() to gather position data
            writeToSharedMemory();  // Write active buffer to shared memory //For future Use
            wasAirspaceEmpty = false;
        } else if (!wasAirspaceEmpty){
        	// Only write empty buffer once after transition to empty
        	writeToSharedMemory();  // Write to shared mem when all planes have left the airspace //For future Use
        	wasAirspaceEmpty = true;  // Set flag to indicate airspace is empty
        } else{
        	//std::cout << "Airspace is empty\n";
        }

    }
}

void Radar::pollAirspace(){

	airspaceMutex.lock();
	// Make a copy of the current planes in airspace to avoid modification during iteration
	std::unordered_set<int> planesToPoll = planesInAirspace;
	airspaceMutex.unlock();

	int inactiveBufferIndex = (activeBufferIndex + 1) % 2;
	std::vector<msg_plane_info>& inactiveBuffer = planesInAirspaceData[inactiveBufferIndex];
	inactiveBuffer.clear();

	//std::lock_guard<std::mutex> lock(bufferSwitchMutex);

	//make channel to aircraft
	for (int planeID: planesToPoll){

		//airspaceMutex.lock();
		bool isPlaneInAirspace = planesInAirspace.find(planeID) != planesInAirspace.end();
		//airspaceMutex.unlock();
		if (isPlaneInAirspace){
			try {
			// Confirm that the plane is still in airspace
				msg_plane_info plane_info = getAircraftData(planeID);
				if (plane_info.id == -1) {
					continue;
				}
				inactiveBuffer.emplace_back(plane_info);
			} catch (const std::exception& e) {
				// if error to process plane get next id and exception description
				std::cerr << "Radar: Failed to get plane data " << planeID << ": " << e.what() << "\n";
				continue;
			}
		}


		{
		    activeBufferIndex = inactiveBufferIndex;
		}
	}
}

msg_plane_info Radar::getAircraftData(int id) {
	//Coen320_Lab4 (Task0): You need to correct the channel name
	//You may use your group name + plane id

	std::string id_str = "plsnocrash"+std::to_string(id); // Convert integer id to string
	const char* ID = id_str.c_str();         // Convert string to const char*
	int plane_channel = name_open(ID, 0);

	if (plane_channel == -1) {
		throw std::runtime_error("Radar: Error occurred while attaching to channel");
	}

	// Prepare a message to request position data
	Message requestMsg;
	requestMsg.header = false; //ensures the thread doesn't go somewhere dumb?
	requestMsg.type = MessageType::REQUEST_POSITION;
	requestMsg.planeID = id;
	requestMsg.data = NULL;

	// Structure to hold the received position data
	msg_plane_info received_info{};

	std::cerr << "Radar: sending position request to " << ID << std::endl;

	// Send the position request to the aircraft and receive the response
	if (MsgSend(plane_channel, &requestMsg, sizeof(requestMsg), &received_info, sizeof(received_info)) == -1) {
		name_close(plane_channel);
		msg_plane_info invalid_plane{}; //create bad plane just to return something
		invalid_plane.id = -1;
		return invalid_plane;
		//throw std::runtime_error("Radar: Error occurred while sending request message to aircraft");
	}

	std::cerr << "Radar: received position reply from " << ID << std::endl;

	// Close the communication channel with the aircraft
	name_close(plane_channel);

	std::cout << "Radar polled aircraft " << received_info.id << " at X=" << received_info.PositionX << '\n';

	return received_info;
}

void Radar::addPlaneToAirspace(Message msg) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	int plane_data = msg.planeID;
    planesInAirspace.insert(plane_data);
    std::cout << "Plane " << msg.planeID << " added to airspace" << std::endl;
}

void Radar::removePlaneFromAirspace(int planeID) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	planesInAirspace.erase(planeID);  // Directly remove the integer from the list
	std::cout << "Plane " << planeID << " removed from airspace" << std::endl;
}


void Radar::writeToSharedMemory() {
	// COEN320 Lab4_5 Task 2.1
	/*
	You need to implement the shared memory writing process here
	Save SharedMemory structure to shared memory
	Make sure to use mutex to protect the buffer switching process (e.g., bufferSwitchMutex)
	To store aircraft data, use inactiveBuffer which is obtained from getActiveBuffer() method
	Check the code snippet below for reference
	at the end you need to unmap the shared memory and close the file descriptor


	 */

	// make a shared_memory struct
	bufferSwitchMutex.lock();
	// Get the active buffer based on the current active index
    std::vector<msg_plane_info>& bufferToRead = getActiveBuffer();
    activeBufferIndex = (activeBufferIndex + 1) % 2;
    bufferSwitchMutex.unlock();

    sem_wait(sharedMemorySemaphore);

    // Get the current timestamp
    shared_mem->timestamp = tick_counter_ref;
    shared_mem->is_empty.store(false);
    shared_mem->count = 0;
    std::cout  << "data to copy: " << bufferToRead.data() << std::endl;
    std::cout << "size of msg_plane_info struct: " << sizeof(msg_plane_info) << std::endl;
    std::cout << "size of bufferToRead: " << bufferToRead.size() << std::endl;
    std::cout << "size of shared_mem: " << sizeof(SharedMemory) << std::endl;
//    std::memcpy(shared_mem, bufferToRead.data(), bufferToRead.size()*sizeof(msg_plane_info));
	// Check if activeBuffer is empty and set the flag accordingly
    if (bufferToRead.empty()) {
		shared_mem->is_empty.store(true);
		shared_mem->count = 0;  // No planes
	} else {
            shared_mem->is_empty.store(false);
            shared_mem->count = bufferToRead.size();
            std::cout << "writing to memory: " << shared_mem->plane_data << "and " << bufferToRead.data() << std::endl;
            void *dest = std::memcpy(shared_mem->plane_data, bufferToRead.data(), bufferToRead.size() * sizeof(msg_plane_info));
            std::cout << dest << std::endl;
            bufferToRead.clear();
        }
    sem_post(sharedMemorySemaphore);

	// clean up
	std::cout << "Successfully wrote data to shared memory" << std::endl;
}

void Radar::clearSharedMemory() {
	// COEN320 Lab4_5 Task 2.2
	// You need to implement the shared memory clearing process here
	// Initialize the shared memory structure to an empty state
	// You need to clear plane_data, count, etc.
	// e.g.
	// Starting up the shared memory in the constructor
	// Create or open shared memory object


	int status;
	do {
		status = sem_wait(sharedMemorySemaphore);
	} while (status == -1 && errno == EINTR);
	if (status == 0) {
		shared_mem->count = 0;
		shared_mem->is_empty.store(true);
		shared_mem->finished = true;
		sem_post(sharedMemorySemaphore);
	} else {
		perror("Radar shutdown sem_wait");
	}

	// Finally unmap the shared memory and close the file descriptor
	munmap(shared_mem, SHARED_MEMORY_SIZE);
	close(shm_fd);
	sem_close(sharedMemorySemaphore);
	
}
