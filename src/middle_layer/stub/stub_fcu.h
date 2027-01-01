/**
 * @file stub_fcu.h
 * @author Alvin Lee (nitron532)
 * @date 2027-1-1
 * @brief Declares the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include <mavlink/common/mavlink.h>
#include <iostream>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <cerrno>

#include <atomic>
#include <thread>
#include <mutex>
#include <time.h>
#include <queue>
#include <functional>
#include <memory>
#include <condition_variable>

#include <limits>
#include <random>
#include <vector>

struct MavMessageWrapper{
    std::unique_ptr<uint8_t[]> msg_buf;
    uint16_t msg_len;
    int msg_id;

    MavMessageWrapper(uint8_t* data, uint16_t len, int id): msg_buf(data), msg_len(len), msg_id(id){}

    MavMessageWrapper(MavMessageWrapper&& other) noexcept = default;
    MavMessageWrapper& operator=(MavMessageWrapper&& other) noexcept = default;

    // enforcing move only
    MavMessageWrapper(const MavMessageWrapper&) = delete;
    MavMessageWrapper& operator=(const MavMessageWrapper&) = delete;

    ~MavMessageWrapper() = default;

};

class StubFCU{
    public:
        /**
         * @brief Listens for TCP connections on 127.0.0.1 on the passed port number.
         * 
         * Opens a socket and listens.
         * Upon accepting a connection, a heartbeat worker is created to send the heartbeat through the socket.
         * The worker sleeps for a second between each heartbeat send (1HZ).
         * 
         * @param[in] p The port number to bind to (must not be a system port, i.e. p > 1024)
         * @param[in] interval The max send interval for messages.
         * @param[in] realistic Whether or not to generate 16-bit signed values for fake IMU values.
         * @param[in] seed Seed for random IMU val generation, only for realistic mode. Negative seed uses random number for seed, nonnegative uses argument value.
         * @throws std::system_error Upon socket listening failures.
         * @throws std::invalid_argument Upon negative send interval argument.
         */
        StubFCU(int p, double interval, bool realistic, int16_t seed);
        
        ~StubFCU();

    private:
        int port;
        int sock;
        sockaddr_in address;
        socklen_t addrlen = sizeof(address);
        std::atomic<bool> die{false}; // set to true to kill heartbeat broadcasting
        std::thread heartbeat_enqueue_worker;
        std::thread send_worker;
        std::mutex queue_mutex;

        std::vector<int16_t> fake_imu_vals = std::vector<int16_t>(9, 0);
        std::vector<int16_t> fake_imu_steps = std::vector<int16_t>(9, 1);
        bool realistic_imu = false;
        std::mt19937 gen;
        // TODO config?
        std::uniform_int_distribution<int16_t> step_dist = std::uniform_int_distribution<int16_t>(-1028, 1028);

        const uint8_t system_id = 42;
        const uint8_t component_id = static_cast<uint8_t>(MAV_COMP_ID_AUTOPILOT1);
        int client_fd;

        std::chrono::steady_clock::time_point last_sent{std::chrono::steady_clock::now()};
        std::condition_variable send_cv;
        std::queue<MavMessageWrapper> message_queue;
        double send_interval = 1; 
        // send a message at most every send_interval 
        // if now - last_send < send_interval, block send_message() until the interval passes
        // may eventually want a client_fd vector so that we can support multiple clients

        /**
         * @brief Creates and binds the StubFCU listening socket on 127.0.0.1 on the given port.
         * 
         * 
         * @param[in] p The port number to bind to.
         * @throws std::invalid_argument If port is not within the valid range of (1024, 49151].
         * @throws std::system_error Upon socket creation and binding failures.
         */
        void open_socket(int p);

        /**
         * @brief Handle incoming MAVLink messages.
         * 
         * Handles received heartbeats or sends fake IMU data.
         * 
         * @param[in] msg The received message from the socket.
         */
        void handle_message(const mavlink_message_t& msg);

        /**
         * @brief Thread function for enqueueing heartbeat msg.
         * 
         * Uses the enqueue_msg() function with a sleep interval.
         * 
         * @param[in] _this The this pointer of the instance creating the heartbeat enqueuer thread.
         */
        static void enqueue_heartbeat(StubFCU* _this);

        /**
         * @brief Process received heartbeat message.
         * 
         * Prints received system and component ID.
         * In the future, can be extended for more functioanlity.
         * 
         * @param[in] msg The received message that had the MAVLINK_MSG_ID_HEARTBEAT message id.
         */
        void handle_heartbeat(const mavlink_message_t& msg);


        /**
         * @brief Thread function to send a MAVLink message over channel 0.
         * 
         * Pops from message queue and sends on an interval.
         * 
         * @param[in] _this The this pointer of the instance creating the heartbeat enqueuer thread.
         */
        static void send_msg(StubFCU* _this);


        /**
         * @brief Enqueues a message to be sent over channel 0.
         * 
         * Acquires queue mutex and moves data into MavWrapperMessage queue.
         * 
         * @param[in] msg_buf The packed msg buffer.
         * @param[in] msg_len The length of the packed message in bytes.
         * @param[in] msg_id The mavlink_message_t message id.
         */
        void enqueue_msg(uint8_t* msg_buf, uint16_t msg_len, int msg_id);

        /**
         * @brief Steps fake raw IMU values based on realistic toggle.
         * 
         * Either increments by 1 (non-realistic) or steps values in 16-bit signed range.
         */
        void step_fake_raw_imu();
};