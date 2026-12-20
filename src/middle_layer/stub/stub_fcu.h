/**
 * @file stub_fcu.h
 * @author Alvin Lee (nitron532)
 * @date 2026-12-16
 * @brief Declares the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include <mavlink/common/mavlink.h>
#include <iostream>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <cerrno>
#include <mutex>
#include <time.h>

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
         * @throws std::system_error Upon socket listening failures.
         */
        StubFCU(int p);

    private:
        int port;
        int sock;
        sockaddr_in address;
        socklen_t addrlen = sizeof(address);
        std::atomic<bool> die{false}; // set to true to kill heartbeat broadcasting
        std::thread heartbeat_send_worker;
        std::thread heartbeat_receive_worker;
        std::mutex send_mutex;
        int16_t fake_IMU_val = 0;
        const uint8_t system_id = 42;
        const uint8_t component_id = static_cast<uint8_t>(MAV_COMP_ID_AUTOPILOT1);
        // may eventually want a client_fd vector so we dont have to pass it everywhere and so that we can support multiple clients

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
        void handle_message(const mavlink_message_t& msg, int client_fd);

        /**
         * @brief Thread function for sending heartbeat.
         * 
         * Uses the send_msg() function with a sleep interval.
         * 
         * @param[in] _this The this pointer of the instance creating the heartbeat sender thread.
         * @param[in] client_fd The socket file descriptor used for the connected client.
         */
        static void send_heartbeat(StubFCU* _this, int client_fd);

        /**
         * @brief Process received heartbeat message.
         * 
         * Prints received system and component ID.
         * In the future, can be extended for more functioanlity.
         * 
         * @param[in] msg The received message that had the MAVLINK_MSG_ID_HEARTBEAT message id.
         */
        void handle_heartbeat(const mavlink_message_t& msg);

        template <typename PackFn>
        void send_msg(PackFn&& pack, int client_fd, ); //this may end up being a shared function between stub middle layer and stubFCU
        // do the pack functions for encode_ chan all take the same parameters?
        // if not, packing / encoding can happen outside, while sending can just be the mutexed while in this function without a template.
};
/*

StubFCU                                                             StubMiddleLayer

    |------------------------------- channel 1 -----------mutex-----heartbeat send thread
    |                                                       |-------main command requester thread
    V                                                                  ^
main handler thread -----mutex------ channel 0 ------------------------|
heartbeat send thread ----|

why this works with the concerns in the second proposal:
- only one thread reads (the main thread), no recv contention
- threads send on the same channel, so packets are received with consistent id tuple and seq order


templated pack message function (shared between stub fcu and stub middle layer. could maybe make a mavlink utils class?)



or 
heartbeat worker <-----------------channel 1-------------> heartbeat worker
telemetry main thread <------------channel 0-------------> main requester thread

argument against the second proposal
- the channels share one TCP connection, calling read on this means channel 0 traffic might end up going to heartbeat worker
if the heartbeat worker calls recv first
- main threads and workers share sys and component IDs, but have different seq numbers since theyre on different channels.
this may trigger some packet loss response when the middle layer sees weirdly ordered packets coming from the same (sysid, compid)
even though theyre on separate channels

*/