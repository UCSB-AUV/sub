/**
 * @file main.cpp
 * @author Alvin Lee (nitron532)
 * @date 2027-1-1
 * @brief Example for how to interact with the StubFCU class.
 * 
 * Starts a simple single-threaded client that sends IMU requests
 * and receives heartbeats / IMU responses.
 * 
 */

#include "stub_fcu.h"
#include <cstring>
#include <cassert>

void handle_heartbeat(const mavlink_message_t& msg, int i){
    std::cout << "Message "<< i << ": Got heartbeat from " << msg.sysid << " " << msg.compid << std::endl;
}

void handle_message(const mavlink_message_t& msg, int i){
    std::cout << "Handling message " << i <<std::endl;
    switch (msg.msgid){
        case MAVLINK_MSG_ID_HEARTBEAT: 
            {
                handle_heartbeat(msg, i);
                break;
            }
        case MAVLINK_MSG_ID_RAW_IMU:
            {
                mavlink_raw_imu_t raw_imu;

                mavlink_msg_raw_imu_decode(&msg, &raw_imu);

                // Access raw sensor fields (int16_t)
                int16_t ax = raw_imu.xacc;
                int16_t ay = raw_imu.yacc;
                int16_t az = raw_imu.zacc;
                int16_t gx = raw_imu.xgyro;
                int16_t gy = raw_imu.ygyro;
                int16_t gz = raw_imu.zgyro;
                uint8_t imu_id = raw_imu.id; // 0-indexed IMU instance

                
                std::cout << "Message "<< i << ": IMU: " << ax << " " << ay << " " << az << " " << gx << " " << gy
                << " " << gz << " " << imu_id << std::endl;
                break;
            }
        default:
            std::cout << "huh" << std::endl;
            break;
    }
}

int main(int argc, char** argv){

    if(argc < 3){
        std::cerr << "Usage: ./main <send_interval: double> <port: int> <realistic: 0 for incremental, non-zero for realistic> <seed: int, negative for random, nonnegative for passed seed>" << std::endl;
        exit(1);
    }

    int port = std::atoi(argv[2]);
    double interval = std::stod(argv[1]);
    bool realistic = std::atoi(argv[3]);
    int seed = std::atoi(argv[4]);

    std::thread fcu_thread([&]{
        StubFCU tester(port, interval, realistic, seed);
    });

    std::this_thread::sleep_for(std::chrono::seconds(3));


    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if(sock < 0){
        throw std::runtime_error("Failed to open socket.");
    }

    sockaddr_in server_addr{};
    server_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);

    if(connect(sock, (sockaddr*)&server_addr, sizeof(server_addr)) < 0){
        throw std::runtime_error("Connection failed");
    }

    uint8_t sysid = 42;
    uint8_t compid = static_cast<uint8_t>(MAV_COMP_ID_USER1);
    uint8_t fcu_compid = static_cast<uint8_t>(MAV_COMP_ID_AUTOPILOT1);

    int i = 0;
    while(true){
        i++;
        mavlink_message_t msg;

        int msg_len = mavlink_msg_command_long_pack_chan(
            sysid,
            compid,
            MAVLINK_COMM_1,
            &msg,
            sysid,
            fcu_compid,
            MAV_CMD_REQUEST_MESSAGE,        // Command ID: 512
            0,                              // Confirmation
            MAVLINK_MSG_ID_RAW_IMU,         // param1: Message ID (27)
            0.0f,                           // param2: Request specific IMU instance (0 for default/all)
            0.0f, 0.0f, 0.0f, 0.0f, 0.0f    // param3 - param7 (unused)
        );

        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        msg_len = mavlink_msg_to_send_buffer(buf, &msg);
        int sent_bytes = 0;
        while(sent_bytes < msg_len){
            int curr_send_bytes = send(sock, buf, msg_len-sent_bytes, MSG_NOSIGNAL);
            if(curr_send_bytes < 0){
                throw std::runtime_error("send_msg() failed to send " + std::to_string(msg.msgid));
            }
            sent_bytes += curr_send_bytes;
        }

        mavlink_status_t status;
        
        // while (true){
        // this doesn't necessarily receive the IMU response from the previous send, since a heartbeat may be sent in between the IMU request and the IMU response
            uint8_t recv_buf[MAVLINK_MAX_PACKET_LEN];
            ssize_t received_bytes = recv(sock, recv_buf, sizeof(recv_buf), 0);
            if (received_bytes == 0){
                std::cout << "StubFCU closed connection" << std::endl; 
            }
            if (received_bytes < 0) {
                if (errno == EINTR) continue;
                throw std::system_error(errno, std::generic_category(), "StubFCU tester receive error:");
            }
            for (ssize_t j = 0; j < received_bytes; j++) {
                if (mavlink_parse_char(MAVLINK_COMM_0, recv_buf[j], &msg, &status) == MAVLINK_FRAMING_OK) {
                    handle_message(msg, i);
                }
            }
            // break; // what if the socket doesnt have all the bytes yet?
        // }
        // a more realistic design should delegate sending to a worker thread so 
        // the receiver thread doesn't block on a send.

    }

    return 0;
}