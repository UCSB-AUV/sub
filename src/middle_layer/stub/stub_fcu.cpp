/**
 * @file stub_fcu.cpp
 * @author Alvin Lee (nitron532)
 * @date 2026-12-16
 * @brief Implements the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include "stub_fcu.h"

void StubFCU::open_socket(int p){
    if(p <= 1024 || p > 49151){
            throw std::invalid_argument("Passed port is invalid. Use one in range (1024, 49151].");
        }
        this->port = p;
        int opt = 1;
        if( (this->sock = socket(AF_INET, SOCK_STREAM, 0)) < 0 ){
            // perror("StubFCU failed to create the listening socket");
            // exit(EXIT_FAILURE);
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to create the listening socket:");
        }
        if(setsockopt(this->sock, SOL_SOCKET,  SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt))){
            // perror("StubFCU failed setsockopt");
            // exit(EXIT_FAILURE);
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to set socket option:");
        }
        this->address.sin_family = AF_INET;
        this->address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        this->address.sin_port = htons(this->port);
        if(bind(this->sock, (sockaddr*) &this->address, this->addrlen) < 0){
            // perror("StubFCU failed to bind listening socket");
            // exit(EXIT_FAILURE);
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to bind listening socket:");
        }
}

StubFCU::StubFCU(int p){
    try{
        this->open_socket(p);
        while(true){
            if(listen(this->sock,0) < 0){
                // perror("Server failed to listen on socket");
                // exit(EXIT_FAILURE);
                throw std::system_error(errno, std::generic_category(), "StubFCU failed to listen on socket:");
            }
            sockaddr* client_addr = nullptr;
            socklen_t client_addr_len = sizeof(client_addr);
            std::cout << "Listening on localhost port " << this->port << std::endl;
            int client_fd = accept(this->sock, client_addr, &client_addr_len);

            this->heartbeat_send_worker = std::thread(this->send_heartbeat, this, client_fd);

            mavlink_message_t msg;
            mavlink_status_t status;
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];

            while (!this->die){
                ssize_t received_bytes = recv(client_fd, buf, sizeof(buf), 0);
                if (received_bytes == 0){
                    std::cout << "Peer closed connection to StubFCU, returning to listening state" << std::endl; 
                }
                if (received_bytes < 0) {
                    if (errno == EINTR) continue;
                    throw std::system_error(errno, std::generic_category(), "StubFCU receive error:");
                }
                for (ssize_t i = 0; i < received_bytes; i++) {
                    if (mavlink_parse_char(MAVLINK_COMM_1, buf[i], &msg, &status) == MAVLINK_FRAMING_OK) {
                        this->handle_message(msg, client_fd);
                    }
                }
            }
            
        }
    } 
    catch(const std::system_error& e){
        std::cerr << "StubFCU System Error (" << e.code() << "): " << e.what() << std::endl;
    }
    catch(const std::invalid_argument& e){
        std::cerr << "StubFCU Argument Error: " << e.what() << std::endl;
    }

}

void StubFCU::handle_heartbeat(const mavlink_message_t& msg){
    // Deserialize raw message into heartbeat struct
    // HEARTBEAT heartbeat;
    // MsgMap map(&msg);
    // heartbeat.deserialize(map); //can now access struct fields

    std::cout << "Got heartbeat from " << msg.sysid << " " << msg.compid << std::endl;
    // other handling for the client's system state, type, etc.
}

void StubFCU::handle_message(const mavlink_message_t& msg, int client_fd){
    switch (msg.msgid) { 
        case MAVLINK_MSG_ID_HEARTBEAT: 
            this->handle_heartbeat(msg);
            break;

        case MAVLINK_MSG_ID_RAW_IMU:
            this->fake_IMU_val++;
            {   //todo wrap the send in a loop, or just send it over the templated function that has the mutex and while loop
                std::lock_guard<std::mutex> lock(this->send_mutex);
                time_t now = time(nullptr);
                if(now == -1){
                    throw std::runtime_error("time() call failed when packing fake IMU data.");
                }
                mavlink_message_t IMU_msg;
                mavlink_raw_imu_t raw_imu_nums{
                    static_cast<uint64_t>(now),
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    this->fake_IMU_val,
                    0,
                    0
                };
                uint16_t msg_len = mavlink_msg_raw_imu_encode_chan(
                    this->system_id,
                    this->component_id,
                    MAVLINK_COMM_0,
                    &IMU_msg,
                    &raw_imu_nums
                );
                uint8_t buf[MAVLINK_MAX_PACKET_LEN];
                msg_len = mavlink_msg_to_send_buffer(buf, &IMU_msg);
                send(client_fd, buf, msg_len, MSG_NOSIGNAL);
            }
            break;
        default:
            break;

    }
}

void StubFCU::send_heartbeat(StubFCU* _this, int client_fd){
    std::cout << "Heartbeat worker started " << std::endl;
    // TODO may want to wrap this while inside another one incase we want the StubFCU to be temporarily offline
    while(!_this->die){
        // from https://github.com/mavlink/mavlink/blob/master/examples/cpp/udp_example.cpp, modified for TCP and AUV use

        mavlink_heartbeat_t heartbeat{};   // value-initialize so unset fields are zero
        heartbeat.type          = MAV_TYPE_SUBMARINE;
        heartbeat.autopilot     = MAV_AUTOPILOT_ARDUPILOTMEGA;
        heartbeat.base_mode     = 0;
        heartbeat.custom_mode   = 0;
        // different MAV_STATEs could be implemented later to simulate a real boot up;
        // for now the stub just reports active right away
        heartbeat.system_status = MAV_STATE_ACTIVE;

        mavlink_message_t msg;

        {
            std::lock_guard<std::mutex> lock(_this->send_mutex);

            // Packs the struct, fills in the header and CRC, and assigns the sequence
            // number from channel 0's counter, all in one call.
            mavlink_msg_heartbeat_encode_chan(
                _this->system_id,
                _this->component_id,
                MAVLINK_COMM_0,
                &msg,
                &heartbeat);

            uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
            const uint16_t msg_len = mavlink_msg_to_send_buffer(buffer, &msg);

            int total_bytes_sent = send(client_fd, buffer, msg_len, 0);

            // deviation from example: send until all bytes are sent.
            while(total_bytes_sent < msg_len) {
                int ret = send(client_fd, buffer + total_bytes_sent, msg_len-total_bytes_sent, MSG_NOSIGNAL);
                if(ret < 0){
                    perror("Failed to send heartbeat, stopping");
                    break;
                }
                total_bytes_sent += ret;
            }
        }

        std::cout << "Sent heartbeat" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1)); // 1 HZ heartbeat rate, following MAVLink standard
    }
}
