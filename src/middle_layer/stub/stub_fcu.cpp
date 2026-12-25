/**
 * @file stub_fcu.cpp
 * @author Alvin Lee (nitron532)
 * @date 2026-12-24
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
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to create the listening socket:");
        }
        if(setsockopt(this->sock, SOL_SOCKET,  SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt))){
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to set socket option:");
        }
        this->address.sin_family = AF_INET;
        this->address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        this->address.sin_port = htons(this->port);
        if(bind(this->sock, (sockaddr*) &this->address, this->addrlen) < 0){
            throw std::system_error(errno, std::generic_category(), "StubFCU failed to bind listening socket:");
        }
}

StubFCU::StubFCU(int p){
    try{
        this->open_socket(p);
        while(true){
            if(listen(this->sock,0) < 0){
                throw std::system_error(errno, std::generic_category(), "StubFCU failed to listen on socket:");
            }
            sockaddr* client_addr = nullptr;
            socklen_t client_addr_len = sizeof(client_addr);
            std::cout << "Listening on localhost port " << this->port << std::endl;
            this->client_fd = accept(this->sock, client_addr, &client_addr_len);

            this->heartbeat_send_worker = std::thread(this->send_heartbeat, this);

            mavlink_message_t msg;
            mavlink_status_t status;
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];

            while (!this->die){
                ssize_t received_bytes = recv(this->client_fd, buf, sizeof(buf), 0);
                if (received_bytes == 0){
                    std::cout << "Peer closed connection to StubFCU, returning to listening state" << std::endl; 
                }
                if (received_bytes < 0) {
                    if (errno == EINTR) continue;
                    throw std::system_error(errno, std::generic_category(), "StubFCU receive error:");
                }
                for (ssize_t i = 0; i < received_bytes; i++) {
                    if (mavlink_parse_char(MAVLINK_COMM_1, buf[i], &msg, &status) == MAVLINK_FRAMING_OK) {
                        this->handle_message(msg);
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

StubFCU::~StubFCU(){
    close(this->client_fd);
}

void StubFCU::handle_heartbeat(const mavlink_message_t& msg){
    // Deserialize raw message into heartbeat struct
    // HEARTBEAT heartbeat;
    // MsgMap map(&msg);
    // heartbeat.deserialize(map); //can now access struct fields

    std::cout << "Got heartbeat from " << msg.sysid << " " << msg.compid << std::endl;
    // other handling for the client's system state, type, etc.
}

// a more realistic design should delegate sending to a worker thread so 
// the receiver thread (main thread here) doesn't block on a send.
void StubFCU::handle_message(const mavlink_message_t& msg) {
    switch (msg.msgid) { 
        case MAVLINK_MSG_ID_HEARTBEAT: {
            this->handle_heartbeat(msg);
            break;
        }

        case MAVLINK_MSG_ID_COMMAND_LONG: {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&msg, &cmd);

            switch (cmd.command) {
                case MAV_CMD_REQUEST_MESSAGE: {
                    switch (static_cast<uint32_t>(cmd.param1)) {
                        case MAVLINK_MSG_ID_RAW_IMU: {
                            this->fake_IMU_val++;
                            time_t now = time(nullptr);
                            if (now == -1) {
                                throw std::runtime_error("time() call failed when packing fake IMU data.");
                            }

                            // Populate mavlink_raw_imu_t (note: time_usec expects microseconds)
                            mavlink_raw_imu_t raw_imu_nums{};
                            raw_imu_nums.time_usec = static_cast<uint64_t>(now) * 1000000ULL;
                            raw_imu_nums.xacc = this->fake_IMU_val;
                            raw_imu_nums.yacc = this->fake_IMU_val;
                            raw_imu_nums.zacc = this->fake_IMU_val;
                            raw_imu_nums.xgyro = this->fake_IMU_val;
                            raw_imu_nums.ygyro = this->fake_IMU_val;
                            raw_imu_nums.zgyro = this->fake_IMU_val;
                            raw_imu_nums.xmag = this->fake_IMU_val;
                            raw_imu_nums.ymag = this->fake_IMU_val;
                            raw_imu_nums.zmag = this->fake_IMU_val;
                            raw_imu_nums.id = 0;
                            raw_imu_nums.temperature = 0;

                            // Optional: Send COMMAND_ACK with MAV_RESULT_ACCEPTED before the data
                            // send_command_ack(cmd.command, MAV_RESULT_ACCEPTED, msg.sysid, msg.compid, this->client_fd);

                            std::cout << "Sending IMU message with " << this->fake_IMU_val << std::endl;
                            this->send_msg(mavlink_msg_raw_imu_encode_chan, raw_imu_nums);
                            break;
                        }
                        default:
                            std::cout << "Unhandled requested message ID: " << cmd.param1 << std::endl;
                            break;
                    }
                    break; // Break out of MAV_CMD_REQUEST_MESSAGE
                }
                default:
                    std::cout << "Unhandled command ID: " << cmd.command << std::endl;
                    break;
            }
            break;
        }

        default:
            std::cout << "Something else, msgid: " << msg.msgid << std::endl;
            break;
    }
}


void StubFCU::send_heartbeat(StubFCU* _this){
    std::cout << "StubFCU heartbeat worker started " << std::endl;
    // TODO may want to wrap this while inside another one incase we want the StubFCU to be temporarily offline
    while(!_this->die){
        mavlink_heartbeat_t heartbeat{};   // value-initialize so unset fields are zero
        heartbeat.type          = MAV_TYPE_SUBMARINE;
        heartbeat.autopilot     = MAV_AUTOPILOT_ARDUPILOTMEGA;
        heartbeat.base_mode     = 0;
        heartbeat.custom_mode   = 0;

        // different MAV_STATEs could be implemented later to simulate a real boot up;
        // for now the stub just reports active right away
        heartbeat.system_status = MAV_STATE_ACTIVE;

        _this->send_msg(mavlink_msg_heartbeat_encode_chan, heartbeat);

        std::cout << "Sent heartbeat" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1)); // 1 HZ heartbeat rate, following MAVLink standard
    }
}


template <typename PackFn, typename PackData>
void StubFCU::send_msg(PackFn pack, PackData& data){
    std::lock_guard<std::mutex> lock(this->send_mutex);
    mavlink_message_t msg;
    uint16_t msg_len = pack(
        this->system_id,
        this->component_id,
        MAVLINK_COMM_0,
        &msg,
        &data
    );
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    msg_len = mavlink_msg_to_send_buffer(buf, &msg);
    int sent_bytes = 0;
    while(sent_bytes < msg_len){
        int curr_send_bytes = send(this->client_fd, buf, msg_len-sent_bytes, MSG_NOSIGNAL);
        if(curr_send_bytes < 0){
            throw std::runtime_error("send_msg() failed to send " + std::to_string(msg.msgid));
        }
        sent_bytes += curr_send_bytes;
    }

}