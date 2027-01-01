/**
 * @file stub_fcu.cpp
 * @author Alvin Lee (nitron532)
 * @date 2027-1-1
 * @brief Implements the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include "stub_fcu.h"

void StubFCU::open_socket(int p){
    if(p <= 1024 || p > 49151){
            throw std::invalid_argument("Passed port " + std::to_string(p) +" is invalid. Use one in range (1024, 49151].");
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

StubFCU::StubFCU(int p, double interval, bool realistic, int16_t seed){
    try{
        this->realistic_imu = realistic;
        if(realistic){
            std::random_device rd;
            this->gen = std::mt19937(seed < 0 ? rd() : seed);

            std::uniform_int_distribution<int16_t> val_dist(
                std::numeric_limits<int16_t>::min(),
                std::numeric_limits<int16_t>::max()
            );

            for(size_t i = 0; i < this->fake_imu_vals.size(); i++){
                this->fake_imu_vals[i] = val_dist(this->gen);
                this->fake_imu_steps[i] = this->step_dist(this->gen);
            }
        }
        if(interval < 0){
            throw std::invalid_argument("Invalid interval argument, must be positive.");
        }
        this->send_interval = interval;
        this->open_socket(p);
        if(listen(this->sock,0) < 0){
                throw std::system_error(errno, std::generic_category(), "StubFCU failed to listen on socket:");
        }
        while(true){
            sockaddr* client_addr = nullptr;
            socklen_t client_addr_len = sizeof(client_addr);
            std::cout << "Listening on localhost port " << this->port << std::endl;
            this->client_fd = accept(this->sock, client_addr, &client_addr_len);

            if(this->client_fd < 0){
                throw std::system_error(errno, std::generic_category(), "StubFCU failed to accept on socket:");
            }

            this->heartbeat_enqueue_worker = std::thread(this->enqueue_heartbeat, this);
            this->send_worker = std::thread(this->send_msg, this);

            mavlink_message_t msg;
            mavlink_status_t status;
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];

            while (!this->die){
                ssize_t received_bytes = recv(this->client_fd, buf, sizeof(buf), 0);
                if (received_bytes == 0){
                    std::cout << "Peer closed connection to StubFCU, returning to listening state" << std::endl; 
                    this->heartbeat_enqueue_worker.join();
                    this->send_worker.join();
                    this->message_queue = {};
                    break;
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
    close(this->sock);
    close(this->client_fd);
    this->die = true;
    this->heartbeat_enqueue_worker.join();
    this->send_worker.join();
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
                            this->step_fake_raw_imu();
                            time_t now = time(nullptr);
                            if (now == -1) {
                                throw std::runtime_error("time() call failed when packing fake IMU data.");
                            }

                            // Populate mavlink_raw_imu_t (note: time_usec expects microseconds)
                            mavlink_raw_imu_t raw_imu_nums{};
                            raw_imu_nums.time_usec = static_cast<uint64_t>(now) * 1000000ULL;
                            raw_imu_nums.xacc = this->fake_imu_vals[0];
                            raw_imu_nums.yacc = this->fake_imu_vals[1];
                            raw_imu_nums.zacc = this->fake_imu_vals[2];
                            raw_imu_nums.xgyro = this->fake_imu_vals[3];
                            raw_imu_nums.ygyro = this->fake_imu_vals[4];
                            raw_imu_nums.zgyro = this->fake_imu_vals[5];
                            raw_imu_nums.xmag = this->fake_imu_vals[6];
                            raw_imu_nums.ymag = this->fake_imu_vals[7];
                            raw_imu_nums.zmag = this->fake_imu_vals[8];
                            raw_imu_nums.id = 0;
                            raw_imu_nums.temperature = 0;

                            // Optional: Send COMMAND_ACK with MAV_RESULT_ACCEPTED before the data
                            // send_command_ack(cmd.command, MAV_RESULT_ACCEPTED, msg.sysid, msg.compid, this->client_fd);

                            // std::cout << "Sending IMU message with " << this->fake_IMU_val << std::endl;

                            mavlink_message_t msg;
                            uint16_t msg_len = mavlink_msg_raw_imu_encode_chan(
                                this->system_id,
                                this->component_id,
                                MAVLINK_COMM_0,
                                &msg,
                                &raw_imu_nums
                            );

                            uint8_t* buf = new uint8_t[MAVLINK_MAX_PACKET_LEN];
                            msg_len = mavlink_msg_to_send_buffer(buf, &msg);

                            this->enqueue_msg(buf, msg_len, msg.msgid);
                            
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


void StubFCU::enqueue_heartbeat(StubFCU* _this){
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

        mavlink_message_t msg;
        uint16_t msg_len = mavlink_msg_heartbeat_encode_chan(
            _this->system_id,
            _this->component_id,
            MAVLINK_COMM_0,
            &msg,
            &heartbeat
        );
        uint8_t* buf = new uint8_t[MAVLINK_MAX_PACKET_LEN];
        msg_len = mavlink_msg_to_send_buffer(buf, &msg);

        _this->enqueue_msg(buf, msg_len, msg.msgid);

        // std::cout << "Sent heartbeat" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1)); // 1 HZ heartbeat rate, following MAVLink standard
    }
}


void StubFCU::send_msg(StubFCU* _this){

    while(!_this->die){
        std::unique_lock<std::mutex> lock(_this->queue_mutex);
        _this->send_cv.wait(lock, [&]{
            return (static_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now() - _this->last_sent).count() >= _this->send_interval && !_this->message_queue.empty()) || _this->die;
        });
        if(_this->die){break;}
        MavMessageWrapper wrap = std::move(_this->message_queue.front());
        _this->message_queue.pop();
        lock.unlock();
        int sent_bytes = 0;
        while(sent_bytes < wrap.msg_len){
            int curr_send_bytes = send(_this->client_fd, wrap.msg_buf.get()+sent_bytes, wrap.msg_len-sent_bytes, MSG_NOSIGNAL);
            if(curr_send_bytes < 0){
                throw std::runtime_error("send_msg() failed to send " + std::to_string(wrap.msg_id));
            }
            sent_bytes += curr_send_bytes;
        }
        _this->last_sent = std::chrono::steady_clock::now();

    }
}

void StubFCU::enqueue_msg(uint8_t* msg_buf, uint16_t msg_len, int msg_id ){
    std::lock_guard<std::mutex> lock(this->queue_mutex);
    this->message_queue.emplace(msg_buf, msg_len, msg_id);
    this->send_cv.notify_one();
}

void StubFCU::step_fake_raw_imu(){
    if(this->realistic_imu){
        for(size_t i = 0; i < this->fake_imu_steps.size(); i++){
            int16_t step = this->step_dist(this->gen);
            if(step > 0 && this->fake_imu_steps[i] > std::numeric_limits<int16_t>::max() - step){
                this->fake_imu_steps[i] = std::numeric_limits<int16_t>::max();
            }
            else if(step < 0 && this->fake_imu_steps[i] < std::numeric_limits<int16_t>::min() - step){
                this->fake_imu_steps[i] = std::numeric_limits<int16_t>::min();
            }
            else{
                this->fake_imu_steps[i] += step;
            }
        }
    }
    for(size_t i = 0; i < this->fake_imu_vals.size(); i++){
        int16_t step = this->fake_imu_steps[i];
        if(step > 0 && this->fake_imu_vals[i] > std::numeric_limits<int16_t>::max() - step){
            this->fake_imu_vals[i] = std::numeric_limits<int16_t>::max();
        }
        else if(step < 0 && this->fake_imu_vals[i] < std::numeric_limits<int16_t>::min() - step){
            this->fake_imu_vals[i] = std::numeric_limits<int16_t>::min();
        }
        else{
            this->fake_imu_vals[i] += step;
        }
    }
}