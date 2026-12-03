#pragma once

#include <thread>
#include <atomic>
#include <chrono>
#include <iostream>
#include <string>
#include <sys/stat.h>
#include <zmq.hpp>
#include <cstring>

#include "lidar_controller.hpp"

class LidarPublisher {
public:
    LidarPublisher(LidarController* controller) 
        : controller_(controller), running_(false) {}

    ~LidarPublisher() {
        stop();
    }

    void start() {
        if (running_) return;
        running_ = true;
        pub_thread_ = std::thread(&LidarPublisher::publishLoop, this);
    }

    void stop() {
        if (!running_) return;
        running_ = false;
        if (pub_thread_.joinable()) {
            pub_thread_.join();
        }
    }

private:
    void publishLoop() {
        try {
            zmq::context_t context(1);
            // Zpětná kompatibilita pro starší verze cppzmq
#ifdef ZMQ_CPP11
            zmq::socket_t publisher(context, zmq::socket_type::pub);
            zmq::socket_t raw_publisher(context, zmq::socket_type::pub);
#else
            zmq::socket_t publisher(context, ZMQ_PUB);
            zmq::socket_t raw_publisher(context, ZMQ_PUB);
#endif

            std::string ipc_path = "ipc:///tmp/robot-lidar";
            publisher.bind(ipc_path);
            chmod("/tmp/robot-lidar", 0777); // aby mohl cist kdokoli

            std::string raw_ipc_path = "ipc:///tmp/robot-lidar-raw";
            raw_publisher.bind(raw_ipc_path);
            chmod("/tmp/robot-lidar-raw", 0777);

            std::cout << "📡 [LidarPublisher] ZMQ PUB běží na " << ipc_path
                      << " (DISTANCE 20 Hz) a " << raw_ipc_path
                      << " (LIDAR_RAW_PTR)" << std::endl;

            uint64_t last_raw_seq = 0;
            int tick = 0;
            while (running_) {
                uint64_t cur_seq = controller_->latestRawSeq();
                if (cur_seq != 0 && cur_seq != last_raw_seq) {
                    last_raw_seq = cur_seq;
                    uint64_t slot_idx = cur_seq % lidar_core::RawLidarRingShm::kCapacity;
                    uint64_t ts_ns = controller_->latestRawTsNs();
                    std::string ptr_topic = "LIDAR_RAW_PTR";
                    std::string ptr_payload = "{\"seq\":" + std::to_string(cur_seq) +
                                              ",\"slot\":" + std::to_string(slot_idx) +
                                              ",\"mono_ns\":" + std::to_string(ts_ns) + "}";
                    zmq::message_t t_msg(ptr_topic.size());
                    std::memcpy(t_msg.data(), ptr_topic.c_str(), ptr_topic.size());
                    zmq::message_t p_msg(ptr_payload.size());
                    std::memcpy(p_msg.data(), ptr_payload.c_str(), ptr_payload.size());
                    raw_publisher.send(t_msg, zmq::send_flags::sndmore);
                    raw_publisher.send(p_msg, zmq::send_flags::none);
                }

                // Deterministická bezpečnostní DISTANCE stále na 20 Hz (každý 10. 5ms tick)
                if ((tick % 10) == 0) {
                    float dist = -1.0f;
                    if (controller_->getDistance(dist)) {
                        std::string topic = "DISTANCE";
                        std::string payload = "{\"distance\": " + std::to_string(dist) + "}";

                        zmq::message_t topic_msg(topic.size());
                        std::memcpy(topic_msg.data(), topic.c_str(), topic.size());

                        zmq::message_t payload_msg(payload.size());
                        std::memcpy(payload_msg.data(), payload.c_str(), payload.size());

                        publisher.send(topic_msg, zmq::send_flags::sndmore);
                        publisher.send(payload_msg, zmq::send_flags::none);
                    }
                }
                ++tick;
                std::this_thread::sleep_for(std::chrono::milliseconds(5)); // 200 Hz wakeup pro SHM pointer
            }
        } catch (const std::exception& e) {
            std::cerr << "❌ [LidarPublisher] Chyba v ZMQ smyčce: " << e.what() << std::endl;
        }
    }

    LidarController* controller_;
    std::atomic<bool> running_;
    std::thread pub_thread_;
};
