// lidar_proc_service.cpp — Samostatná služba Pásma 2: LIDAR-PROC (port 9224)
// ---------------------------------------------------------------------------
// • Čte surové LiDAR řezy a L2 IMU přes POSIX SHM (/robot_lidar_raw)
// • Odebírá ZMQ ODM (9003 DRIVE), 20Hz dávku GYRO (9016 GNSS-IMU) a LIDAR_RAW_PTR (9002 na ipc:///tmp/robot-lidar-raw)
// • Striktně NIKDY neodebírá ipc:///tmp/robot-fusion (zaručeně acyklický DAG!)
// • Provádí motion deskewing v CoR B, SurfacePatch (12x12 m @ 10 cm) a LIDAR-ODO
// • Zapisuje narovnané skeny + t_offset_ns + intensity + SurfacePatch do /robot_lidar_deskewed
// • Publikuje ZMQ (ipc:///tmp/robot-lidar-proc): LIDAR_ODO, SURFACE, LIDAR_DESKEW_PTR
// • TCP příkazy (127.0.0.1:9224): PING, START, STOP, STATUS, RESET_ODOM, EXIT, SHUTDOWN
// ---------------------------------------------------------------------------

#include "core/calibration.hpp"
#include "core/lidar_proc_engine.hpp"
#include "core/shm_ring.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#include <zmq.hpp>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr uint16_t kDefaultPort = 9224;
constexpr const char* kBindAddr = "127.0.0.1";

std::atomic<bool> g_shutting_down{false};
std::atomic<int> g_listen_fd{-1};
std::mutex g_clients_mtx;
std::vector<int> g_client_socks;

inline double nowMonoS() {
    using namespace std::chrono;
    return static_cast<double>(
               duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count()) *
           1e-9;
}

void sendLine(int sock, const std::string& msg) {
    std::string out = msg + "\n";
    ::send(sock, out.data(), out.size(), MSG_NOSIGNAL);
}

void stopListener() {
    int fd = g_listen_fd.exchange(-1);
    if (fd >= 0) {
        ::shutdown(fd, SHUT_RDWR);
        ::close(fd);
    }
}

void closeAllClients() {
    std::lock_guard<std::mutex> lg(g_clients_mtx);
    for (int s : g_client_socks) {
        ::shutdown(s, SHUT_RDWR);
        ::close(s);
    }
    g_client_socks.clear();
}

void publishZmq(zmq::socket_t& pub, const char* topic, const std::string& payload) {
    const std::size_t tlen = std::strlen(topic);
    zmq::message_t tmsg(tlen);
    std::memcpy(tmsg.data(), topic, tlen);
    zmq::message_t pmsg(payload.size());
    std::memcpy(pmsg.data(), payload.data(), payload.size());
    pub.send(tmsg, zmq::send_flags::sndmore);
    pub.send(pmsg, zmq::send_flags::none);
}

bool recvMultipartStr(zmq::socket_t& sub, std::string& topic_out, std::string& payload_out) {
    zmq::message_t tmsg;
    if (!sub.recv(tmsg, zmq::recv_flags::dontwait)) return false;
    topic_out.assign(static_cast<const char*>(tmsg.data()), tmsg.size());
    payload_out.clear();
    while (tmsg.more()) {
        zmq::message_t pmsg;
        if (!sub.recv(pmsg, zmq::recv_flags::none)) break;
        if (payload_out.empty()) {
            payload_out.assign(static_cast<const char*>(pmsg.data()), pmsg.size());
        }
        tmsg.move(pmsg);
    }
    return true;
}

class LidarProcService {
public:
    LidarProcService(std::string calib_path, double lidar_offset_x_m)
        : calib_path_(std::move(calib_path)), lidar_offset_x_m_(lidar_offset_x_m) {}

    ~LidarProcService() {
        stop();
    }

    bool start() {
        std::lock_guard<std::mutex> lg(mtx_);
        if (running_.load()) return true;

        lidar_core::RobotLidarCalibration calib;
        if (!lidar_core::loadRobotCalibration(calib_path_, calib, lidar_offset_x_m_)) {
            std::cerr << "[LIDAR-PROC] Failed to load calibration: " << calib_path_ << std::endl;
            return false;
        }
        engine_.init(calib);

        if (!deskew_shm_.openPosix(lidar_core::kDeskewedLidarShmName, true, lidar_core::kDeskewShmMagic)) {
            std::cerr << "[LIDAR-PROC] Failed to create POSIX SHM: "
                      << lidar_core::kDeskewedLidarShmName << std::endl;
            return false;
        }

        raw_shm_.openPosix(lidar_core::kRawLidarShmName, false, lidar_core::kRawShmMagic);
        running_.store(true);
        reset_requested_.store(false);
        worker_ = std::thread(&LidarProcService::workerLoop, this);
        std::cout << "[LIDAR-PROC] Started (calib=" << calib_path_ << ")" << std::endl;
        return true;
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lg(mtx_);
            if (!running_.load()) return;
            running_.store(false);
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        raw_shm_.close();
        deskew_shm_.close();
        std::cout << "[LIDAR-PROC] Stopped" << std::endl;
    }

    void resetOdometry() {
        reset_requested_.store(true);
    }

    bool isRunning() const noexcept { return running_.load(); }

    std::string statusLine() const {
        if (!running_.load()) return "IDLE";
        std::lock_guard<std::mutex> lg(status_mtx_);
        std::ostringstream oss;
        oss << "RUNNING {\"frames\":" << frames_processed_.load()
            << ",\"raw_seq\":" << last_raw_seq_.load()
            << ",\"shm_open\":" << (raw_shm_.isOpen() ? "true" : "false")
            << ",\"last_odo\":" << (last_odo_json_.empty() ? "{}" : last_odo_json_)
            << ",\"last_surface\":" << (last_surface_json_.empty() ? "{}" : last_surface_json_)
            << "}";
        return oss.str();
    }

private:
    void workerLoop() {
        try {
            zmq::context_t ctx(1);
#ifdef ZMQ_CPP11
            zmq::socket_t pub(ctx, zmq::socket_type::pub);
            zmq::socket_t sub_drive(ctx, zmq::socket_type::sub);
            zmq::socket_t sub_imu(ctx, zmq::socket_type::sub);
            zmq::socket_t sub_raw(ctx, zmq::socket_type::sub);
#else
            zmq::socket_t pub(ctx, ZMQ_PUB);
            zmq::socket_t sub_drive(ctx, ZMQ_SUB);
            zmq::socket_t sub_imu(ctx, ZMQ_SUB);
            zmq::socket_t sub_raw(ctx, ZMQ_SUB);
#endif
            const std::string pub_ep = "ipc:///tmp/robot-lidar-proc";
            pub.bind(pub_ep);
            ::chmod("/tmp/robot-lidar-proc", 0777);

            sub_drive.connect("ipc:///tmp/robot-drive");
            sub_drive.set(zmq::sockopt::subscribe, "ODM");

            sub_imu.connect("ipc:///tmp/robot-gnss-imu");
            sub_imu.set(zmq::sockopt::subscribe, "GYRO");

            sub_raw.connect("ipc:///tmp/robot-lidar-raw");
            sub_raw.set(zmq::sockopt::subscribe, "LIDAR_RAW_PTR");

            zmq::pollitem_t items[] = {
                {static_cast<void*>(sub_drive), 0, ZMQ_POLLIN, 0},
                {static_cast<void*>(sub_imu), 0, ZMQ_POLLIN, 0},
                {static_cast<void*>(sub_raw), 0, ZMQ_POLLIN, 0},
            };

            auto slot_buf = std::make_unique<lidar_core::RawLidarSlot>();
            uint64_t next_raw_seq = raw_shm_.isOpen() ? (raw_shm_.latestSeq() + 1u) : 1u;
            if (raw_shm_.isOpen()) {
                std::cout << "[LIDAR-PROC] Attached to /robot_lidar_raw (seq="
                          << raw_shm_.latestSeq() << ")" << std::endl;
            }

            while (running_.load() && !g_shutting_down.load()) {
                if (reset_requested_.exchange(false)) {
                    engine_.resetOdometry();
                }

                if (!raw_shm_.isOpen()) {
                    if (raw_shm_.openPosix(lidar_core::kRawLidarShmName, false, lidar_core::kRawShmMagic)) {
                        const uint64_t init_seq = raw_shm_.latestSeq();
                        next_raw_seq = init_seq + 1u;
                        std::cout << "[LIDAR-PROC] Attached to /robot_lidar_raw (seq="
                                  << init_seq << ")" << std::endl;
                    }
                }

                zmq::poll(items, 3, std::chrono::milliseconds(2));
                const double t_now = nowMonoS();

                std::string topic, payload;
                while (recvMultipartStr(sub_drive, topic, payload)) {
                    if (topic == "ODM") engine_.pushOdmJson(payload, t_now);
                }
                while (recvMultipartStr(sub_imu, topic, payload)) {
                    if (topic == "GYRO") engine_.pushF9rGyroJson(payload, t_now);
                }
                while (recvMultipartStr(sub_raw, topic, payload)) {
                    // Pointer serves as fast wake-up; actual sequence reads lock-free from raw_shm_.
                }

                if (!raw_shm_.isOpen()) continue;

                const uint64_t latest = raw_shm_.latestSeq();
                if (latest == 0) continue;

                if (next_raw_seq > latest + 1u) {
                    // Producer SHM was recreated or reset.
                    next_raw_seq = latest;
                }
                if (latest >= lidar_core::RawLidarRingShm::kCapacity &&
                    next_raw_seq <= latest - lidar_core::RawLidarRingShm::kCapacity + 4u) {
                    next_raw_seq = latest - lidar_core::RawLidarRingShm::kCapacity + 16u;
                }

                while (next_raw_seq <= latest && running_.load()) {
                    if (raw_shm_.readSlot(next_raw_seq, *slot_buf)) {
                        last_raw_seq_.store(next_raw_seq, std::memory_order_relaxed);
                        lidar_core::ProcStepOutput step_out;
                        if (engine_.processRawSlot(*slot_buf, &deskew_shm_, step_out)) {
                            frames_processed_.fetch_add(1, std::memory_order_relaxed);
                            publishZmq(pub, "LIDAR_ODO", step_out.odo_json);
                            publishZmq(pub, "SURFACE", step_out.surface_json);
                            publishZmq(pub, "LIDAR_DESKEW_PTR", step_out.ptr_json);
                            {
                                std::lock_guard<std::mutex> slg(status_mtx_);
                                last_odo_json_ = step_out.odo_json;
                                last_surface_json_ = step_out.surface_json;
                            }
                        }
                    }
                    ++next_raw_seq;
                }
            }
        } catch (const std::exception& e) {
            std::cerr << "[LIDAR-PROC] Worker exception: " << e.what() << std::endl;
        }
    }

    std::string calib_path_;
    double lidar_offset_x_m_ = 0.37;
    lidar_core::LidarProcEngine engine_{};
    lidar_core::ShmRingAccessor<lidar_core::RawLidarRingShm> raw_shm_;
    lidar_core::ShmRingAccessor<lidar_core::DeskewedLidarRingShm> deskew_shm_;

    mutable std::mutex mtx_;
    mutable std::mutex status_mtx_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> reset_requested_{false};
    std::atomic<uint64_t> frames_processed_{0};
    std::atomic<uint64_t> last_raw_seq_{0};
    std::string last_odo_json_;
    std::string last_surface_json_;
};

void handleClient(int sock, LidarProcService& svc) {
    {
        std::lock_guard<std::mutex> lg(g_clients_mtx);
        g_client_socks.push_back(sock);
    }

    std::string buffer;
    char tmp[512];
    while (!g_shutting_down.load()) {
        ssize_t n = ::recv(sock, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        buffer.append(tmp, static_cast<std::size_t>(n));

        std::size_t pos = 0;
        while ((pos = buffer.find('\n')) != std::string::npos) {
            std::string line = buffer.substr(0, pos);
            buffer.erase(0, pos + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();

            if (line == "PING") {
                sendLine(sock, "PONG LIDAR_PROC");
            } else if (line == "START") {
                sendLine(sock, svc.start() ? "OK STARTED" : "ERR START");
            } else if (line == "STOP") {
                svc.stop();
                sendLine(sock, "OK STOPPED");
            } else if (line == "STATUS") {
                sendLine(sock, svc.statusLine());
            } else if (line == "RESET_ODOM") {
                svc.resetOdometry();
                sendLine(sock, "OK RESET_ODOM");
            } else if (line == "EXIT") {
                sendLine(sock, "BYE LIDAR_PROC");
                ::shutdown(sock, SHUT_RDWR);
                goto done;
            } else if (line == "SHUTDOWN") {
                if (svc.isRunning()) {
                    sendLine(sock, "ERR CANNOT_SHUTDOWN_WHILE_RUNNING (STOP first)");
                } else {
                    sendLine(sock, "SHUTTING DOWN");
                    g_shutting_down.store(true);
                    stopListener();
                    goto done;
                }
            } else {
                sendLine(sock, "ERR UNKNOWN COMMAND");
            }
        }
    }

done:
    ::close(sock);
    std::lock_guard<std::mutex> lg(g_clients_mtx);
    g_client_socks.erase(std::remove(g_client_socks.begin(), g_client_socks.end(), sock), g_client_socks.end());
}

} // namespace

int main(int argc, char** argv) {
    std::string calib_path = "calibration.dat";
    uint16_t port = kDefaultPort;
    double lidar_offset_x_m = 0.37;
    bool autostart = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--calib" && i + 1 < argc) calib_path = argv[++i];
        else if (a == "--port" && i + 1 < argc) port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (a == "--lidar-offset-x" && i + 1 < argc) lidar_offset_x_m = std::stod(argv[++i]);
        else if (a == "--autostart") autostart = true;
    }

    auto sig_handler = [](int) {
        g_shutting_down.store(true);
        stopListener();
    };
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);

    LidarProcService svc(calib_path, lidar_offset_x_m);
    if (autostart) svc.start();

    int listen_sock = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_sock < 0) {
        std::perror("socket");
        return 1;
    }
    g_listen_fd.store(listen_sock);

    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, kBindAddr, &addr.sin_addr) <= 0) {
        std::perror("inet_pton");
        return 1;
    }
    if (bind(listen_sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::perror("bind");
        return 1;
    }
    if (listen(listen_sock, 8) < 0) {
        std::perror("listen");
        return 1;
    }

    std::cout << "[LIDAR-PROC] TCP server listening on " << kBindAddr << ":" << port << std::endl;

    while (!g_shutting_down.load()) {
        sockaddr_in cli{};
        socklen_t len = sizeof(cli);
        int cs = accept(listen_sock, reinterpret_cast<sockaddr*>(&cli), &len);
        if (cs < 0) {
            if (g_shutting_down.load()) break;
            std::perror("accept");
            continue;
        }
        std::thread(handleClient, cs, std::ref(svc)).detach();
    }

    closeAllClients();
    svc.stop();
    std::cout << "[LIDAR-PROC] Shutdown complete." << std::endl;
    return 0;
}
