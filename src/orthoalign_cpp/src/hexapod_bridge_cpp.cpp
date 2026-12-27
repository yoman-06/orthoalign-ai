#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <orthoalign_interfaces/msg/pose6_d.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <cstdio>
#include <string>
#include <sstream>
#include <thread>
#include <mutex>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <chrono>

class HexapodBridge : public rclcpp::Node {
public:
    HexapodBridge() : Node("hexapod_bridge_cpp") {
        this->declare_parameter("port", "/dev/ttyUSB0");
        this->declare_parameter("baud", 115200);
        std::string port = this->get_parameter("port").as_string();

        open_serial(port);

        pose_sub_ = this->create_subscription<orthoalign_interfaces::msg::Pose6D>(
            "/ortho/pose_command", 10, std::bind(&HexapodBridge::pose_callback, this, std::placeholders::_1));

        raw_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/hexapod/servo_raw", 10, std::bind(&HexapodBridge::raw_callback, this, std::placeholders::_1));

        pose_pub_ = this->create_publisher<orthoalign_interfaces::msg::Pose6D>("/ortho/pose_state", 10);

        stop_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/esp32/stop", std::bind(&HexapodBridge::stop_callback, this, std::placeholders::_1, std::placeholders::_2));
        home_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/esp32/home", std::bind(&HexapodBridge::home_callback, this, std::placeholders::_1, std::placeholders::_2));

        read_thread_ = std::thread(&HexapodBridge::read_loop, this);
        RCLCPP_INFO(this->get_logger(), "Hexapod Bridge C++ démarré sur %s", port.c_str());
    }

    ~HexapodBridge() {
        running_ = false;
        if (read_thread_.joinable()) read_thread_.join();
        if (serial_fd_ >= 0) close(serial_fd_);
    }

private:
    int serial_fd_ = -1;
    bool running_ = true;
    std::thread read_thread_;
    std::mutex serial_mutex_;

    rclcpp::Subscription<orthoalign_interfaces::msg::Pose6D>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr raw_sub_;
    rclcpp::Publisher<orthoalign_interfaces::msg::Pose6D>::SharedPtr pose_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_, home_srv_;

    void open_serial(const std::string& port) {
        // O_NOCTTY seulement : on veut un read() bloquant (VTIME gère le timeout).
        serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY);
        if (serial_fd_ == -1) {
            RCLCPP_ERROR(this->get_logger(), "Impossible d'ouvrir %s: %s", port.c_str(), strerror(errno));
            return;
        }

        struct termios options;
        if (tcgetattr(serial_fd_, &options) != 0) {
            RCLCPP_ERROR(this->get_logger(), "tcgetattr(%s) a échoué: %s", port.c_str(), strerror(errno));
            close(serial_fd_);
            serial_fd_ = -1;
            return;
        }

        // MODE RAW OBLIGATOIRE.
        // Sans cfmakeraw(), le port reste en mode "terminal" : ECHO, ICANON et ISIG
        // sont actifs. Le tty renvoie alors à l'ESP32 tout ce que l'ESP32 émet.
        // L'ESP32 reçoit son propre "READY"/"ERR UNKNOWN" comme une commande
        // inconnue, répond "ERR UNKNOWN", qui est ré-échoé, etc. : boucle infinie.
        cfmakeraw(&options);

        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);

        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~PARENB;   // pas de parité
        options.c_cflag &= ~CSTOPB;   // 1 bit de stop
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;       // 8 bits de données
        options.c_cflag &= ~CRTSCTS;  // pas de flow control matériel

        // read() rend la main après 100 ms sans octet (0 = timeout, pas une erreur).
        options.c_cc[VMIN]  = 0;
        options.c_cc[VTIME] = 1;

        if (tcsetattr(serial_fd_, TCSANOW, &options) != 0) {
            RCLCPP_ERROR(this->get_logger(), "tcsetattr(%s) a échoué: %s", port.c_str(), strerror(errno));
            close(serial_fd_);
            serial_fd_ = -1;
            return;
        }

        // Jette les octets résiduels d'une exécution précédente (anciens ERR UNKNOWN).
        tcflush(serial_fd_, TCIFLUSH);

        RCLCPP_INFO(this->get_logger(), "Port série %s ouvert en mode raw (115200 8N1)", port.c_str());
    }

    void send_line(const std::string& line) {
        std::lock_guard<std::mutex> lock(serial_mutex_);
        if (serial_fd_ < 0) return;

        std::string cmd = line + "\n";
        size_t sent = 0;
        while (sent < cmd.size()) {
            ssize_t n = write(serial_fd_, cmd.data() + sent, cmd.size() - sent);
            if (n < 0) {
                if (errno == EINTR) continue;
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                      "Écriture série impossible: %s", strerror(errno));
                return;
            }
            sent += static_cast<size_t>(n);
        }
    }

    void pose_callback(const orthoalign_interfaces::msg::Pose6D::SharedPtr msg) {
        std::stringstream ss;
        ss << "MOVE "
           << (msg->surge * 1000.0) << " " << (msg->sway * 1000.0) << " " << (msg->heave * 1000.0) << " "
           << (msg->roll * 180.0 / M_PI) << " " << (msg->pitch * 180.0 / M_PI) << " " << (msg->yaw * 180.0 / M_PI);
        RCLCPP_INFO(this->get_logger(), "Envoi: [%s]", ss.str().c_str());
        send_line(ss.str());
    }

    void raw_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() == 2) {
            std::stringstream ss;
            ss << "SRV " << (int)msg->data[0] << " " << msg->data[1];
            send_line(ss.str());
        }
    }

    void stop_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        send_line("STOP");
        res->success = true;
        res->message = "STOP envoyé";
    }

    void home_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        send_line("HOME");
        res->success = true;
        res->message = "HOME envoyé";
    }

    void read_loop() {
        char buffer[256];
        std::string partial_line;
        while (running_ && rclcpp::ok()) {
            if (serial_fd_ < 0) {
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }

            ssize_t n = read(serial_fd_, buffer, sizeof(buffer) - 1);
            if (n > 0) {
                buffer[n] = '\0';
                partial_line += buffer;

                size_t pos;
                while ((pos = partial_line.find('\n')) != std::string::npos) {
                    std::string line = partial_line.substr(0, pos);
                    partial_line.erase(0, pos + 1);
                    process_line(line);
                }
                // Garde-fou : une ligne aberrante ne doit pas grossir sans fin.
                if (partial_line.size() > 512) partial_line.clear();
            } else if (n < 0) {
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                      "Lecture série impossible: %s", strerror(errno));
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
            // n == 0 : timeout VTIME, rien reçu, on boucle.
        }
    }

    void process_line(std::string line) {
        // L'ESP32 termine ses lignes par "\r\n" (Serial.println) : on nettoie.
        line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
        size_t start = line.find_first_not_of(" \t");
        if (start == std::string::npos) return;
        line.erase(0, start);
        while (!line.empty() && std::isspace(static_cast<unsigned char>(line.back()))) line.pop_back();

        std::istringstream iss(line);
        std::string cmd;
        iss >> cmd;

        if (cmd == "POS") {
            double s, w, h, r, p, y;
            if (iss >> s >> w >> h >> r >> p >> y) {
                auto msg = orthoalign_interfaces::msg::Pose6D();
                msg.header.stamp = this->now();
                msg.surge = s / 1000.0;
                msg.sway = w / 1000.0;
                msg.heave = h / 1000.0;
                msg.roll = r * M_PI / 180.0;
                msg.pitch = p * M_PI / 180.0;
                msg.yaw = y * M_PI / 180.0;
                pose_pub_->publish(msg);
            }
        } else if (cmd == "READY") {
            RCLCPP_INFO(this->get_logger(), "ESP32 Hexapod READY");
        } else if (cmd == "ACK") {
            RCLCPP_DEBUG(this->get_logger(), "ESP32: %s", line.c_str());
        } else if (cmd == "ERR") {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "ESP32 error: %s", line.c_str());
        } else {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Ligne ESP32 non reconnue: '%s'", line.c_str());
        }
    }
};

int main(int argc, char** argv) {
    const char* legacy = std::getenv("ORTHO_LEGACY_HARDWARE");
    if (legacy == nullptr || std::string(legacy) != "1") {
        std::fprintf(stderr,
            "Ancien pont hexapod_bridge_cpp désactivé : seul le contrôleur "
            "orthoalign_live possède le port ESP32. Essai legacy explicite : "
            "ORTHO_LEGACY_HARDWARE=1.\n");
        return 0;
    }
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HexapodBridge>());
    rclcpp::shutdown();
    return 0;
}
