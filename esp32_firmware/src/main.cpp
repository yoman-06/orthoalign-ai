#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <orthoalign_interfaces/msg/pose6_d.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string>
#include <sstream>
#include <vector>
#include <thread>
#include <mutex>
#include <cmath>

using namespace std::chrono_literals;

class HexapodBridge : public rclcpp::Node {
public:
    HexapodBridge() : Node("hexapod_bridge_cpp") {
        // Paramètres
        this->declare_parameter("port", "/dev/ttyUSB0");
        this->declare_parameter("baud", 115200);
        std::string port = this->get_parameter("port").as_string();
        int baud = this->get_parameter("baud").as_int();

        // Ouvrir le port série
        open_serial(port, baud);

        // Publishers / Subscribers
        pose_sub_ = this->create_subscription<orthoalign_interfaces::msg::Pose6D>(
            "/ortho/pose_command", 10, std::bind(&HexapodBridge::pose_callback, this, std::placeholders::_1));
        
        raw_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/hexapod/servo_raw", 10, std::bind(&HexapodBridge::raw_callback, this, std::placeholders::_1));

        pose_pub_ = this->create_publisher<orthoalign_interfaces::msg::Pose6D>("/ortho/pose_state", 10);

        // Services
        stop_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/esp32/stop", std::bind(&HexapodBridge::stop_callback, this, std::placeholders::_1, std::placeholders::_2));
        home_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/esp32/home", std::bind(&HexapodBridge::home_callback, this, std::placeholders::_1, std::placeholders::_2));

        // Thread de lecture série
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

    void open_serial(const std::string& port, int baud) {
        serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_fd_ == -1) {
            RCLCPP_ERROR(this->get_logger(), "Impossible d'ouvrir le port série %s", port.c_str());
            return;
        }
        struct termios options;
        tcgetattr(serial_fd_, &options);
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);
        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        tcsetattr(serial_fd_, TCSANOW, &options);
    }

    void send_line(const std::string& line) {
        std::lock_guard<std::mutex> lock(serial_mutex_);
        if (serial_fd_ >= 0) {
            std::string cmd = line + "\n";
            write(serial_fd_, cmd.c_str(), cmd.length());
        }
    }

    void pose_callback(const orthoalign_interfaces::msg::Pose6D::SharedPtr msg) {
        // Conversion m -> mm, rad -> deg
        std::stringstream ss;
        ss << "MOVE " 
           << (msg->surge * 1000.0) << " " << (msg->sway * 1000.0) << " " << (msg->heave * 1000.0) << " "
           << (msg->roll * 180.0 / M_PI) << " " << (msg->pitch * 180.0 / M_PI) << " " << (msg->yaw * 180.0 / M_PI);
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
            if (serial_fd_ < 0) { std::this_thread::sleep_for(1s); continue; }
            int n = read(serial_fd_, buffer, sizeof(buffer) - 1);
            if (n > 0) {
                buffer[n] = '\0';
                partial_line += buffer;
                size_t pos;
                while ((pos = partial_line.find('\n')) != std::string::npos) {
                    std::string line = partial_line.substr(0, pos);
                    partial_line.erase(0, pos + 1);
                    process_line(line);
                }
            }
        }
    }

    void process_line(const std::string& line) {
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
        } else if (cmd == "ERR") {
            RCLCPP_ERROR(this->get_logger(), "ESP32 Error: %s", line.c_str());
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HexapodBridge>());
    rclcpp::shutdown();
    return 0;
}