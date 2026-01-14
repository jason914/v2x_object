#include <chrono>
#include <string>
#include <iostream>
#include <thread>
#include <array>
#include <cmath>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "autoware_perception_msgs/msg/object_classification.hpp"
#include "autoware_perception_msgs/msg/tracked_object.hpp"
#include "autoware_perception_msgs/msg/tracked_objects.hpp"
#include "autoware_perception_msgs/msg/shape.hpp"
#include <nlohmann/json.hpp>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>

using json = nlohmann::json;
using namespace std::chrono_literals;
std::shared_ptr<rclcpp::Node> node;
rclcpp::Publisher<autoware_perception_msgs::msg::TrackedObjects>::SharedPtr aw_obj_pub;
std::string frame_id_target_ = "map";

void set_orientation_from_yaw(double yaw, double& qx, double& qy, double& qz, double& qw) {
    qx = 0.0;
    qy = 0.0;
    qz = std::sin(yaw * 0.5);
    qw = std::cos(yaw * 0.5);
}

uint8_t classid_convert(uint idx) {
    // map your source IDs into autoware_perception_msgs labels
    static const std::unordered_map<uint, uint8_t> id_map = {
        {0, autoware_perception_msgs::msg::ObjectClassification::UNKNOWN},
        {1, autoware_perception_msgs::msg::ObjectClassification::CAR},
        {2, autoware_perception_msgs::msg::ObjectClassification::TRUCK},
        {3, autoware_perception_msgs::msg::ObjectClassification::BUS},
        {4, autoware_perception_msgs::msg::ObjectClassification::TRAILER},
        {5, autoware_perception_msgs::msg::ObjectClassification::MOTORCYCLE},
        {6, autoware_perception_msgs::msg::ObjectClassification::BICYCLE},
        {7, autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN},
    };

    auto it = id_map.find(idx);
    return it != id_map.end() ? it->second : autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
}

void udp_server(rclcpp::Node::SharedPtr node_ptr, rclcpp::Publisher<autoware_perception_msgs::msg::TrackedObjects>::SharedPtr pub, const std::string& ip, int port) {
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        RCLCPP_ERROR(node_ptr->get_logger(), "Failed to create socket");
        return;
    }

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    server_addr.sin_addr.s_addr = inet_addr(ip.c_str());
    if (bind(sockfd, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
        RCLCPP_ERROR(node_ptr->get_logger(), "Bind failed");
        close(sockfd);
        return;
    } 
	
    RCLCPP_INFO(node_ptr->get_logger(), "UDP server listening on %s:%d", ip.c_str(), port);
    char buffer[1024];
    struct sockaddr_in client_addr;
    socklen_t client_len = sizeof(client_addr);
    while (rclcpp::ok()) {
        ssize_t len = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (struct sockaddr*)&client_addr, &client_len);
        if (len > 0) {
            buffer[len] = '\0';
            std::cout << "OBU_Info(Get from JSON): " << buffer << std::endl;
            try {
                json j = json::parse(buffer);
                if (j.contains("Radar_Info")) {
                    auto radar = j["Radar_Info"];
                    int class_id_val = radar["class_id"];
                    uint class_id = static_cast<uint>(class_id_val);
                    double cx = radar["center_point_x"];
                    double cy = radar["center_point_y"];
                    double cz = radar["center_point_z"];
                    uint32_t track_id = static_cast<uint32_t>(radar["track_id"]);
                    double speed = radar["speed"];
                    double bearing = radar.value("bearing", 0.0);  // Use bearing for yaw if available, default 0
                        
                    // Create message
                    autoware_perception_msgs::msg::TrackedObjects out;
                    out.header.stamp = node_ptr->get_clock()->now();
                    out.header.frame_id = frame_id_target_;
                    autoware_perception_msgs::msg::TrackedObject o;
          
                    // UUID from track_id
                    std::array<uint8_t, 16> uuid_list = {0};
                    uuid_list[0] = static_cast<uint8_t>(track_id);
                    uuid_list[1] = static_cast<uint8_t>(track_id >> 8);
                    uuid_list[2] = static_cast<uint8_t>(track_id >> 16);
                    uuid_list[3] = static_cast<uint8_t>(track_id >> 24);
                    o.object_id.uuid = uuid_list;
                    o.existence_probability = 1.0;

                    // Classification
                    autoware_perception_msgs::msg::ObjectClassification cls;
                    cls.label = classid_convert(class_id);
                    cls.probability = 1.0f;
                    o.classification.push_back(cls);

                    // Kinematics pose
                    o.kinematics.pose_with_covariance.pose.position.x = cx;
                    o.kinematics.pose_with_covariance.pose.position.y = cy;
                    o.kinematics.pose_with_covariance.pose.position.z = cz;
          
                    // Orientation from bearing (in degrees to radians)
                    double yaw = bearing * 3.141592653589793 / 180.0;
                    set_orientation_from_yaw(yaw, 
                                             o.kinematics.pose_with_covariance.pose.orientation.x, 
                                             o.kinematics.pose_with_covariance.pose.orientation.y, 
                    	                     o.kinematics.pose_with_covariance.pose.orientation.z, 
                                             o.kinematics.pose_with_covariance.pose.orientation.w);

                    // Twist
                    o.kinematics.twist_with_covariance.twist.linear.x = speed; //unit m/s
                    o.kinematics.twist_with_covariance.twist.angular.z = 0.0;
                    o.kinematics.orientation_availability = autoware_perception_msgs::msg::TrackedObjectKinematics::SIGN_UNKNOWN;
                    o.kinematics.is_stationary = false;

                    // Shape                    
                    o.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
                    switch (cls.label) {                    
                        case autoware_perception_msgs::msg::ObjectClassification::CAR:
                            o.shape.dimensions.x = 4.5;
                            o.shape.dimensions.y = 1.8;
                            o.shape.dimensions.z = 1.6;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::TRUCK:
                            o.shape.dimensions.x = 12.0;
                            o.shape.dimensions.y = 2.5;
                            o.shape.dimensions.z = 3.5;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::BUS:
                            o.shape.dimensions.x = 11.0;
                            o.shape.dimensions.y = 2.5;
                            o.shape.dimensions.z = 3.2;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::TRAILER:
                            o.shape.dimensions.x = 14.0;
                            o.shape.dimensions.y = 2.6;
                            o.shape.dimensions.z = 4.0;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::MOTORCYCLE:
                            o.shape.dimensions.x = 2.0;
                            o.shape.dimensions.y = 0.8;
                            o.shape.dimensions.z = 1.4;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::BICYCLE:
                            o.shape.dimensions.x = 1.8;
                            o.shape.dimensions.y = 0.6;
                            o.shape.dimensions.z = 1.5;
                        break;

                        case autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN:
                            o.shape.dimensions.x = 0.6;
                            o.shape.dimensions.y = 0.6;
                            o.shape.dimensions.z = 1.7;
                        break;

                        default:
                            // UNKNOWN
                            o.shape.dimensions.x = 1.0;
                            o.shape.dimensions.y = 1.0;
                            o.shape.dimensions.z = 1.0;
                        break;
                    }				
                    out.objects.push_back(o);
                
                    pub->publish(out);
                }
            } catch (const std::exception& e) {
                RCLCPP_WARN(node_ptr->get_logger(), "JSON parse error: %s", e.what());
            }
        }
    }
    close(sockfd); 
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("v2x_object");
    std::string ip_address;
    node->declare_parameter<std::string>("ip_address", "192.168.1.101");
    node->get_parameter("ip_address", ip_address);

    int port;
    node->declare_parameter<int>("port", 8767);
    node->get_parameter("port", port);	
 
    aw_obj_pub = node->create_publisher<autoware_perception_msgs::msg::TrackedObjects>(
                             "/perception/object_recognition/tracking/radar/far_objects", 10);
    std::thread udp_thread(udp_server, node, aw_obj_pub, ip_address, port);
    rclcpp::spin(node);
    udp_thread.join();
    rclcpp::shutdown();
    return 0;
}
