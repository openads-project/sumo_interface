#include "rclcpp/rclcpp.hpp"
#include <libsumo/libsumo.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <perception_msgs/msg/ego.hpp>
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <cmath>

class InterfaceNode : public rclcpp::Node
{
public:
  InterfaceNode() : Node("sumo_its_interface")
  {
    RCLCPP_INFO(this->get_logger(), "SUMO ITS interface node started");

    const std::string config = (get_package_share_directory("sumo_its_interface") + "/example/sumo.sumocfg");
    const std::vector<std::string> cmd = {"sumo", "-c", config, "--no-step-log"};

    auto result = libsumo::Simulation::start(cmd);
    if (result.first != 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start SUMO: %s", result.second.c_str());
    }

    publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>("objects", 10);

    double freq = this->declare_parameter("publish_frequency", 10.0);
    if (freq <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "publish_frequency must be > 0. Using 10.");
      freq = 10.0;
    }
    using namespace std::chrono;
    timer_ = this->create_wall_timer(duration<double>(1.0 / freq), [this]() {
      libsumo::Simulation::step();

      perception_msgs::msg::ObjectList list;
      list.header.stamp = this->now();
      list.header.frame_id = "map";

      auto vehicles = libsumo::Vehicle::getIDList();
      for (const auto &id : vehicles) {
        perception_msgs::msg::Object obj;
        perception_msgs::object_access::initializeState(obj, perception_msgs::msg::EGO::MODEL_ID);
        obj.id = std::hash<std::string>{}(id);
        obj.existence_probability = 1.0;

        auto pos = libsumo::Vehicle::getPosition(id);
        auto speed = libsumo::Vehicle::getSpeed(id);
        auto angle_deg = libsumo::Vehicle::getAngle(id);
        double angle_rad = angle_deg * M_PI / 180.0;

        perception_msgs::object_access::setX(obj, pos.x);
        perception_msgs::object_access::setY(obj, pos.y);
        perception_msgs::object_access::setYaw(obj, angle_rad);
        perception_msgs::object_access::setVelLon(obj, speed);

        list.objects.push_back(obj);
      }

      publisher_->publish(list);
    });
  }

  ~InterfaceNode()
  {
    libsumo::Simulation::close();
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InterfaceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
