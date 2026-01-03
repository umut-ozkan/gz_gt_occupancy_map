#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <gz/msgs/occupancy_grid.pb.h>
#include <gz/transport/Node.hh>

class GzOccupancyGridBridge final : public rclcpp::Node
{
  public: GzOccupancyGridBridge()
  : rclcpp::Node("gz_occupancy_grid_bridge")
  {
    this->declare_parameter<std::string>("input_topic", "/map_gz");
    this->declare_parameter<std::string>("output_topic", "/map");
    this->declare_parameter<std::string>("frame_id", "map");
    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    fallback_frame_id_ = this->get_parameter("frame_id").as_string();

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_topic_, qos);

    const bool subscribed = gz_node_.Subscribe<gz::msgs::OccupancyGrid>(
      input_topic_, [this](const gz::msgs::OccupancyGrid &msg)
      {
        this->OnGzMap(msg);
      });
    if (!subscribed)
    {
      RCLCPP_ERROR(get_logger(), "Failed to subscribe to GZ topic: %s",
        input_topic_.c_str());
    }
    else
    {
      RCLCPP_INFO(get_logger(), "Bridging GZ %s -> ROS %s",
        input_topic_.c_str(), output_topic_.c_str());
    }
  }

  private: void OnGzMap(const gz::msgs::OccupancyGrid &msg)
  {
    nav_msgs::msg::OccupancyGrid out;

    const auto &header = msg.header();
    out.header.stamp = rclcpp::Time(header.stamp().sec(), header.stamp().nsec());
    out.header.frame_id = ExtractFrameId(header);

    const auto &info = msg.info();
    out.info.map_load_time = rclcpp::Time(
      info.map_load_time().sec(), info.map_load_time().nsec());
    out.info.resolution = info.resolution();
    out.info.width = info.width();
    out.info.height = info.height();

    const auto &origin = info.origin();
    out.info.origin.position.x = origin.position().x();
    out.info.origin.position.y = origin.position().y();
    out.info.origin.position.z = origin.position().z();
    out.info.origin.orientation.x = origin.orientation().x();
    out.info.origin.orientation.y = origin.orientation().y();
    out.info.origin.orientation.z = origin.orientation().z();
    out.info.origin.orientation.w = origin.orientation().w();

    const std::string &data = msg.data();
    out.data.resize(data.size());
    for (size_t i = 0; i < data.size(); ++i)
    {
      const auto byte = static_cast<uint8_t>(data[i]);
      out.data[i] = static_cast<int8_t>(byte);
    }

    const size_t expected =
      static_cast<size_t>(out.info.width) * static_cast<size_t>(out.info.height);
    if (expected != out.data.size())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "OccupancyGrid data size mismatch: expected %zu, got %zu",
        expected, out.data.size());
    }

    pub_->publish(out);
  }

  private: std::string ExtractFrameId(const gz::msgs::Header &header) const
  {
    for (int i = 0; i < header.data_size(); ++i)
    {
      const auto &map = header.data(i);
      if (map.key() == "frame_id" && map.value_size() > 0)
        return map.value(0);
    }

    return fallback_frame_id_;
  }

  private: gz::transport::Node gz_node_;
  private: rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
  private: std::string input_topic_;
  private: std::string output_topic_;
  private: std::string fallback_frame_id_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GzOccupancyGridBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
