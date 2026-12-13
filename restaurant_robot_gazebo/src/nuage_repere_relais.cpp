// Correction du repere des nuages de points des cameras de profondeur simulees (Gazebo Harmonic).
//
//     /<camera>/points_gz (frame_id = <camera>_optical_frame)  ->  /<camera>/points (frame_id = <camera>_link)
//
// Pourquoi : le capteur rgbd_camera de Gazebo n'a qu'un repere pour tous ses messages (gz_frame_id).
// Il est regle sur le repere OPTIQUE (Z devant), correct pour l'image de profondeur et camera_info.
// Or Gazebo calcule le nuage "points" en convention robot (X devant, Y gauche, Z haut) : tel quel, il
// apparaitrait tourne dans RViz et dans les costmaps Nav2. Seul header.frame_id est change ; les points
// ne sont pas modifies (verifie : sol a z = 0,00 et mur est a x = 4,0 m une fois transformes dans odom).
//
// En C++ (et non Python) : un nuage 320x240 pese ~2,4 Mo ; rclpy ne suit pas 2 cameras a 10 Hz.
// Parametre : cameras (liste de noms), par defaut ["camera_front", "camera_down"].

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using sensor_msgs::msg::PointCloud2;

class NuageRepereRelais : public rclcpp::Node
{
public:
  NuageRepereRelais()
  : Node("nuage_repere_relais", rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("use_sim_time", true)}))
  {
    const auto cameras = declare_parameter<std::vector<std::string>>(
      "cameras", {"camera_front", "camera_down"});
    // Publication fiable, profondeur 2 : compatible RViz (Reliable) et Nav2 (Best Effort), sans accumulation
    const auto qos_pub = rclcpp::QoS(2).reliable();
    for (const auto & cam : cameras) {
      auto pub = create_publisher<PointCloud2>("/" + cam + "/points", qos_pub);
      const std::string frame = cam + "_link";
      subs_.push_back(create_subscription<PointCloud2>(
        "/" + cam + "/points_gz", rclcpp::SensorDataQoS(),
        [pub, frame](PointCloud2::UniquePtr msg) {
          msg->header.frame_id = frame;
          pub->publish(std::move(msg));
        }));
      pubs_.push_back(pub);
      RCLCPP_INFO(get_logger(), "/%s/points_gz -> /%s/points (frame_id %s)",
        cam.c_str(), cam.c_str(), frame.c_str());
    }
  }

private:
  std::vector<rclcpp::Publisher<PointCloud2>::SharedPtr> pubs_;
  std::vector<rclcpp::Subscription<PointCloud2>::SharedPtr> subs_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NuageRepereRelais>());
  rclcpp::shutdown();
  return 0;
}
