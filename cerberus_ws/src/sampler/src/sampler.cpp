#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "motor_generic/motor.hpp"


using std::placeholders::_1;
class Sampler : public rclcpp::Node
{
public:
    Sampler() : Node("sampler_node")
    {
        
    }

private:
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Sampler>());
  rclcpp::shutdown();
  return 0;
}