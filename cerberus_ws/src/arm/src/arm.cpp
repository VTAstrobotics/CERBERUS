#include <memory>
#include <vector>
#include <chrono>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "motor_generic/motor.hpp"

#define JOINT_NUM 5

using std::placeholders::_1;
class Arm : public rclcpp::Node
{
public:
    Arm() : Node("arm_node")
    {
        joint_pos_subscriber = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/cmd_joint_pos", 10, std::bind(&Arm::arm_control_callback, this, _1));
        control_timer = create_wall_timer(std::chrono::milliseconds(10), std::bind(&Arm::control_arm, this));
        
        motors.emplace_back();
        motors.back().emplace_back("base_motor", this);
        motors.emplace_back();
        motors.back().reserve(2);
        motors.back().emplace_back("shoulder_motor_1", this);
        motors.back().emplace_back("shoulder_motor_2", this);
        motors.emplace_back();
        motors.back().emplace_back("elbow_actuator", this);
        motors.emplace_back();
        motors.back().emplace_back("wrist_motor_roll", this);
        motors.emplace_back();
        motors.back().emplace_back("wrist_motor_pitch", this);   
    }

private:

    void arm_control_callback(std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.size() == JOINT_NUM) 
        {
            std::lock_guard<std::mutex> lock(command_mutex);

            commanded_positions = msg->data;
            message_active = true;
        }
    }

    void control_arm()
    {
        std::lock_guard<std::mutex> lock(command_mutex);
        if (message_active)
        {
            for (int i = 0; i < JOINT_NUM; i++)
            {
                for (motor_generic::Motor& motor : motors[i])
                {
                    motor.send_command(commanded_positions[i]);
                }
            }
        }
    }

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_pos_subscriber;
    std::vector<double> commanded_positions = std::vector<double>(JOINT_NUM, 0.0);  
    std::mutex command_mutex;  
    bool message_active{false};

    rclcpp::TimerBase::SharedPtr control_timer;
    std::vector<std::vector<motor_generic::Motor>> motors;

};