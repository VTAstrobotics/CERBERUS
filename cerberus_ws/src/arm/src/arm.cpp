#include <memory>
#include <vector>
#include <chrono>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "motor_messages/msg/command.hpp"
#include "motor_generic/motor.hpp"

#define JOINT_NUM 5

using std::placeholders::_1;
class Arm : public rclcpp::Node
{
public:
    Arm() : Node("arm_node")
    {
        motors.emplace_back();
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("base_motor", this)
        );

        motors.emplace_back();
        motors.back().reserve(2);
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("shoulder_motor_1", this)
        );
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("shoulder_motor_2", this)
        );

        motors.emplace_back();
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("elbow_actuator", this)
        );

        motors.emplace_back();
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("wrist_motor_roll", this)
        );
        motors.emplace_back();
        motors.back().emplace_back(
            std::make_unique<motor_generic::motor>("wrist_motor_pitch", this)
        );

        commanded_positions = get_current_positions();

        joint_pos_subscriber = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/cmd_joint_pos", 10, std::bind(&Arm::arm_control_callback, this, _1));
        joint_feedback_publisher = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/current_joint_pos", 10);
        control_timer = create_wall_timer(std::chrono::milliseconds(10), std::bind(&Arm::control_arm, this));        
    }

private:

    void arm_control_callback(std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.size() == JOINT_NUM) 
        {
            this->command_mutex.lock();
            commanded_positions = msg->data;
            this->command_mutex.unlock();
        }
    }

    void control_arm()
    {
        std::vector<double> positions;
        this->command_mutex.lock();
        positions = commanded_positions;
        this->command_mutex.unlock();

        for (int i = 0; i < JOINT_NUM; i++)
        {
            for (std::unique_ptr<motor_generic::motor>& motor : motors[i])
            {
                motor_messages::msg::Command command;
                command.position.data = positions[i];
                motor->send_command(command);
            }
        }

        std::vector<double> current_positions = get_current_positions();

        std_msgs::msg::Float64MultiArray msg;
        msg.data = current_positions;
        joint_feedback_publisher->publish(msg);
    }

    std::vector<double> get_current_positions()
    {
        std::vector<double> positions(JOINT_NUM, 0.0);

        for (int i = 0; i < JOINT_NUM; i++)
        {
            positions[i] = motors[i][0]->get_motor_state().position.data;
        }

        return positions;
    }

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_pos_subscriber;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_feedback_publisher;
    std::vector<double> commanded_positions = std::vector<double>(JOINT_NUM, 0.0);  
    std::mutex command_mutex;  

    rclcpp::TimerBase::SharedPtr control_timer;
    std::vector<std::vector<std::unique_ptr<motor_generic::motor>>> motors;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Arm>());
  rclcpp::shutdown();
  return 0;
}