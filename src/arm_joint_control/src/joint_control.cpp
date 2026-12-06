#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/configs/Configuration.hpp>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>

#include <boost/asio.hpp>

#include <chrono>
#include <thread>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

using namespace ctre::phoenix6;
using namespace std::chrono_literals;

typedef struct __attribute__((packed)) {
    uint8_t invalid;
    uint8_t header;
    int8_t stepper1;
    int8_t stepper2;
    int8_t stepper3;
} arm_command_packet_t;



class ArmJointControl : public rclcpp::Node
{
  public:
    ArmJointControl()
    : Node("arm_joint_control")
    {
      timer_ = this->create_wall_timer(
      5ms, std::bind(&ArmJointControl::timer_callback, this));
      joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "arm_joy", 10, std::bind(&ArmJointControl::joy_callback, this, std::placeholders::_1));

      elbow_follower_.SetControl(ctre::phoenix6::controls::Follower(elbow_.GetDeviceID(), true));
      serial_port_.open("/dev/ttyUSB0");

      serial_port_.set_option(
        boost::asio::serial_port_base::baud_rate(115200));

      serial_port_.set_option(
        boost::asio::serial_port_base::character_size(8));

      serial_port_.set_option(
        boost::asio::serial_port_base::parity(
          boost::asio::serial_port_base::parity::none));

      serial_port_.set_option(
        boost::asio::serial_port_base::stop_bits(
          boost::asio::serial_port_base::stop_bits::one));

      serial_port_.set_option(
        boost::asio::serial_port_base::flow_control(
          boost::asio::serial_port_base::flow_control::none));


      serial_packet_ = {
        .invalid = 0xFF,
        .header = 0x00,
        .stepper1 = 0,
        .stepper2 = 0,
        .stepper3 = 0,
        };
    }
    ~ArmJointControl()
    {
      if (serial_port_.is_open()) {
        serial_port_.close();
      }
    }

  private:
    void timer_callback()
    {
      ctre::phoenix::unmanaged::FeedEnable(10);
      
      shoulder_.SetControl(controls::DutyCycleOut{motor_speed[0]});
      elbow_.SetControl(controls::DutyCycleOut{motor_speed[1] / 10.0});

      serial_packet_.stepper2 = motor_speed[2];
      serial_packet_.stepper3 = motor_speed[3];
      serial_packet_.stepper1 = motor_speed[4];
      
      try {
        boost::asio::write(
        serial_port_,
        boost::asio::buffer(&serial_packet_, sizeof(serial_packet_)));
      } catch (const boost::system::system_error& e) {
        RCLCPP_ERROR(this->get_logger(), "Serial write failed: %s", e.what());
      }

      if (claw_actuator == 1) {
        claw_.SetControl(controls::DutyCycleOut{0.5});
      } else if (claw_actuator == 2) {
        claw_.SetControl(controls::DutyCycleOut{-0.5});
      } else {
        claw_.SetControl(controls::DutyCycleOut{0.0});
      }
	//   motor_.SetControl(controls::DutyCycleOut{0.5});
    }
    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
      if (msg->buttons[6] == 1) {
        motor_index = 0;
      } else if (msg->buttons[7] == 1) {
        motor_index = 1;
      } else if (msg->buttons[8] == 1) {
        motor_index = 2;
      } else if (msg->buttons[9] == 1) {
        motor_index = 3;
      } else if (msg->buttons[10] == 1) {
        motor_index = 4;
      }

      motor_speed[motor_index] = static_cast<int8_t>(msg->axes[1] * -4.0f); // Scale to -100 to 100

      if (msg->buttons[0] == 1) {
        claw_actuator = 1;
      } else if (msg->buttons[1] == 1) {
        claw_actuator = 2;
      } else {
        claw_actuator = 0;
      }

      // shoulder_.SetControl(controls::DutyCycleOut{msg->axes[1] * -1});
    }
    hardware::TalonFXS shoulder_{20, "*"};
    hardware::TalonFX elbow_{21, "*"};
    hardware::TalonFX elbow_follower_{22, "*"};
    hardware::TalonFXS claw_{23, "*"};
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    // (linear) Shoudler, elbow, wrist, (angular) forearm, wrist
    int8_t motor_speed[5] = {0, 0, 0, 0, 0}; // Speeds for motors along the arm, initialized to 0
    uint8_t claw_actuator = 0; // Active(1)/Inactive(0) for claw actuator, initialized to inactive
    uint8_t motor_index = 0;
    boost::asio::io_context io_context_;
    boost::asio::serial_port serial_port_{io_context_};
    arm_command_packet_t serial_packet_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmJointControl>());
  rclcpp::shutdown();
  return 0;
}