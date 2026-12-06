#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <thread>


#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;

class Reader : public rclcpp:: Node
{
    public:
    using FJT = control_msgs::action::FollowJointTrajectory;
    using GoalHandleFJT = rclcpp_action::ClientGoalHandle<FJT>;
    Reader() : Node("reader")
    {
        manipulator_client = rclcpp_action::create_client<FJT>(
            this, "/terminal_control/follow_joint_trajectory"
        );
        
        RCLCPP_INFO(this->get_logger(), "Manipulator commander started.");
    }
    void read_terminal()
    {
    auto goal_arm = FJT::Goal();
      std::vector<double> angles (5); 
      bool grip;
      while (rclcpp::ok())
      {
        goal_arm.trajectory.joint_names = {"rotate_base_joint", "shoulder_joint", "elbow_joint","wrist_joint"};
        bool valid_array = true;
        std::cout << "Введите углы и состояние захвата (0 - открыт, 1 - закрыт)\n"<<std::flush;
        for (int i=0;i<5;i++)
        {
          if (!(std::cin>>angles[i]))
          {
            valid_array = false;
            break;
          }
        }
        if (valid_array && angles[4]!=1.0 && angles[4]!=0.0)
        {
          std::cout << "Состояние захвата должно быть 0 или 1.\n";
          valid_array = false;
        }
        if (!valid_array)
        {
          std::cout << "Ошибка при вводе";
          if (std::cin.eof())
          {
            rclcpp::shutdown();
            return;
          }
          std::cin.clear();
          std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
          continue;
        }
        send_goal(angles);
      }
      
    }

    private:
    

    void send_goal(const std::vector <double> &angles)
    {
        if (!manipulator_client ->wait_for_action_server(5s)) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available");
            return;                      
        }
        
        auto goal_arm = FJT::Goal();

        
        goal_arm.trajectory.joint_names = {"rotate_base_joint", "shoulder_joint", "elbow_joint","wrist_joint", "left_grip_joint", "right_grip_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint point;
        for (double i = 0; i<5;i++)
        {
          if (i!=4)
          {
            point.positions.push_back(angles[i]*3.14/180);
          }
          else if (angles[i] == 1)
          {
            point.positions.push_back(0.3);
            point.positions.push_back(-0.3);
          }
          else if (angles[i] == 0)
          {
            point.positions.push_back(0);
            point.positions.push_back(0);
          }
          
          
        }
        point.time_from_start = rclcpp::Duration::from_seconds(3.0);

        goal_arm.trajectory.points.push_back(point);
        auto options = rclcpp_action::Client<FJT>::SendGoalOptions();


    options.goal_response_callback =
      [this](const GoalHandleFJT::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal rejected");
        } else {
          RCLCPP_INFO(this->get_logger(), "Goal accepted");
        }
      };

    options.feedback_callback =
      [this](GoalHandleFJT::SharedPtr,
             const std::shared_ptr<const FJT::Feedback> feedback) {
        RCLCPP_INFO(this->get_logger(), "Feedback: %zu joints",
                    feedback->joint_names.size());
      };

    options.result_callback =
      [this](const GoalHandleFJT::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Done!");
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Goal aborted");
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Goal canceled");
            break;
          default:
            RCLCPP_ERROR(this->get_logger(), "Unknown result code");
            break;
        }
      };
      manipulator_client->async_send_goal(goal_arm, options);
      RCLCPP_INFO(this->get_logger(), "Goal sent.");
    }
    rclcpp_action::Client<FJT>::SharedPtr manipulator_client;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
  auto node = std::make_shared<Reader>();

  std::thread spin_thread([node]() { rclcpp::spin(node); });

  node->read_terminal();

  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return 0;
}