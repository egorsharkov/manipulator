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

class Controller : public rclcpp :: Node
{
    public:
    using FJT = control_msgs::action::FollowJointTrajectory;
    using ServerGoalHandleFJT = rclcpp_action::ServerGoalHandle<FJT>;
    using GoalHandleFJT = rclcpp_action::ClientGoalHandle<FJT>;

    Controller() : Node("controller")
    {
    arm_client = rclcpp_action::create_client<FJT>(
        this, "/arm_controller/follow_joint_trajectory"
    );
    grip_client = rclcpp_action::create_client<FJT>(
        this, "/gripper_controller/follow_joint_trajectory"
    );
    terminal_server = rclcpp_action::create_server<FJT>(
      this, "/terminal_control/follow_joint_trajectory",
      std::bind(&Controller::handle_goal, this, std::placeholders::_1,
                  std::placeholders::_2),
      std::bind(&Controller::handle_cancel, this, std::placeholders::_1),
        std::bind(&Controller::handle_accepted, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Manipulator commander started.");
    }
private:

    rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &uuid,
      std::shared_ptr<const FJT::Goal> goal) {
    (void)uuid;
    if (goal->trajectory.points.empty()) {
      RCLCPP_WARN(this->get_logger(), "Empty trajectory rejected.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<ServerGoalHandleFJT> goal_handle) {
    (void)goal_handle;
    RCLCPP_INFO(this->get_logger(), "Cancel requested.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(
      const std::shared_ptr<ServerGoalHandleFJT> goal_handle) {
    std::thread([this, goal_handle]() { execute(goal_handle); }).detach();
  }




  void execute(const std::shared_ptr<ServerGoalHandleFJT> goal_handle) {
    const auto &point = goal_handle->get_goal()->trajectory.points.front();
    auto result = std::make_shared<FJT::Result>();

    if (point.positions.size() < 6) {
      RCLCPP_ERROR(this->get_logger(), "Expected 6 joint positions, got %zu",
                   point.positions.size());
      goal_handle->abort(result);
      return;
    }

    std::vector<double> angles_arm = {
        point.positions[0], point.positions[1],
        point.positions[2], point.positions[3]};
    std::vector<double> angles_grip = {
        point.positions[4], point.positions[5]};

    send_goal(angles_arm, angles_grip);

    std::this_thread::sleep_for(4s);
    goal_handle->succeed(result);
  }


  void send_goal(const std::vector <double> &angles_arm , const std::vector <double> &angles_grip)
    {
        if (!arm_client ->wait_for_action_server(5s)) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available");
            return;                      
        }
        
        auto goal_arm = FJT::Goal();
        auto goal_grip = FJT::Goal();

        
        goal_arm.trajectory.joint_names = {"rotate_base_joint", "shoulder_joint", "elbow_joint","wrist_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint point_arm;
        for (double angle : angles_arm)
        {
          point_arm.positions.push_back(angle);
        }
        point_arm.time_from_start = rclcpp::Duration::from_seconds(3.0);
        goal_arm.trajectory.points.push_back(point_arm);
        auto options_arm = rclcpp_action::Client<FJT>::SendGoalOptions();
        


        goal_grip.trajectory.joint_names = {"left_grip_joint", "right_grip_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint point_grip;
        for (double angle : angles_grip) 
        {
          point_grip.positions.push_back(angle);
        }
        point_grip.time_from_start = rclcpp::Duration::from_seconds(4.0);
        goal_grip.trajectory.points.push_back(point_grip);
        auto options_grip = rclcpp_action::Client<FJT>::SendGoalOptions();


    options_arm.goal_response_callback =
      [this](const GoalHandleFJT::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal rejected");
        } else {
          RCLCPP_INFO(this->get_logger(), "Goal accepted");
        }
      };


    options_arm.result_callback =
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
      arm_client->async_send_goal(goal_arm, options_arm);
      RCLCPP_INFO(this->get_logger(), "Goal sent.");




      options_grip.goal_response_callback =
      [this](const GoalHandleFJT::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal rejected");
        } else {
          RCLCPP_INFO(this->get_logger(), "Goal accepted");
        }
      };

    options_grip.feedback_callback =
      [this](GoalHandleFJT::SharedPtr,
             const std::shared_ptr<const FJT::Feedback> feedback) {
        RCLCPP_INFO(this->get_logger(), "Feedback: %zu joints",
                    feedback->joint_names.size());
      };

    options_grip.result_callback =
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
      grip_client->async_send_goal(goal_grip, options_grip);
      RCLCPP_INFO(this->get_logger(), "Goal sent.");



    }
    rclcpp_action::Client<FJT>::SharedPtr arm_client, grip_client;
    rclcpp_action::Server<FJT>::SharedPtr terminal_server;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Controller>();
    rclcpp::spin(node);
    return 0;
}




