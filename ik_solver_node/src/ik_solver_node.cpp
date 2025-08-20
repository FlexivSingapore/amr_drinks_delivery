#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <yaml-cpp/yaml.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <custom_interfaces/srv/ik_solution.hpp>  
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


#include <fstream>
#include <streambuf>
#include <string>
#include <vector>
#include <memory>

using IKSolution = custom_interfaces::srv::IKSolution;

class IkSolverNode : public rclcpp::Node
{
public:
  IkSolverNode()
  : Node("ik_solver_node")
  {
    // Load URDF and SRDF files
    std::string urdf_xml = loadFileToString("/home/flexiv_intern/flexiv_ros2_ws/src/flexiv_ros2/ik_solver_node/rizon.urdf");
    std::string srdf_xml = loadFileToString("/home/flexiv_intern/flexiv_ros2_ws/src/flexiv_ros2/ik_solver_node/rizon.srdf");

    // Declare robot description parameters
    this->declare_parameter("robot_description", urdf_xml);
    this->declare_parameter("robot_description_semantic", srdf_xml);
    this->set_parameter(rclcpp::Parameter("robot_description", urdf_xml));
    this->set_parameter(rclcpp::Parameter("robot_description_semantic", srdf_xml));

    // Load kinematics yaml params
    YAML::Node kinematics_yaml = YAML::LoadFile("/home/flexiv_intern/flexiv_ros2_ws/src/flexiv_ros2/ik_solver_node/kinematics.yaml");
    setParametersFromYaml(kinematics_yaml, this);

    // Do NOT create robot_model_loader_ here
    // It will be created later in init()
  }

  void init()
  {
    // Now it's safe to call shared_from_this()
    auto node_ptr = this->IkSolverNode::shared_from_this();

    robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
      node_ptr,
      robot_model_loader::RobotModelLoader::Options("robot_description")
    );
    kinematic_model_ = robot_model_loader_->getModel();

    if (!kinematic_model_)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to load robot model");
      throw std::runtime_error("Failed to load robot model");
    }

    kinematic_state_ = std::make_unique<moveit::core::RobotState>(kinematic_model_);
    kinematic_state_->setToDefaultValues();

    joint_model_group_ = kinematic_model_->getJointModelGroup("Joint_Group");
    if (!joint_model_group_)
    {
      RCLCPP_ERROR(this->get_logger(), "Joint group 'Joint_Group' not found");
      throw std::runtime_error("Joint group 'Joint_Group' not found");
    }
    RCLCPP_INFO(this->get_logger(),
                "Joint group '%s' has %u joints",
                joint_model_group_->getName().c_str(),
                joint_model_group_->getVariableCount());

    // Create the service
    ik_service_ = this->create_service<IKSolution>(
      "ik_solver",
      std::bind(&IkSolverNode::handle_ik_request, this, std::placeholders::_1, std::placeholders::_2)
    );

    joint_pose_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "current_joint_pose", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
      {
        if (msg->data.size() != 7) {  
          RCLCPP_WARN(this->get_logger(), "Received joint pose with invalid size: %zu", msg->data.size());
          return;
        }

        std::lock_guard<std::mutex> lock(joint_pose_mutex_);
        current_joint_positions_ = msg->data;
        // RCLCPP_INFO(this->get_logger(), "Received joint pose update.");
      }
    );

    RCLCPP_INFO(this->get_logger(), "IK Solver service 'ik_solver' ready.");
  }

private:
  rclcpp::Service<IKSolution>::SharedPtr ik_service_;
  std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
  moveit::core::RobotModelPtr kinematic_model_;
  std::unique_ptr<moveit::core::RobotState> kinematic_state_;
  const moveit::core::JointModelGroup* joint_model_group_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_pose_sub_;
  std::vector<double> current_joint_positions_;
  std::mutex joint_pose_mutex_;

  std::string loadFileToString(const std::string &file_path)
  {
    std::ifstream file(file_path);
    if (!file)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", file_path.c_str());
      throw std::runtime_error("Failed to open file: " + file_path);
    }
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  }

  void setParametersFromYaml(const YAML::Node & node, rclcpp::Node* node_ptr, const std::string & prefix = "")
  {
    for (auto it = node.begin(); it != node.end(); ++it)
    {
      std::string key = it->first.as<std::string>();
      YAML::Node value = it->second;
      std::string full_key = prefix.empty() ? key : prefix + "." + key;

      if (value.IsScalar())
      {
        std::string val = value.as<std::string>();
        node_ptr->declare_parameter(full_key, val);
        node_ptr->set_parameter(rclcpp::Parameter(full_key, val));
      }
      else if (value.IsSequence())
      {
        std::vector<std::string> vec;
        for (const auto & item : value)
          vec.push_back(item.as<std::string>());
        node_ptr->declare_parameter(full_key, vec);
        node_ptr->set_parameter(rclcpp::Parameter(full_key, vec));
      }
      else if (value.IsMap())
      {
        setParametersFromYaml(value, node_ptr, full_key);
      }
    }
  }

  void handle_ik_request(
    const std::shared_ptr<IKSolution::Request> request,
    std::shared_ptr<IKSolution::Response> response)
  {
    const auto & desired_pose_msg = request->target_pose;

    std::vector<double> joints_copy;
    {
      std::lock_guard<std::mutex> lock(joint_pose_mutex_);
      joints_copy = current_joint_positions_;
    }

    //RCLCPP_INFO(this->get_logger(), "handle_ik_request: received seed size = %zu", joints_copy.size());
    if (joints_copy.size() != joint_model_group_->getVariableCount()) {
      response->success = false;
      response->message = "Seed joint positions size mismatch.";
      RCLCPP_WARN(this->get_logger(), "Invalid joint seed size.");
      return;
    }

    kinematic_state_->setJointGroupPositions(joint_model_group_, joints_copy);

    std::vector<double> consistency_limits(joint_model_group_->getVariableCount(), 0.1);  

    bool found_ik = kinematic_state_->setFromIK(
        joint_model_group_,
        desired_pose_msg,
        "flange",
        0.1
    );

    if (found_ik)
    {
      std::vector<double> joint_values;
      kinematic_state_->copyJointGroupPositions(joint_model_group_, joint_values);

      response->joint_values = joint_values;
      response->success = true;
      response->message = "IK solution found.";
    }
    else
    {
      response->success = false;
      response->message = "Failed to find IK solution.";
      RCLCPP_WARN(this->get_logger(), "Did not find IK solution.");
    }
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IkSolverNode>();
  node->init();  // call this after construction
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}


