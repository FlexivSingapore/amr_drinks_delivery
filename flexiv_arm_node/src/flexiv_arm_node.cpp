#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <array>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "custom_interfaces/srv/get_tcp_pose.hpp"
#include "custom_interfaces/srv/send_tcp_target.hpp"
#include "custom_interfaces/srv/move_to_slot.hpp"
#include "custom_interfaces/srv/pick_direction.hpp"

#include "flexiv/rdk/data.hpp"
#include "flexiv/rdk/robot.hpp"
#include "flexiv/rdk/utility.hpp"
#include "flexiv/rdk/scheduler.hpp"


using namespace std::chrono_literals;

class FlexivArmNode : public rclcpp::Node
{
public:
    FlexivArmNode()
    : Node("flexiv_arm_node")
    {
        // Initialize robot (member variable)
        robot_ = std::make_unique<flexiv::rdk::Robot>("Rizon4-062268");

        robot_->Enable();
        while (!robot_->operational()) {
            RCLCPP_INFO(this->get_logger(), "Waiting for robot to become operational...");
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }

        RCLCPP_INFO(this->get_logger(), "Robot is now operational");

        //timer_ = this->create_wall_timer(500ms, std::bind(&FlexivArmNode::timer_callback, this));

        pose_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "desired_arm_pose", 10,
            std::bind(&FlexivArmNode::pose_sub_callback, this, std::placeholders::_1));

        should_stream_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "stream_new_joints_enable", 10,
            std::bind(&FlexivArmNode::stream_control_callback, this, std::placeholders::_1)
        );

        stream_joint_pose_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "stream_current_joints_enable", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg)
            {
                should_stream_joint_pose_ = msg->data;
                RCLCPP_INFO(this->get_logger(), "TCP pose streaming %s",
                            should_stream_joint_pose_ ? "enabled" : "disabled");
            }
        );

        robot_busy_pub_ = this->create_publisher<std_msgs::msg::Bool>("robot_busy", 10);
        current_joint_pose_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("current_joint_pose", 10);
        scheduler_ready_pub_ = this->create_publisher<std_msgs::msg::Bool>("scheduler_ready", 10);
        
        joint_pose_timer_ = this->create_wall_timer(
            100ms,  
            [this]()
            {
                if (!should_stream_joint_pose_) return;

                const std::vector<double>& joint_positions = robot_->states().q;


                std::ostringstream rad_ss;
                rad_ss << "Current joint positions (rad): [";
                for (size_t i = 0; i < joint_positions.size(); ++i) {
                    rad_ss << joint_positions[i];
                    if (i < joint_positions.size() - 1) rad_ss << ", ";
                }
                rad_ss << "]";
                //RCLCPP_INFO(this->get_logger(), "%s", rad_ss.str().c_str());

                if (joint_positions.size() != flexiv::rdk::kSerialJointDoF) {
                    RCLCPP_ERROR(this->get_logger(), "Invalid joint position size: %zu", joint_positions.size());
                    return;
                }

                std_msgs::msg::Float64MultiArray msg;
                msg.data = joint_positions;

                current_joint_pose_pub_->publish(msg);
            }
        );

        busy_timer_ = this->create_wall_timer(
            200ms,
            [this]() {
                std_msgs::msg::Bool msg;
                msg.data = robot_->busy();
                robot_busy_pub_->publish(msg);
            }
        );

        get_tcp_pose_service_ = this->create_service<custom_interfaces::srv::GetTcpPose>(
            "get_tcp_pose",
            [this](const std::shared_ptr<custom_interfaces::srv::GetTcpPose::Request> request,
                std::shared_ptr<custom_interfaces::srv::GetTcpPose::Response> response) {
                (void)request;

                std::array<double, flexiv::rdk::kPoseSize> tcp_pose = robot_->states().tcp_pose;

                if (tcp_pose.size() != 7) {
                    RCLCPP_ERROR(this->get_logger(), "Invalid tcp_pose size: %zu", tcp_pose.size());
                    return;
                }

                // Position (xyz)
                response->tcp_pose[0] = tcp_pose[0];
                response->tcp_pose[1] = tcp_pose[1];
                response->tcp_pose[2] = tcp_pose[2];

                // Orientation: reorder from wxyz → xyzw
                response->tcp_pose[3] = tcp_pose[4]; // x
                response->tcp_pose[4] = tcp_pose[5]; // y
                response->tcp_pose[5] = tcp_pose[6]; // z
                response->tcp_pose[6] = tcp_pose[3]; // w

                RCLCPP_INFO(this->get_logger(),
                    "Returned TCP pose: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
                    tcp_pose[0], tcp_pose[1], tcp_pose[2],
                    tcp_pose[3], tcp_pose[4], tcp_pose[5], tcp_pose[6]);
            });

        move_home_service_ = this->create_service<std_srvs::srv::Trigger>(
            "move_home",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request; // unused
                RCLCPP_INFO(this->get_logger(), "Service 'move_home' called, moving robot to home...");
                
                move_robot_home();
                
                response->success = true;
                response->message = "Robot moved to home position successfully.";
            });

        open_fridge_service_ = this->create_service<std_srvs::srv::Trigger>(
            "open_fridge",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'open_fridge' called, executing plan...");

                std::string message;
                response->success = execute_plan("open_fridge", message);
                response->message = message;
            });

        close_fridge_service_ = this->create_service<std_srvs::srv::Trigger>(
            "close_fridge",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'close_fridge' called, executing plan...");

                std::string message;
                response->success = execute_plan("close_fridge", message);
                response->message = message;
            });

        hold_door_when_leaving_pos_service_ = this->create_service<std_srvs::srv::Trigger>(
            "hold_door_when_leaving_pos",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'hold_door_when_leaving_pos' called, executing plan...");

                std::string message;
                response->success = execute_plan("hold_door_while_leaving", message);
                response->message = message;
            });

        go_to_camera_pos_service_ = this->create_service<std_srvs::srv::Trigger>(
            "go_to_camera_pos",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'go_to_camera_pos' called, executing plan...");

                std::string message;
                response->success = execute_plan("go_to_camera_pos", message);
                response->message = message;
            });

        open_gripper_service_ = this->create_service<std_srvs::srv::Trigger>(
            "open_gripper",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'open_gripper' called, executing plan...");

                std::string message;
                response->success = execute_plan("open_gripper", message);
                response->message = message;
            });
        
        close_gripper_service_ = this->create_service<std_srvs::srv::Trigger>(
            "close_gripper",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'close_gripper' called, executing plan...");

                std::string message;
                response->success = execute_plan("close_gripper", message);
                response->message = message;
            });

        go_to_picking_pos_service_ = this->create_service<std_srvs::srv::Trigger>(
            "go_to_picking_pos",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                (void)request;
                RCLCPP_INFO(this->get_logger(), "Service 'go_to_picking_pos' called, executing plan...");

                std::string message;
                response->success = execute_plan("go_to_picking_pos", message);
                response->message = message;
            });

        place_in_slot_service_ = this->create_service<custom_interfaces::srv::MoveToSlot>(
            "place_in_slot",
            [this](
                const custom_interfaces::srv::MoveToSlot::Request::SharedPtr request,
                custom_interfaces::srv::MoveToSlot::Response::SharedPtr response)
            {
                RCLCPP_INFO(this->get_logger(),
                            "Service 'place_in_slot' called with slot_num = %d",
                            request->slot_num);

                std::string message;
                bool success = false;

                execute_plan("go_to_place_pos", message);
                while (robot_->busy()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                switch (request->slot_num)
                {
                    case 1:
                        success = execute_plan("place_in_slot_one", message);
                        break;
                    case 2:
                        success = execute_plan("place_in_slot_two", message);
                        break;
                    case 3:
                        success = execute_plan("place_in_slot_three", message);
                        break;
                    default:
                        message = "Invalid slot number. Must be 1, 2, or 3.";
                        success = false;
                        break;
                }

                response->success = success;
                response->message = message;
            }
        );

        pick_from_slot_service_ = this->create_service<custom_interfaces::srv::MoveToSlot>(
            "pick_from_slot",
            [this](
                const custom_interfaces::srv::MoveToSlot::Request::SharedPtr request,
                custom_interfaces::srv::MoveToSlot::Response::SharedPtr response)
            {
                RCLCPP_INFO(this->get_logger(),
                            "Service 'pick_from_slot' called with slot_num = %d",
                            request->slot_num);

                std::string message;
                bool success = false;

                switch (request->slot_num)
                {
                    case 1:
                        success = execute_plan("pick_from_slot_one", message);
                        break;
                    case 2:
                        success = execute_plan("pick_from_slot_two", message);
                        break;
                    case 3:
                        success = execute_plan("pick_from_slot_three", message);
                        break;
                    default:
                        message = "Invalid slot number. Must be 1, 2, or 3.";
                        success = false;
                        break;
                }

                response->success = success;
                response->message = message;
            }
        );

        pick_drink_service_ = this->create_service<custom_interfaces::srv::SendTcpTarget>(
            "pick_drink",
            [this](const custom_interfaces::srv::SendTcpTarget::Request::SharedPtr request,
                custom_interfaces::srv::SendTcpTarget::Response::SharedPtr response)
            {

                std::string message;
                execute_plan("open_gripper", message);

                // Get current TCP pose from robot
                std::array<double, flexiv::rdk::kPoseSize> tcp_pose = robot_->states().tcp_pose;

                if (tcp_pose.size() != 7)
                {
                    RCLCPP_ERROR(this->get_logger(), "Invalid TCP pose size");
                    response->success = false;
                    return;
                }

                // Extract current XYZ from TCP
                Eigen::Vector3d base_xyz(tcp_pose[0], tcp_pose[1], tcp_pose[2]);

                // Extract goal XYZ from request
                const auto& tgt = request->target_position;
                if (tgt.size() != 3)
                {
                    RCLCPP_ERROR(this->get_logger(), "Target position must be a 3D vector");
                    response->success = false;
                    return;
                }

                Eigen::Vector3d goal_xyz(tgt[0], tgt[1], tgt[2]);

                Eigen::Vector3d vec_world = goal_xyz - base_xyz;

                std::pair<double, double> comps = splitVectorTcp(vec_world, tcp_pose);
                double forward_comp = comps.first;
                double sideways_comp = comps.second;

                Eigen::Vector3d midway_xyz = move_in_straight_line(sideways_comp, goal_xyz, tcp_pose);

                execute_plan("close_gripper", message);

                std::this_thread::sleep_for(std::chrono::seconds(1));
            
                // Get current TCP pose from robot
                tcp_pose = robot_->states().tcp_pose;

                if (tcp_pose.size() != 7)
                {
                    RCLCPP_ERROR(this->get_logger(), "Invalid TCP pose size");
                    response->success = false;
                    return;
                }

                move_in_straight_line_backwards(sideways_comp, midway_xyz, tcp_pose);
                response->success = true;
            });

        handover_drink_service_ = this->create_service<custom_interfaces::srv::PickDirection>(
            "handover_drink",
            [this](
                const custom_interfaces::srv::PickDirection::Request::SharedPtr request,
                custom_interfaces::srv::PickDirection::Response::SharedPtr response)
            {
                RCLCPP_INFO(this->get_logger(),
                            "Service 'handover_drink' called with direction = '%s'",
                            request->direction.c_str());

                std::string message;
                bool success = false;

                // Convert to lowercase to make matching case-insensitive
                std::string dir_lower = request->direction;
                std::transform(dir_lower.begin(), dir_lower.end(), dir_lower.begin(), ::tolower);

                if (dir_lower == "right")
                {
                    success = execute_plan("handover_drink_right", message);
                }
                else if (dir_lower == "left")
                {
                    success = execute_plan("handover_drink_left", message);
                }
                else
                {
                    message = "Invalid direction. Must be 'right' or 'left'.";
                    success = false;
                }

                response->success = success;
                response->message = message;
            });

            should_stream_poses_ = false;
            scheduler_ = std::make_unique<flexiv::rdk::Scheduler>();
            scheduler_->AddTask(
                std::bind(&FlexivArmNode::periodic_joint_stream_task, this),
                "Joint RT Stream", 100, scheduler_->max_priority());
            scheduler_->Start();

        }
        ~FlexivArmNode()
        {
            if (scheduler_) {
                scheduler_->Stop();
            }
            robot_->Stop();
            RCLCPP_INFO(this->get_logger(), "Robot stopped safely.");
        }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr busy_timer_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr move_home_service_;
    rclcpp::Service<custom_interfaces::srv::GetTcpPose>::SharedPtr get_tcp_pose_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr open_fridge_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr close_fridge_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr go_to_camera_pos_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr open_gripper_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr close_gripper_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr go_to_picking_pos_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_door_when_leaving_pos_service_;
    rclcpp::Service<custom_interfaces::srv::SendTcpTarget>::SharedPtr pick_drink_service_;
    rclcpp::Service<custom_interfaces::srv::MoveToSlot>::SharedPtr place_in_slot_service_;
    rclcpp::Service<custom_interfaces::srv::MoveToSlot>::SharedPtr pick_from_slot_service_;
    rclcpp::Service<custom_interfaces::srv::PickDirection>::SharedPtr handover_drink_service_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_joint_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr robot_busy_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stream_joint_pose_enable_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr should_stream_sub_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr scheduler_ready_pub_;
    
    rclcpp::TimerBase::SharedPtr joint_pose_timer_;
    
    std::optional<flexiv::rdk::JPos> target_pose_;
    std::atomic<bool> should_stream_joint_pose_ = false;
    std::atomic<bool> stop_rt_move_ = false;
    std::unique_ptr<flexiv::rdk::Scheduler> scheduler_;
    std::unique_ptr<flexiv::rdk::Robot> robot_;
    
    bool should_stream_poses_;
    std::mutex target_pose_mutex_;

    void timer_callback()
    {
        // Print robot states
        std::cout << "Current robot states:" << std::endl;
        std::cout << robot_->states() << std::endl;
    }

    bool execute_plan(const std::string& plan_name, std::string& out_message)
    {
        try {
            robot_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);
            robot_->ExecutePlan(plan_name, false, true);  // blocking execution

            out_message = "Plan '" + plan_name + "' executed successfully.";
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to execute plan '%s': %s", plan_name.c_str(), e.what());
            out_message = "Failed to execute plan '" + plan_name + "': " + e.what();
            return false;
        }
    }

    void zeroForceTorqueSensors()
    {
        RCLCPP_INFO(this->get_logger(), "Zeroing force/torque sensors...");
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        robot_->ExecutePrimitive("ZeroFTSensor()", true);
        while (robot_->busy()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
        RCLCPP_INFO(this->get_logger(), "Force/Torque sensors zeroed successfully.");
    }

    void move_robot_home()
    {
        RCLCPP_INFO(this->get_logger(), "Moving to home pos");

        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        robot_->ExecutePrimitive("Home", std::map<std::string, flexiv::rdk::FlexivDataTypes> {});

        while (!std::get<int>(robot_->primitive_states()["reachedTarget"])) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void move_robot_to_pose(
        const flexiv::rdk::JPos& end_pose,
        const std::vector<flexiv::rdk::JPos>& waypoints = {}
    )
    {
        std::map<std::string, flexiv::rdk::FlexivDataTypes> input_params;
        input_params["target"] = end_pose;

        if (!waypoints.empty()) {
            input_params["waypoints"] = waypoints;
        }

        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        robot_->ExecutePrimitive("MoveJ", input_params, {{"lockExternalAxes", 0}});

        while (!std::get<int>(robot_->primitive_states()["reachedTarget"])) {
            RCLCPP_INFO(this->get_logger(), "Current primitive states:");
            for (const auto& st : robot_->primitive_states()) {
                RCLCPP_INFO(this->get_logger(), "%s: %s",
                            st.first.c_str(),
                            flexiv::rdk::utility::FlexivTypes2Str(st.second).c_str());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }
    
    void move_robot_to_coord(
        const flexiv::rdk::Coord& end_pose,
        const std::vector<flexiv::rdk::Coord>& waypoints = {}
    )
    {
        std::map<std::string, flexiv::rdk::FlexivDataTypes> input_params;

        input_params["target"] = end_pose;

        if (!waypoints.empty()) {
            input_params["waypoints"] = waypoints;
        }

        // Optional tuning params (adjust as needed)
        input_params["vel"] = 0.05;
        input_params["acc"] = 0.1;
        input_params["angVel"] = 20;
        input_params["zoneRadius"] = "Z50";  // Smoothness

        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        robot_->ExecutePrimitive("MoveL", input_params);

        while (!std::get<int>(robot_->primitive_states().at("reachedTarget"))) {
            //RCLCPP_INFO(this->get_logger(), "Waiting to reach target...");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        RCLCPP_INFO(this->get_logger(), "MoveL complete, target reached.");
    }

    // Returns <forward_component, sideways_component> of vec_world relative to TCP
    std::pair<double, double> splitVectorTcp(
        const Eigen::Vector3d& vec_world,
        const std::array<double, 7>& tcpPoseBase)
    {
        // tcpPoseBase = {x, y, z, qw, qx, qy, qz}
        Eigen::Quaterniond q(tcpPoseBase[3], tcpPoseBase[4], tcpPoseBase[5], tcpPoseBase[6]);
        Eigen::Matrix3d R = q.normalized().toRotationMatrix();

        // TCP Z-axis = forward, Y-axis = sideways
        Eigen::Vector3d forward_world  = R.col(2);
        Eigen::Vector3d sideways_world = R.col(1);

        double forward_component  = vec_world.dot(forward_world);
        double sideways_component = vec_world.dot(sideways_world);

        RCLCPP_INFO(this->get_logger(),
            "Vector split relative to TCP - Forward: %.4f, Sideways: %.4f",
            forward_component, sideways_component);

        return {forward_component, sideways_component};
    }

    Eigen::Vector3d move_in_straight_line(double sideways_component, Eigen::Vector3d& goal_xyz, const std::array<double, 7>& tcpPoseBase)
    {
        std::array<double, 4> targetQuat = {tcpPoseBase[3], tcpPoseBase[4], tcpPoseBase[5], tcpPoseBase[6]};
        auto targetEulerDeg = flexiv::rdk::utility::Rad2Deg(flexiv::rdk::utility::Quat2EulerZYX(targetQuat));
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        robot_->ExecutePrimitive(
            "MoveL", {
                         {"target", flexiv::rdk::Coord({0.0, sideways_component, 0.0}, {0.0, 0.0, 0.0}, {"TRAJ", "START"})},
                         {"vel", 0.05},
                     });
        // Wait for reached target
        while (!std::get<int>(robot_->primitive_states().at("reachedTarget"))) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        // Get current TCP pose from robot
        std::array<double, flexiv::rdk::kPoseSize> tcp_pose = robot_->states().tcp_pose;

        // Extract current XYZ from TCP
        Eigen::Vector3d midway_xyz(tcp_pose[0], tcp_pose[1], tcp_pose[2]);

        goal_xyz.z() = midway_xyz.z();

        RCLCPP_INFO(this->get_logger(),
            "Midway pose after sideways move: [%.4f, %.4f, %.4f]",
            midway_xyz.x(), midway_xyz.y(), midway_xyz.z());

        std::vector<flexiv::rdk::Coord> waypoints;
        int steps = 20;
        for (int i = 1; i < steps; ++i) {
            double alpha = static_cast<double>(i) / steps;
            Eigen::Vector3d interp_xyz = (1 - alpha) * midway_xyz + alpha * goal_xyz;

            waypoints.emplace_back(
                std::array<double, 3>{interp_xyz.x(), interp_xyz.y(), interp_xyz.z()},
                targetEulerDeg,
                std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"}
            );
        }

        // Final pose
        flexiv::rdk::Coord final_pose(
            std::array<double, 3>{goal_xyz.x(), goal_xyz.y(), goal_xyz.z()},
            targetEulerDeg,
            std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"}
        );

        RCLCPP_INFO(this->get_logger(),
            "Final pose at goal: [%.4f, %.4f, %.4f]",
            goal_xyz.x(), goal_xyz.y(), goal_xyz.z());

        // Call movement function
        move_robot_to_coord(final_pose, waypoints);

        return midway_xyz;
    }

    void move_in_straight_line_backwards(double sideways_component, Eigen::Vector3d& goal_xyz, const std::array<double, 7>& tcpPoseBase)
    {
        goal_xyz.z() = goal_xyz.z() + 0.02;
        std::array<double, 4> targetQuat = {tcpPoseBase[3], tcpPoseBase[4], tcpPoseBase[5], tcpPoseBase[6]};
        auto targetEulerDeg = flexiv::rdk::utility::Rad2Deg(flexiv::rdk::utility::Quat2EulerZYX(targetQuat));
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);

        Eigen::Vector3d start_xyz(tcpPoseBase[0], tcpPoseBase[1], tcpPoseBase[2]);

        std::vector<flexiv::rdk::Coord> waypoints;
        int steps = 20;
        for (int i = 1; i < steps; ++i) {
            double alpha = static_cast<double>(i) / steps;
            Eigen::Vector3d interp_xyz = (1 - alpha) * start_xyz + alpha * goal_xyz;

            waypoints.emplace_back(
                std::array<double, 3>{interp_xyz.x(), interp_xyz.y(), interp_xyz.z()},
                targetEulerDeg,
                std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"}
            );
        }

        // Final pose
        flexiv::rdk::Coord final_pose(
            std::array<double, 3>{goal_xyz.x(), goal_xyz.y(), goal_xyz.z()},
            targetEulerDeg,
            std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"}
        );

        RCLCPP_INFO(this->get_logger(),
            "Final pose at goal: [%.4f, %.4f, %.4f]",
            goal_xyz.x(), goal_xyz.y(), goal_xyz.z());

        // Call movement function
        move_robot_to_coord(final_pose, waypoints);

        robot_->ExecutePrimitive(
            "MoveL", {
                         {"target", flexiv::rdk::Coord({0.0, -sideways_component, 0.0}, {0.0, 0.0, 0.0}, {"TRAJ", "START"})},
                         {"vel", 0.05},
                     });
        // Wait for reached target
        while (!std::get<int>(robot_->primitive_states().at("reachedTarget"))) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void pose_sub_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.size() != flexiv::rdk::kSerialJointDoF) {
            RCLCPP_WARN(this->get_logger(), "Received joint target of wrong size: %zu", msg->data.size());
            return;
        }

        std::ostringstream oss;
        oss << "Received desired joint pose: [";
        for (size_t i = 0; i < msg->data.size(); ++i) {
            oss << msg->data[i];
            if (i < msg->data.size() - 1) oss << ", ";
        }
        oss << "]";
        //RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());

        std::array<double, flexiv::rdk::kSerialJointDoF> q{};
        std::copy_n(msg->data.begin(), flexiv::rdk::kSerialJointDoF, q.begin());

        std::lock_guard<std::mutex> lock(target_pose_mutex_);
        target_pose_ = flexiv::rdk::JPos(q);
    }

    // --- periodic task ---
    void periodic_joint_stream_task()
    {
        if (!should_stream_poses_) {
            // Idle if streaming disabled
            return;
        }

        std::optional<flexiv::rdk::JPos> local_pose;
        {
            std::lock_guard<std::mutex> lock(target_pose_mutex_);
            local_pose = target_pose_;
        }

        if (local_pose.has_value()) {
            std::vector<double> vel(flexiv::rdk::kSerialJointDoF, 0.0);
            std::vector<double> acc(flexiv::rdk::kSerialJointDoF, 0.0);
            std::vector<double> max_vel(flexiv::rdk::kSerialJointDoF, 0.1);
            std::vector<double> max_acc(flexiv::rdk::kSerialJointDoF, 0.1);

            robot_->SendJointPosition(
                std::vector<double>(local_pose->q.begin(), local_pose->q.end()),
                vel, acc, max_vel, max_acc
            );
        }
    }

    // --- stream control callback ---
    void stream_control_callback(const std_msgs::msg::Bool::ConstSharedPtr msg)
    {
        std::vector<double> hold_vel(flexiv::rdk::kSerialJointDoF, 0.0);
        std::vector<double> hold_acc(flexiv::rdk::kSerialJointDoF, 0.0);
        std::vector<double> max_vel(flexiv::rdk::kSerialJointDoF, 0.1);
        std::vector<double> max_acc(flexiv::rdk::kSerialJointDoF, 0.15);

        if (msg->data && !should_stream_poses_) {
            RCLCPP_INFO(this->get_logger(), "Starting joint RT streaming...");
            zeroForceTorqueSensors();
            robot_->SwitchMode(flexiv::rdk::Mode::NRT_JOINT_POSITION);

            // hold current joint position once
            std::vector<double> current_q = robot_->states().q;
            robot_->SendJointPosition(current_q, hold_vel, hold_acc, max_vel, max_acc);

            should_stream_poses_ = true;
            scheduler_ready_pub_->publish(std_msgs::msg::Bool().set__data(true));

        } else if (!msg->data && should_stream_poses_) {
            RCLCPP_INFO(this->get_logger(), "Stopping joint RT streaming...");
            should_stream_poses_ = false;

            // hold current joint position once when disabling
            std::vector<double> current_q = robot_->states().q;
            robot_->SendJointPosition(current_q, hold_vel, hold_acc, max_vel, max_acc);

            scheduler_ready_pub_->publish(std_msgs::msg::Bool().set__data(false));
        }
    }
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FlexivArmNode>());
    rclcpp::shutdown();
    return 0;
}
