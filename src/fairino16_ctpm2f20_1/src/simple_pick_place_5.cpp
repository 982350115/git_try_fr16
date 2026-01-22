#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <example_interfaces/srv/set_bool.hpp> 

// MoveIt Headers
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// 时间参数化
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit/robot_trajectory/robot_trajectory.h>

// TF2 Headers
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <thread>
#include <chrono>
#include <cmath> 

using namespace std::chrono_literals;

// ==========================================
// ========== 用户参数区域 ==========
// ==========================================

const std::string MOVE_GROUP_NAME = "manipulator";
const std::string TARGET_EE_LINK = "gripper_center_tcp"; 
const std::string GRIPPER_SERVICE_NAME = "/gripper_set_open"; 

// 下潜深度 (单位: 米)
const double GRASP_DIP = 0.000; 
// 放置时比抓取点抬高的高度 (单位: 米)
const double PLACE_HEIGHT_OFFSET = 0.010;

// 工件参数
const double BOTTLE_HEIGHT = 0.17; 
const double BOTTLE_RADIUS = 0.01; 

// 速度参数
const double VELOCITY_SCALE = 0.02; 
const double ACCELERATION_SCALE = 0.02;
const double CARTESIAN_VEL_SCALE = 0.015; 
const double CARTESIAN_ACC_SCALE = 0.015;
const double PRE_GRASP_CLEARANCE = 0.15; 

class SimplePickPlace : public rclcpp::Node
{
public:
    SimplePickPlace() : Node("simple_pick_place_tcp")
    {
        cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        // [修改] 订阅抓取点话题
        pick_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/target_pick_pose", 10, 
            std::bind(&SimplePickPlace::pickCallback, this, std::placeholders::_1));

        // [修改] 订阅放置点话题
        place_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/target_place_pose", 10, 
            std::bind(&SimplePickPlace::placeCallback, this, std::placeholders::_1));

        init_timer_ = this->create_wall_timer(
            100ms, std::bind(&SimplePickPlace::run, this), cb_group_);
        
        pick_received_ = false;
        place_received_ = false;
    }

private:
    rclcpp::TimerBase::SharedPtr init_timer_;
    rclcpp::CallbackGroup::SharedPtr cb_group_;
    
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pick_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr place_sub_;
    
    geometry_msgs::msg::Pose pick_pose_raw_;
    geometry_msgs::msg::Pose place_pose_raw_;
    bool pick_received_;
    bool place_received_;
    
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;

    // 回调函数：处理抓取点
    void pickCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        pick_pose_raw_ = msg->pose;
        pick_received_ = true;
        RCLCPP_INFO(this->get_logger(), "已收到 PICK 坐标 -> Waiting for PLACE...");
    }

    // 回调函数：处理放置点
    void placeCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        place_pose_raw_ = msg->pose;
        place_received_ = true;
        RCLCPP_INFO(this->get_logger(), "已收到 PLACE 坐标 -> 准备执行任务");
    }

    void run()
    {
        init_timer_->cancel(); 
        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), MOVE_GROUP_NAME);
        planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

        move_group_->setEndEffectorLink(TARGET_EE_LINK);
        move_group_->setMaxVelocityScalingFactor(VELOCITY_SCALE);
        move_group_->setMaxAccelerationScalingFactor(ACCELERATION_SCALE);

        setupBaseScene();
        controlGripper(true);
        executeTaskLoop();
    }

    // --- 夹爪 ---
    bool controlGripper(bool open)
    {
        auto temp_node = rclcpp::Node::make_shared("temp_gripper_client");
        auto client = temp_node->create_client<example_interfaces::srv::SetBool>(GRIPPER_SERVICE_NAME);
        if (!client->wait_for_service(std::chrono::seconds(1))) return false;
        auto request = std::make_shared<example_interfaces::srv::SetBool::Request>();
        request->data = open; 
        auto result_future = client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(temp_node, result_future) == rclcpp::FutureReturnCode::SUCCESS) return true;
        return false;
    }
    void openGripper() { controlGripper(true); }
    void closeGripper() { controlGripper(false); }

    // --- 场景 ---
    void setupBaseScene()
    {
        moveit_msgs::msg::CollisionObject table;
        table.id = "table";
        table.header.frame_id = move_group_->getPlanningFrame();
        table.operation = table.ADD;
        shape_msgs::msg::SolidPrimitive table_shape;
        table_shape.type = shape_msgs::msg::SolidPrimitive::BOX;
        table_shape.dimensions = {2.0, 2.0, 0.02}; 
        geometry_msgs::msg::Pose table_pose;
        table_pose.position.x = 0.0; table_pose.position.y = 0.0; table_pose.position.z = -0.01; table_pose.orientation.w = 1.0;
        table.primitives.push_back(table_shape); table.primitive_poses.push_back(table_pose);
        planning_scene_interface_->applyCollisionObjects({table});
    }

    void addTargetBottle(const geometry_msgs::msg::Pose& click_pose)
    {
        moveit_msgs::msg::CollisionObject bottle;
        bottle.id = "target_bottle";
        bottle.header.frame_id = move_group_->getPlanningFrame();
        bottle.operation = bottle.ADD;
        shape_msgs::msg::SolidPrimitive shape;
        shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        shape.dimensions = {BOTTLE_HEIGHT, BOTTLE_RADIUS};
        geometry_msgs::msg::Pose pose = click_pose;
        pose.position.z = click_pose.position.z - (BOTTLE_HEIGHT / 2.0);
        pose.orientation.w = 1.0; 
        bottle.primitives.push_back(shape); bottle.primitive_poses.push_back(pose);
        planning_scene_interface_->applyCollisionObjects({bottle});
    }

    void attachBottle() {
        moveit_msgs::msg::AttachedCollisionObject att;
        att.link_name = TARGET_EE_LINK;
        att.object.header.frame_id = move_group_->getPlanningFrame();
        att.object.id = "target_bottle";
        att.object.operation = att.object.ADD;
        att.touch_links = {"gripper_left_link", "gripper_right_link", TARGET_EE_LINK}; 
        planning_scene_interface_->applyAttachedCollisionObject(att);
    }
    void detachBottle() {
        moveit_msgs::msg::AttachedCollisionObject det;
        det.object.id = "target_bottle";
        det.link_name = TARGET_EE_LINK;
        det.object.operation = det.object.REMOVE;
        planning_scene_interface_->applyAttachedCollisionObject(det);
        moveit_msgs::msg::CollisionObject rem;
        rem.id = "target_bottle"; rem.operation = rem.REMOVE;
        planning_scene_interface_->applyCollisionObjects({rem});
    }

    // --- 运动 ---
    bool moveToPose(const geometry_msgs::msg::Pose& target_pose)
    {
        move_group_->setPoseTarget(target_pose); 
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        if (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
            move_group_->execute(my_plan); return true;
        }
        RCLCPP_ERROR(this->get_logger(), "规划失败");
        return false;
    }

    bool moveCartesian(const std::vector<geometry_msgs::msg::Pose>& waypoints)
    {
        moveit_msgs::msg::RobotTrajectory trajectory_msg;
        double fraction = move_group_->computeCartesianPath(waypoints, 0.01, 0.0, trajectory_msg);
        if (fraction > 0.8) { 
            auto robot_model = move_group_->getRobotModel();
            auto current_state = move_group_->getCurrentState(); 
            robot_trajectory::RobotTrajectory rt(robot_model, move_group_->getName());
            rt.setRobotTrajectoryMsg(*current_state, trajectory_msg);
            trajectory_processing::IterativeParabolicTimeParameterization iptp;
            if (iptp.computeTimeStamps(rt, CARTESIAN_VEL_SCALE, CARTESIAN_ACC_SCALE)) {
                moveit::planning_interface::MoveGroupInterface::Plan plan;
                rt.getRobotTrajectoryMsg(plan.trajectory_);
                move_group_->execute(plan);
                return true;
            }
        }
        return false;
    }

    bool goHomeJoints()
    {
        std::vector<double> target_joints = {-1.3487, -1.6333, -1.18826, -1.899669, 1.569767, 0.84196};
        move_group_->setJointValueTarget(target_joints);
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        return (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS) ? move_group_->execute(my_plan) == moveit::core::MoveItErrorCode::SUCCESS : false;
    }

    void executeTaskLoop()
    {
        while (rclcpp::ok()) {
            RCLCPP_INFO(this->get_logger(), ">>> 等待指令 (Waiting for Pick AND Place clicks) <<<");
            
            // [逻辑] 等待两个坐标都收到
            while (rclcpp::ok() && (!pick_received_ || !place_received_)) {
                rclcpp::sleep_for(200ms);
            }
            if (!rclcpp::ok()) break;

            // 复位标志位
            pick_received_ = false;
            place_received_ = false;

            executeSinglePickAndPlace();
            rclcpp::sleep_for(1s);
        }
    }

    void executeSinglePickAndPlace()
    {
        RCLCPP_INFO(this->get_logger(), "执行双击任务...");
        addTargetBottle(pick_pose_raw_);

        // 1. 计算抓取位姿 (基于第一次点击)
        geometry_msgs::msg::Pose grasp_pose;
        grasp_pose.position.x = pick_pose_raw_.position.x;
        grasp_pose.position.y = pick_pose_raw_.position.y;
        grasp_pose.position.z = pick_pose_raw_.position.z - GRASP_DIP;
        
        tf2::Quaternion q_pick;
        double pick_yaw = std::atan2(pick_pose_raw_.position.y, pick_pose_raw_.position.x);
        q_pick.setRPY(0.0, 0.0, pick_yaw); 
        grasp_pose.orientation = tf2::toMsg(q_pick);

        // 2. 计算放置位姿 (基于第二次点击 + 偏移量)
        geometry_msgs::msg::Pose place_pose;
        place_pose.position.x = place_pose_raw_.position.x;
        place_pose.position.y = place_pose_raw_.position.y;
        
        // [关键逻辑] 放置 TCP 高度 = 抓取 TCP 高度 + 7mm
        place_pose.position.z = grasp_pose.position.z + PLACE_HEIGHT_OFFSET;

        tf2::Quaternion q_place;
        double place_yaw = std::atan2(place_pose_raw_.position.y, place_pose_raw_.position.x);
        q_place.setRPY(0.0, 0.0, place_yaw);
        place_pose.orientation = tf2::toMsg(q_place);

        // 3. 预备点 (上方 15cm)
        geometry_msgs::msg::Pose pre_grasp_pose = grasp_pose;
        pre_grasp_pose.position.z += PRE_GRASP_CLEARANCE;

        geometry_msgs::msg::Pose pre_place_pose = place_pose;
        pre_place_pose.position.z += PRE_GRASP_CLEARANCE;

        // --- 执行序列 ---
        RCLCPP_INFO(this->get_logger(), "1. 移动到 Pick 上方...");
        if (!moveToPose(pre_grasp_pose)) return;

        RCLCPP_INFO(this->get_logger(), "2. 下降抓取...");
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(grasp_pose);
        if (!moveCartesian(waypoints)) return;

        closeGripper();
        rclcpp::sleep_for(500ms);
        attachBottle();

        RCLCPP_INFO(this->get_logger(), "3. 抬起...");
        waypoints.clear();
        waypoints.push_back(pre_grasp_pose);
        if (!moveCartesian(waypoints)) return;

        RCLCPP_INFO(this->get_logger(), "4. 运送到 Place 上方...");
        if (!moveToPose(pre_place_pose)) return;

        RCLCPP_INFO(this->get_logger(), "5. 下降放置 (Z = Pick_Z + 7mm)...");
        waypoints.clear();
        waypoints.push_back(place_pose);
        if (!moveCartesian(waypoints)) return;

        openGripper();
        rclcpp::sleep_for(500ms);
        detachBottle();

        RCLCPP_INFO(this->get_logger(), "6. 撤离...");
        waypoints.clear();
        waypoints.push_back(pre_place_pose);
        moveCartesian(waypoints);

        goHomeJoints();
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimplePickPlace>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}