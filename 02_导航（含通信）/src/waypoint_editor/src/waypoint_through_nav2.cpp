#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

class WaypointThroughNav2 : public rclcpp::Node
{
public:
    using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
    using GoalHandleNTP = rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;

    WaypointThroughNav2() : Node("waypoint_through_nav2")
    {
        this->declare_parameter<std::string>("waypoint_file", "");
        this->declare_parameter<std::string>("frame_id", "map");
        this->declare_parameter<std::string>("service_name", "start_waypoint_editor_through");
        this->declare_parameter<std::string>("cancel_service_name", "cancel_waypoint_editor_through");
        this->declare_parameter<double>("action_wait_sec", 1.0);
        this->declare_parameter<double>("activity_publish_hz", 10.0);
        this->declare_parameter<std::string>("activity_topic", "live/waypoint_editor_active");

        const auto service_name = this->get_parameter("service_name").as_string();
        const auto cancel_service_name = this->get_parameter("cancel_service_name").as_string();
        start_service_ = this->create_service<std_srvs::srv::Trigger>(
            service_name,
            std::bind(&WaypointThroughNav2::handleStart, this,
                      std::placeholders::_1, std::placeholders::_2));
        cancel_service_ = this->create_service<std_srvs::srv::Trigger>(
            cancel_service_name,
            std::bind(&WaypointThroughNav2::handleCancel, this,
                      std::placeholders::_1, std::placeholders::_2));

        // These names are absolute so this bridge also works when launched in a namespace.
        nav_through_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
            this, "/navigate_through_poses");
        const auto activity_topic = this->get_parameter("activity_topic").as_string();
        activity_pub_ = this->create_publisher<std_msgs::msg::Bool>(activity_topic, 1);
        const double hz = this->get_parameter("activity_publish_hz").as_double();
        activity_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / std::max(1.0, hz)),
            std::bind(&WaypointThroughNav2::publishActivity, this));

        RCLCPP_INFO(this->get_logger(), "Waypoint editor Nav2 bridge started");
        RCLCPP_INFO(this->get_logger(), "Call service /%s to navigate through CSV poses",
                    service_name.c_str());
        RCLCPP_INFO(this->get_logger(), "Call service /%s to cancel the active route",
                    cancel_service_name.c_str());
    }

private:
    struct Waypoint
    {
        double x;
        double y;
        double z;
        double qx;
        double qy;
        double qz;
        double qw;
    };

    void publishActivity()
    {
        // motion_gate treats this as a safety heartbeat; time out automatically when idle.
        std_msgs::msg::Bool activity;
        activity.data = goal_in_flight_.load();
        activity_pub_->publish(activity);
    }

    static std::string trim(const std::string & value)
    {
        const auto first = value.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            return "";
        }
        const auto last = value.find_last_not_of(" \t\r\n");
        return value.substr(first, last - first + 1);
    }

    bool loadWaypointsFromCSV(const std::string & filename, std::vector<Waypoint> & waypoints)
    {
        std::ifstream file(filename);
        if (!file.is_open()) {
            return false;
        }

        std::string line;
        // Skip header line.
        if (!std::getline(file, line)) {
            return false;
        }

        frame_id_ = this->get_parameter("frame_id").as_string();
        while (std::getline(file, line)) {
            line = trim(line);
            if (line.empty()) {
                continue;
            }

            std::istringstream ss(line);
            std::string token;
            std::vector<std::string> tokens;
            while (std::getline(ss, token, ',')) {
                tokens.push_back(trim(token));
            }
            if (tokens.size() < 8) {
                RCLCPP_WARN(this->get_logger(), "Skipping invalid CSV line: %s", line.c_str());
                continue;
            }

            try {
                Waypoint waypoint;
                waypoint.x = std::stod(tokens[1]);
                waypoint.y = std::stod(tokens[2]);
                waypoint.z = std::stod(tokens[3]);
                waypoint.qx = std::stod(tokens[4]);
                waypoint.qy = std::stod(tokens[5]);
                waypoint.qz = std::stod(tokens[6]);
                waypoint.qw = std::stod(tokens[7]);
                const double norm = std::sqrt(
                    waypoint.qx * waypoint.qx + waypoint.qy * waypoint.qy +
                    waypoint.qz * waypoint.qz + waypoint.qw * waypoint.qw);
                if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
                    !std::isfinite(waypoint.z) || !std::isfinite(norm) || norm < 1e-9)
                {
                    throw std::invalid_argument("non-finite value or zero quaternion");
                }
                waypoint.qx /= norm;
                waypoint.qy /= norm;
                waypoint.qz /= norm;
                waypoint.qw /= norm;
                waypoints.push_back(waypoint);
            } catch (const std::exception & error) {
                RCLCPP_WARN(this->get_logger(), "Failed to parse CSV line: %s, error: %s",
                            line.c_str(), error.what());
            }
        }
        return !waypoints.empty();
    }

    void handleStart(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        if (goal_in_flight_.load()) {
            response->success = false;
            response->message = "A waypoint route is already active";
            return;
        }

        const std::string waypoint_file = this->get_parameter("waypoint_file").as_string();
        if (waypoint_file.empty()) {
            response->success = false;
            response->message = "Waypoint file not specified";
            return;
        }

        std::vector<Waypoint> waypoints;
        if (!loadWaypointsFromCSV(waypoint_file, waypoints)) {
            response->success = false;
            response->message = "Failed to load waypoints from file: " + waypoint_file;
            return;
        }

        const double wait_sec = std::max(0.0, this->get_parameter("action_wait_sec").as_double());
        if (!nav_through_client_->wait_for_action_server(
                std::chrono::duration<double>(wait_sec)))
        {
            response->success = false;
            response->message = "Nav2 navigate_through_poses action server not available";
            return;
        }

        auto goal_msg = NavigateThroughPoses::Goal();
        const rclcpp::Time stamp = this->now();
        for (const auto & waypoint : waypoints) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = frame_id_;
            pose.header.stamp = stamp;
            pose.pose.position.x = waypoint.x;
            pose.pose.position.y = waypoint.y;
            pose.pose.position.z = waypoint.z;
            pose.pose.orientation.x = waypoint.qx;
            pose.pose.orientation.y = waypoint.qy;
            pose.pose.orientation.z = waypoint.qz;
            pose.pose.orientation.w = waypoint.qw;
            goal_msg.poses.push_back(pose);
        }

        auto send_goal_options = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&WaypointThroughNav2::goalResponseCallback, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&WaypointThroughNav2::feedbackCallback, this,
                      std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&WaypointThroughNav2::resultCallback, this, std::placeholders::_1);

        goal_in_flight_.store(true);
        publishActivity();
        try {
            nav_through_client_->async_send_goal(goal_msg, send_goal_options);
        } catch (const std::exception & error) {
            goal_in_flight_.store(false);
            publishActivity();
            response->success = false;
            response->message = std::string("Failed to send waypoint goal: ") + error.what();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Sending %zu poses to Nav2 (navigate through)", waypoints.size());
        response->success = true;
        response->message = "Poses sent to Nav2 (navigate through): " +
            std::to_string(waypoints.size()) + " waypoints";
    }

    void handleCancel(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        if (!goal_in_flight_.load() || !current_goal_handle_) {
            response->success = false;
            response->message = "No active waypoint route to cancel";
            return;
        }
        nav_through_client_->async_cancel_goal(current_goal_handle_);
        response->success = true;
        response->message = "Cancel request sent to Nav2";
    }

    void goalResponseCallback(const GoalHandleNTP::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            goal_in_flight_.store(false);
            publishActivity();
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by Nav2");
            return;
        }
        current_goal_handle_ = goal_handle;
        RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2, robot will navigate through poses");
    }

    void feedbackCallback(
        GoalHandleNTP::SharedPtr,
        const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback)
    {
        const rclcpp::Time now = this->now();
        if ((now - last_feedback_log_).seconds() < 1.0) {
            return;
        }
        last_feedback_log_ = now;
        RCLCPP_INFO(this->get_logger(),
                    "Distance remaining: %.2f, poses remaining: %d",
                    feedback->distance_remaining,
                    feedback->number_of_poses_remaining);
    }

    void resultCallback(const GoalHandleNTP::WrappedResult & result)
    {
        goal_in_flight_.store(false);
        current_goal_handle_.reset();
        publishActivity();
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Navigate through poses completed successfully");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Navigate through poses was aborted");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "Navigate through poses was canceled");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                break;
        }
    }

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
    rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_through_client_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr activity_pub_;
    rclcpp::TimerBase::SharedPtr activity_timer_;
    GoalHandleNTP::SharedPtr current_goal_handle_;
    std::atomic<bool> goal_in_flight_{false};
    std::string frame_id_;
    rclcpp::Time last_feedback_log_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WaypointThroughNav2>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
