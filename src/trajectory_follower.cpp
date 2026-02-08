#include <vector>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "cev_msgs/msg/waypoint.hpp"
#include "cev_msgs/msg/trajectory.hpp"

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

using cev_msgs::msg::Waypoint;
using std::placeholders::_1;

struct Coordinate {
    Coordinate(float x, float y, float theta, float v): x(x), y(y), theta(theta), v(v) {}

    float x;
    float y;
    float theta;
    float v;
};

class TrajectoryFollower : public rclcpp::Node {
public:
    TrajectoryFollower()
        : Node("trajectory_follower"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
        odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("odometry/filtered", 1,
            std::bind(&TrajectoryFollower::odometry_callback, this, _1));

        trajectory_sub_ = this->create_subscription<cev_msgs::msg::Trajectory>("trajectory", 1,
            std::bind(&TrajectoryFollower::trajectory_callback, this, _1));

        ackermann_pub_ =
            this->create_publisher<ackermann_msgs::msg::AckermannDrive>("rc_movement_msg", 1);
    }

private:
    float min_steering_angle = -20.0 * M_PI / 180.0;
    float max_steering_angle = 20.0 * M_PI / 180.0;

    float waypoint_radius = .1;
    float waypoint_final_radius = .2;

    bool waypoints_initialized = false;

    float start_time;

    float timestep = 0;

    std::vector<Waypoint> waypoints;
    size_t current_waypoint = 0;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Subscription<cev_msgs::msg::Trajectory>::SharedPtr trajectory_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr ackermann_pub_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    float normalize_angle(float f) {
        float modded = fmod(f, 2 * M_PI);

        if (modded >= M_PI) {
            modded -= 2 * M_PI;
        } else if (modded < -M_PI) {
            modded += 2 * M_PI;
        }

        return modded;
    }

    float dist_to_waypoint(Coordinate& current, Waypoint& target) {
        return std::sqrt(std::pow(current.x - target.x, 2) + std::pow(current.y - target.y, 2));
    }

    float angle_to_waypoint(Coordinate& current, Waypoint& target) {
        float theta = current.theta;

        // RCLCPP_INFO(this->get_logger(), "Current Angle: %f", current.theta);

        float multiplier = 1.0;

        if (target.v < 0) {
            theta = normalize_angle(theta + M_PI);
            multiplier = -1.0;
        }

        float output_angle =
            multiplier
            * normalize_angle(std::atan2(target.y - current.y, target.x - current.x) - theta);

        // RCLCPP_INFO(this->get_logger(), "ANGLE DIFF: %f", output_angle);

        // if (output_angle > M_PI) {
        //     output_angle -= 2 * M_PI;
        // } else if (output_angle < -M_PI) {
        //     // output_angle = -(2 * M_PI - output_angle);
        //     output_angle += 2 * M_PI;
        // }

        return output_angle;
    }

    bool waypoint_reached(Coordinate& current, size_t targ) {
        Waypoint A = waypoints[targ];
        bool last = targ >= waypoints.size() - 1;
        Waypoint B = waypoints[targ + (last ? -1 : 1)];

        float cx = current.x - A.x;
        float cy = current.y - A.y;
        float dist = sqrt(cx * cx + cy * cy);
        if (dist < 0.01 || (last && dist < waypoint_final_radius)){
            return true;
        }

        float dx = B.x - A.x;
        float dy = B.y - A.y;
        float dot = cx * dx + cy * dy;

        return dot > 0;
    }

    float find_steering_angle(Coordinate& current, Waypoint& target) {
        return angle_to_waypoint(current, target);
    }

    void publish_ackermann_drive(float steering_angle, float speed) {
        auto ackermann_msg = ackermann_msgs::msg::AckermannDrive();
        ackermann_msg.steering_angle = normalize_angle(steering_angle);

        if (ackermann_msg.steering_angle < min_steering_angle) {
            ackermann_msg.steering_angle = min_steering_angle;
        } else if (ackermann_msg.steering_angle > max_steering_angle) {
            ackermann_msg.steering_angle = max_steering_angle;
        }

        ackermann_msg.speed = speed;

        ackermann_pub_->publish(ackermann_msg);
    }

    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        if (!waypoints_initialized || current_waypoint >= waypoints.size()) {
            publish_ackermann_drive(0.0, 0.0);
            return;
        }

        float current_time = static_cast<float>(this->now().seconds());
        float time_elapsed = current_time - start_time;

        if (time_elapsed
            > timestep * waypoints.size() / 2.0) {  // Too much time elapsed without a new message
            publish_ackermann_drive(0.0, 0.0);
            return;
        }

        geometry_msgs::msg::TransformStamped transform;

        geometry_msgs::msg::PoseStamped base_link_pose;
        base_link_pose.header = msg->header;
        base_link_pose.pose = msg->pose.pose;

        geometry_msgs::msg::PoseStamped map_pose;

        try {
            transform = tf_buffer_.lookupTransform("map", "odom", tf2::TimePointZero);
            tf2::doTransform(base_link_pose, map_pose, transform);
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform odom to map: %s", ex.what());
            return;
        }

        float qw = map_pose.pose.orientation.w;
        float qx = map_pose.pose.orientation.x;
        float qy = map_pose.pose.orientation.y;
        float qz = map_pose.pose.orientation.z;

        float yaw = normalize_angle(atan2(2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz)));

        Coordinate current = Coordinate(map_pose.pose.position.x, map_pose.pose.position.y, yaw,
            msg->twist.twist.linear.x);

        // Skip reached waypoints
        while (waypoint_reached(current, current_waypoint + 1)) {
            current_waypoint++;
            if (current_waypoint >= waypoints.size()) {
                waypoints_initialized = false;
                publish_ackermann_drive(0.0, 0.0);
                return;
            }
        }

        Waypoint cur = waypoints[current_waypoint];

        RCLCPP_INFO(this->get_logger(), "Target waypoint idx=%zu: (%.3f, %.3f) v=%.2f",
            current_waypoint, cur.x, cur.y, cur.v);

        if (cur.v > .01 && cur.v < .1) {
            cur.v = .1;
        } else if (cur.v < -.01 && cur.v > -.1) {
            cur.v = -.1;
        }

        // float steering_angle = find_steering_angle(current, target);

        // RCLCPP_INFO(this->get_logger(), "Target Steering: %f", steering_angle);

        // publish_ackermann_drive(steering_angle, target.v);
        publish_ackermann_drive(cur.tau, cur.v);
    }

    void trajectory_callback(const cev_msgs::msg::Trajectory::SharedPtr msg) {
        waypoints = msg->waypoints;
        current_waypoint = 0;
        timestep = msg->timestep;
        waypoints_initialized = true;
        start_time = static_cast<float>(this->now().seconds());
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryFollower>());
    rclcpp::shutdown();
    return 0;
}
