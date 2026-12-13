#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <vector>
#include <string>

struct Point3D {
    double x, y, z;
};

static Point3D current_pos = {0.0, 0.0, 0.0};
static bool pose_received = false;
static double total_distance = 0.0;
static mavros_msgs::State current_state;

void stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    const double x = msg->pose.position.x;
    const double y = msg->pose.position.y;
    const double z = msg->pose.position.z;

    if (pose_received) {
        const double dx = x - current_pos.x;
        const double dy = y - current_pos.y;
        const double dz = z - current_pos.z;
        total_distance += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    current_pos.x = x;
    current_pos.y = y;
    current_pos.z = z;
    pose_received = true;
}

double getDistance3D(const Point3D& p1, const Point3D& p2) {
    return std::sqrt(std::pow(p1.x - p2.x, 2) +
                     std::pow(p1.y - p2.y, 2) +
                     std::pow(p1.z - p2.z, 2));
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "mission_ap");
    ros::NodeHandle nh;
    const double flight_height = 15.0; 

    const Point3D point_A = {0.0,  0.0,  flight_height}; 
    const Point3D point_B = {-10.0, 30.0,  flight_height};
    const Point3D point_C = {-20.0, 20.0, flight_height};
    const Point3D point_D = {40.0,  15.0, flight_height};
    const double arrival_radius = 0.5; 
    const double hold_time = 1.0;      
    const std::string log_file = "flight_log_ap.csv";
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, stateCallback);
    ros::Subscriber pose_sub  = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, poseCallback);
    ros::Publisher  goal_pub  = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    ros::ServiceClient arming_client   = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient takeoff_client  = nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");

    ros::Rate loop_rate(20);
    ROS_INFO("Waiting for FCU connection...");
    while (ros::ok() && (!current_state.connected || !pose_received)) {
        ros::spinOnce();
        loop_rate.sleep();
    }
    if (!ros::ok()) return 0;
    ROS_INFO("FCU connected!");
    mavros_msgs::SetMode guided_mode;
    guided_mode.request.custom_mode = "GUIDED";

    while (ros::ok() && current_state.mode != "GUIDED") {
        if (set_mode_client.call(guided_mode) && guided_mode.response.mode_sent) {
            ROS_INFO("GUIDED mode request sent...");
        }
        ros::Time wait_start = ros::Time::now();
        while (ros::ok() && current_state.mode != "GUIDED" &&
               (ros::Time::now() - wait_start).toSec() < 1.0) {
            ros::spinOnce();
            loop_rate.sleep();
        }
    }
    if (!ros::ok()) return 0;
    ROS_INFO("Mode set to GUIDED.");
    bool takeoff_complete = false;
    while (ros::ok() && !takeoff_complete) {
        if (!current_state.armed) {
            mavros_msgs::CommandBool arm_cmd;
            arm_cmd.request.value = true;
            if (arming_client.call(arm_cmd) && arm_cmd.response.success) {
                ROS_INFO("Arm command sent...");
            } else {
                ROS_WARN("Arming rejected, retrying in 1.5 s...");
            }

            ros::Time wait_start = ros::Time::now();
            while (ros::ok() && !current_state.armed &&
                   (ros::Time::now() - wait_start).toSec() < 1.5) {
                ros::spinOnce();
                loop_rate.sleep();
            }
            if (!current_state.armed) {
                continue;
            }
            ROS_INFO("Vehicle armed!");
        }
        mavros_msgs::CommandTOL takeoff_cmd;
        takeoff_cmd.request.altitude = flight_height;
        if (takeoff_client.call(takeoff_cmd) && takeoff_cmd.response.success) {
            ROS_INFO("Takeoff command sent (target altitude: %.2f m)...", flight_height);
        } else {
            ROS_WARN("Takeoff command rejected, retrying...");
            ros::Duration(1.0).sleep();
            ros::spinOnce();
            continue;
        }
        while (ros::ok()) {
            ros::spinOnce();
            if (!current_state.armed) {
                ROS_WARN("Autopilot disarmed before takeoff! Returning to arming...");
                break;
            }
            if (current_pos.z >= 0.95 * flight_height) {
                takeoff_complete = true;
                break;
            }
            ROS_INFO_THROTTLE(1.0, "Climbing: %.2f / %.2f m", current_pos.z, flight_height);
            loop_rate.sleep();
        }
    }
    if (!ros::ok()) return 0;
    ROS_INFO("Takeoff complete! Starting mission A -> B -> C -> D -> A...");
    const std::vector<Point3D> targets = {point_A, point_B, point_C, point_D, point_A};
    const std::vector<std::string> target_names = {"A", "B", "C", "D", "A (Return)"};

    for (size_t i = 0; i < targets.size(); ++i) {
        ROS_INFO("Point %-10s: %.2f, %.2f, %.2f", target_names[i].c_str(),
                 targets[i].x, targets[i].y, targets[i].z);
    }
    std::ofstream csv_file(log_file.c_str());
    if (!csv_file.is_open()) {
        ROS_ERROR("Cannot open log file '%s' for writing.", log_file.c_str());
        return 1;
    }
    csv_file << std::fixed << std::setprecision(3);
    csv_file << "Time,X,Y,Z,Target_Index,Distance_to_Target\n";
    total_distance = 0.0; 
    size_t current_target_idx = 0;
    bool in_arrival_zone = false;
    ros::Time arrival_start_time;
    const ros::Time mission_start_time = ros::Time::now();
    ros::Time segment_start_time = mission_start_time;
    std::vector<double> segment_times;

    ROS_INFO("Flying to target %s (%.2f, %.2f, %.2f)",
             target_names[0].c_str(), targets[0].x, targets[0].y, targets[0].z);

    while (ros::ok() && current_target_idx < targets.size()) {
        ros::spinOnce();

        const Point3D current_target = targets[current_target_idx];
        const double dist_to_target = getDistance3D(current_pos, current_target);
        geometry_msgs::PoseStamped goal_msg;
        goal_msg.header.stamp = ros::Time::now();
        goal_msg.header.frame_id = "map";
        goal_msg.pose.position.x = current_target.x;
        goal_msg.pose.position.y = current_target.y;
        goal_msg.pose.position.z = current_target.z;
        goal_msg.pose.orientation.w = 1.0;
        goal_pub.publish(goal_msg);

        ROS_INFO_THROTTLE(1.0, "Distance to %s: %.2f m",
                          target_names[current_target_idx].c_str(), dist_to_target);
        if (dist_to_target < arrival_radius) {
            if (!in_arrival_zone) {
                in_arrival_zone = true;
                arrival_start_time = ros::Time::now();
            } else if ((ros::Time::now() - arrival_start_time).toSec() >= hold_time) {
                const double seg_time = (ros::Time::now() - segment_start_time).toSec();
                segment_times.push_back(seg_time);
                ROS_INFO("Target %s reached in %.2f s",
                         target_names[current_target_idx].c_str(), seg_time);

                ++current_target_idx;
                in_arrival_zone = false;
                segment_start_time = ros::Time::now();

                if (current_target_idx < targets.size()) {
                    ROS_INFO("Flying to target %s (%.2f, %.2f, %.2f)",
                             target_names[current_target_idx].c_str(),
                             targets[current_target_idx].x,
                             targets[current_target_idx].y,
                             targets[current_target_idx].z);
                }
            }
        } else {
            in_arrival_zone = false;
        }

        const double time_from_start = (ros::Time::now() - mission_start_time).toSec();
        csv_file << time_from_start << ","
                 << current_pos.x << "," << current_pos.y << "," << current_pos.z << ","
                 << current_target_idx << "," << dist_to_target << "\n";

        loop_rate.sleep();
    }

    csv_file.close();
    const double total_time = (ros::Time::now() - mission_start_time).toSec();
    mavros_msgs::SetMode land_mode;
    land_mode.request.custom_mode = "LAND";
    while (ros::ok() && current_state.mode != "LAND") {
        if (set_mode_client.call(land_mode) && land_mode.response.mode_sent) {
            ROS_INFO("LAND mode requested...");
        }
        ros::spinOnce();
        ros::Duration(0.5).sleep();
    }

    ROS_INFO("Landing... Waiting for automatic disarm...");
    while (ros::ok() && current_state.armed) {
        ros::spinOnce();
        loop_rate.sleep();
    }
    if (current_target_idx < targets.size()) {
        ROS_WARN("=== an ERROR occured (reached %zu of %zu targets) ===",
                 segment_times.size(), targets.size());
    } else {
        ROS_INFO("=== Mission accomplished ===");
    }
    ROS_INFO("Mission timer: %.2f s", total_time);
    ROS_INFO("Path length:   %.2f m", total_distance);
    for (size_t i = 0; i < segment_times.size(); ++i) {
        if (i == 0) {
            ROS_INFO("Segment Takeoff -> %s: %.2f s", target_names[0].c_str(), segment_times[0]);
        } else {
            ROS_INFO("Segment %s -> %s: %.2f s",
                     target_names[i - 1].c_str(), target_names[i].c_str(), segment_times[i]);
        }
    }

    return 0;
}
