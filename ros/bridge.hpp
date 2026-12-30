#pragma once
#include "nav.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
using Scan=sensor_msgs::msg::LaserScan;
using Odom=nav_msgs::msg::Odometry;
using Map=nav_msgs::msg::OccupancyGrid;
using Path=nav_msgs::msg::Path;
using Goal=geometry_msgs::msg::PointStamped;
using Cmd=geometry_msgs::msg::Twist;
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;

inline Map message(const nav::Grid& g,const std_msgs::msg::Header& h){
    Map m;m.header=h;m.info.width=m.info.height=g.n;m.info.resolution=g.step;
    m.info.origin.orientation.w=1;
    m.info.origin.position.x=m.info.origin.position.y=-g.n*g.step*.5;
    m.data=g.data;return m;
}
inline bool valid(const Map& m){
    return m.info.width>0 && m.info.width<=4096 && m.info.width==m.info.height &&
        m.data.size()==size_t(m.info.width)*m.info.height && m.info.resolution>0;
}
struct Located: rclcpp::Node {
    nav::Pose robot;
    Clock::time_point seen{};
    std::string frame;
    rclcpp::Subscription<Odom>::SharedPtr odom;
    explicit Located(const char* name):Node(name){
        odom=create_subscription<Odom>("/odom/filtered",rclcpp::SensorDataQoS(),[this](Odom::ConstSharedPtr m){
            auto p=m->pose.pose;auto q=p.orientation;
            double yaw=atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
            if(!std::isfinite(p.position.x+p.position.y+yaw))return;
            robot={{p.position.x,p.position.y},yaw};
            frame=m->header.frame_id.empty()?"map":m->header.frame_id;
            seen=Clock::now();
        });
    }
    bool fresh()const{return Clock::now()-seen<500ms;}
};
