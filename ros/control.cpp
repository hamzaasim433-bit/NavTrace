#include "bridge.hpp"
struct Adapter:Located {
    nav::Route route;
    double clearance=0;
    Clock::time_point scanned{};
    rclcpp::Subscription<Scan>::SharedPtr lidar;
    Clock::time_point received{};
    rclcpp::Publisher<Cmd>::SharedPtr out;
    rclcpp::Subscription<Path>::SharedPtr paths;
    rclcpp::TimerBase::SharedPtr timer;
    Adapter():Located("control"){
        lidar=create_subscription<Scan>("/lidar",rclcpp::SensorDataQoS(),[this](Scan::ConstSharedPtr scan){
            double closest=scan->range_max;
            bool valid_ray=false;
            for(double r:scan->ranges){
                if(!(r>=scan->range_min)||r<=0)continue;
                closest=std::min(closest,r);
                valid_ray=true;
            }
            if(valid_ray&&closest>0){
                scanned=Clock::now();
                clearance=closest;
            }
        });
        out=create_publisher<Cmd>("/cmd_vel",2);
        paths=create_subscription<Path>("/path",2,[this](Path::ConstSharedPtr m){
            route.clear();if(m->header.frame_id!=frame)return;
            for(auto& s:m->poses)route.push_back({s.pose.position.x,s.pose.position.y});
            received=Clock::now();
        });
        timer=create_wall_timer(100ms,[this](){
            Cmd cmd;
            if(fresh()&&Clock::now()-scanned<500ms&&Clock::now()-received<1s){
                auto [v,w]=nav::follow(robot,route,clearance);
                cmd.linear.x=v;cmd.angular.z=w;
            }
            out->publish(cmd);
        });
    }
};
