#include "bridge.hpp"
struct Adapter:Located {
    Goal::ConstSharedPtr goal;
    Map::ConstSharedPtr map;
    Clock::time_point received{};
    rclcpp::Publisher<Path>::SharedPtr out;
    rclcpp::Subscription<Map>::SharedPtr grids;
    rclcpp::Subscription<Goal>::SharedPtr goals;
    Adapter():Located("planner"){
        out=create_publisher<Path>("/path",2);
        goals=create_subscription<Goal>("/goal_point",5,[this](Goal::ConstSharedPtr m){goal=m;plan();});
        grids=create_subscription<Map>("/map",2,[this](Map::ConstSharedPtr m){
            map=m;received=Clock::now();plan();
        });
    }
    void plan(){
        if(!goal)return;
        Path path;path.header.frame_id=frame;path.header.stamp=now();
        if(map&&valid(*map)&&fresh()&&Clock::now()-received<1s&&map->header.frame_id==frame
            &&(goal->header.frame_id.empty()||goal->header.frame_id==frame)
            &&std::isfinite(goal->point.x+goal->point.y)&&std::abs(goal->point.x)<51&&std::abs(goal->point.y)<51){
            nav::Grid g(map->info.width,map->info.resolution);g.data=map->data;
            for(auto p:g.plan(robot.p,{goal->point.x,goal->point.y})){
                geometry_msgs::msg::PoseStamped s;s.header=path.header;s.pose.orientation.w=1;
                s.pose.position.x=p.x;s.pose.position.y=p.y;path.poses.push_back(s);
            }
        }
        out->publish(path);
    }
};
