#include "bridge.hpp"
struct Adapter:Located {
    nav::Grid world{1001,.1};
    nav::Point last;
    Clock::time_point updated{};
    rclcpp::Publisher<Map>::SharedPtr out;
    rclcpp::Subscription<Map>::SharedPtr sub;
    Adapter():Located("map_memory"){
        double spacing=declare_parameter<double>("update_distance",1.5);
        out=create_publisher<Map>("/map",2);
        sub=create_subscription<Map>("/costmap",2,[this,spacing](Map::ConstSharedPtr m){
            if(!fresh()||!valid(*m))return;
            auto elapsed=Clock::now()-updated;
            if(elapsed<150ms||(elapsed<500ms&&nav::dist(robot.p,last)<spacing))return;
            nav::Grid local(m->info.width,m->info.resolution);local.data=m->data;
            world.fuse(local,robot);updated=Clock::now();last=robot.p;
            auto h=m->header;h.frame_id=frame;
            out->publish(message(world,h));
        });
    }
};
