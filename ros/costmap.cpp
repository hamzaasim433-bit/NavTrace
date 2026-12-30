#include "bridge.hpp"
struct Adapter: rclcpp::Node {
    rclcpp::Publisher<Map>::SharedPtr out;
    rclcpp::Subscription<Scan>::SharedPtr sub;
    Adapter():Node("costmap"){
        out=create_publisher<Map>("/costmap",2);
        sub=create_subscription<Scan>("/lidar",rclcpp::SensorDataQoS(),[this](Scan::ConstSharedPtr m){
            nav::Grid g(401,.05);
            if(!std::isfinite(m->angle_min+m->angle_increment)||!(m->range_max>0))return;
            bool observed=false;
            for(size_t i=0;i<m->ranges.size();i++){
                double r=m->ranges[i];
                if(!(r>=m->range_min)||r<=0)continue;
                if(std::isfinite(r)&&r>m->range_max)continue;
                observed=true;
                g.ray(m->angle_min+double(i)*m->angle_increment,r,std::min(10.,double(m->range_max)));
            }
            if(!observed)return;
            g.inflate(.9);out->publish(message(g,m->header));
        });
    }
};
