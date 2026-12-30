#include "nav.hpp"
#include <fstream>
#include <string>
#include <random>
#include <cassert>
#include <array>
#include <iostream>
using namespace nav;
struct Disk {Point p;double radius;};
// Fixed-width frames have explicit little-endian keys. 4000 means no hit.
// Keeping scan I/O separate leaves the control loop independent of training.
struct ScanRecord {
    std::array<unsigned char, 364> bytes{};
    void put(int slot, int value) {
        bytes[2 * slot] = static_cast<unsigned char>(value & 255);
        bytes[2 * slot + 1] = static_cast<unsigned char>(value >> 8);
    }
};

int main(int argc,char** argv){
    bool stress=argc==2 && std::string(argv[1])=="--stress";
    if (argc > 1 && !stress) {
        std::cerr << "Usage: simulate [--stress]\n";
        return 2;
    }
    Grid test(5,1);
    assert(test.at({-2.51,0})==-1);
    assert(test.plan({0,0},{4,0}).empty());
    test.data[13]=test.data[17]=100;
    assert(test.plan({0,0},{1,1}).size()>2);
    for(int i=0;i<5;i++)test.data[5*i+3]=100;
    assert(test.plan({0,0},{2,0}).empty());
    assert(follow({},{}).first==0);
    assert(follow({},{{0,0}}).first==0);
    Grid scan(11,.1),world(21,.1);
    scan.ray(0,.4,1);scan.inflate(.3);
    world.fuse(scan,{{0,0},1.570796327});
    assert(world.data[world.at({0,.4})]==100);
    std::ofstream events("events.csv"),layout("disks.csv");
    std::ofstream plans("plans.csv");
    plans<<"run,tick,start_cost,goal_cost,waypoints\n";
    events<<"run,tick,x,y,yaw,v,w,range_m,front_m,remaining_m,status\n";
    layout<<"run,x,y,radius\n";
    std::ofstream projection("projection.csv");
    projection<<"run,tick,arc_m,straight_m,first_m\n";
    std::ofstream scans("lidar.bin", std::ios::binary);
    scans.write("NTS1", 4);
    for(int run=stress?150:0;run<(stress?200:150);run++){
        if(run>=100 && run<125)continue; // exclude tuning layouts
        std::mt19937 rng(1300+run);
        auto jitter=[&](){return double(rng())/rng.max()*2-1;};
        std::vector<Disk> scene;
        for(int k=-2;k<=2;k++){
            for(double y:{jitter()*1.25,3+jitter(),-3+jitter()}){
                Disk d{{2.35*k+.3*jitter(),y},.55+.23*jitter()};
                scene.push_back(d);
                layout<<run<<','<<d.p.x<<','<<y<<','<<d.radius<<'\n';
            }
        }
        Grid map(201,.1);
        Pose bot{{-7,0},0};
        Point goal{7,0};
        Route route;
        Grid local(161,.05);
        Route hits;
        hits.reserve(180);
        ScanRecord record;
        record.put(0,run);
        for(int t=0;t<=500;t++){
            record.put(1,t);
            if(t%5==0) std::fill(local.data.begin(),local.data.end(),int8_t(-1));
            double nearest=4,front=4;
            hits.clear();
            for(int i=-90;i<90;i++){
                double angle=i*.03490658504,dx=cos(angle+bot.yaw),dy=sin(angle+bot.yaw),r=4;
                for(auto d:scene){
                    double x=d.p.x-bot.p.x,y=d.p.y-bot.p.y;
                    double dot=x*dx+y*dy,cross=x*dy-y*dx;
                    if(dot>0&&std::abs(cross)<d.radius)
                        r=std::min(r,dot-sqrt(d.radius*d.radius-cross*cross));
                }
                record.put(i+92, std::clamp(int(std::round(1000*r)), 0, 4000));
                if(r<4)hits.push_back({r*cos(angle),r*sin(angle)});
                nearest=std::min(nearest,r);
                if(abs(i)<=12)front=std::min(front,r);
                if(t%5==0)local.ray(angle,r,4);
            }
            scans.write(reinterpret_cast<const char*>(record.bytes.data()), record.bytes.size());
            if(t%5==0){
                local.inflate(.9);
                map.fuse(local,bot);
                route=map.plan(bot.p,goal);
                plans<<run<<','<<t<<','<<int(map.data.at(map.at(bot.p)))<<','
                     <<int(map.data.at(map.at(goal)))<<','<<route.size()<<'\n';
            }
            auto [v,w]=follow(bot,route,nearest);
            // Extrapolate current command against current scan only.
            double arc=4,straight=4,first=4;
            Point projected{};
            for(int j=0;j<10;j++){
                projected.x+=.1*v*cos(.1*j*w);
                projected.y+=.1*v*sin(.1*j*w);
                for(auto hit:hits){
                    arc=std::min(arc,dist(projected,hit));
                    straight=std::min(straight,dist({.1*(j+1)*v,0},hit));
                }
                if(j==0)first=arc;
            }
            projection<<run<<','<<t<<','<<arc<<','<<straight<<','<<first<<'\n';
            double left=dist(bot.p,goal);
            const char* state=nearest<=.23?"contact":left<.18?"arrived":t==500?"timeout":"moving";
            events<<run<<','<<t<<','<<bot.p.x<<','<<bot.p.y<<','<<bot.yaw<<','<<v<<','<<w<<','<<nearest<<','<<front<<','<<left<<','<<state<<'\n';
            if(*state!='m')break;
            bot.p.x+=.1*v*cos(bot.yaw);bot.p.y+=.1*v*sin(bot.yaw);bot.yaw+=.1*w;
        }
    }
    scans.close();
    projection.close();events.close();layout.close();plans.close();
    return scans && events && layout && plans && projection ? 0 : 1;
}
