#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <functional>
#include <vector>
#include <utility>
namespace nav {
struct Point { double x=0,y=0; };
struct Pose { Point p; double yaw=0; };
using Route=std::vector<Point>;
inline double dist(Point a,Point b){return std::hypot(a.x-b.x,a.y-b.y);}
struct Grid {
    int n;
    double step;
    std::vector<int8_t> data;
    Grid(int size,double resolution):n(size),step(resolution),data(n*n,-1){}
    int id(int x,int y)const{return x<0||y<0||x>=n||y>=n?-1:y*n+x;}
    int at(Point p)const{
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||
           std::abs(p.x)>step*n||std::abs(p.y)>step*n)return -1;
        return id(int(std::floor(p.x/step+n*.5)),int(std::floor(p.y/step+n*.5)));}
    Point center(int i)const{return {(i%n+.5-n*.5)*step,(i/n+.5-n*.5)*step};}
    void ray(double angle,double range,double limit){
        if(!std::isfinite(angle)||!std::isfinite(limit)||!(range>0)) return;
        const double dx=cos(angle),dy=sin(angle);
        int hit=range<limit?at({dx*range,dy*range}):-1;
        for(double s=0;s<std::min(range,limit);s+=step*.5){
            int i=at({dx*s,dy*s});
            if(i<0)break;
            if(data[i]<0)data[i]=0;
        }
        if(hit>=0)data[hit]=100;
    }
    void inflate(double radius){
        int k=int(ceil(radius/step));
        for(int i=0;i<n*n;++i) if(data[i]==100){
            for(int y=-k;y<=k;y++)for(int x=-k;x<=k;x++){
                int j=id(i%n+x,i/n+y);
                int cost=int(100*(1-std::hypot(x,y)*step/radius));
                if(j>=0&&cost>0&&cost>data[j])data[j]=int8_t(cost);
            }
        }
    }
    void fuse(const Grid& scan,Pose robot){
        double c=cos(robot.yaw),s=sin(robot.yaw);
        std::vector<int8_t> obs(n*n,-1);
        for(int i=0;i<scan.n*scan.n;i++)if(scan.data[i]>=0){
            Point a=scan.center(i);
            int j=at({robot.p.x+c*a.x-s*a.y,robot.p.y+s*a.x+c*a.y});
            if(j>=0)obs[j]=std::max(obs[j],scan.data[i]);
        }
        for(int i=0;i<n*n;i++)if(obs[i]>=0)
            data[i]=std::max(obs[i],int8_t((data[i]*3+obs[i])/4));
    }
    Route plan(Point start,Point goal)const{
        int a=at(start),b=at(goal);
        auto blocked=[&](int i){return i<0||data[i]>=55;};
        if(blocked(a)||blocked(b))return {};
        std::vector<double> g(n*n,1e30);
        std::vector<int> parent(n*n,-1);
        using Entry=std::pair<double,int>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> q;
        g[a]=0;
        q.push({0,a});
        while(!q.empty()){
            auto [f,i]=q.top();q.pop();
            if(f>g[i]+dist(center(i),center(b))/step+1e-7)continue;
            if(i==b){
                Route r{goal};
                for(int j=parent[b];j>=0;j=parent[j])r.push_back(center(j));
                std::reverse(r.begin(),r.end());return r;
            }
            int x=i%n,y=i/n;
            for(int u=-1;u<=1;u++)for(int v=-1;v<=1;v++){
                int j=id(x+u,y+v);
                if(blocked(j)||blocked(id(x+u,y))||blocked(id(x,y+v)))continue;
                double next=g[i]+std::hypot(u,v)*(data[j]<0?1.35:1+data[j]*.065);
                if(next<g[j]){
                    parent[j]=i;g[j]=next;
                    q.push({next+dist(center(j),center(b))/step,j});
                }
            }
        }
        return {};
    }
};
inline std::pair<double,double> follow(Pose robot,const Route& path,double clearance=4){
    if(path.empty()||dist(robot.p,path.back())<.18)return {0,0};
    size_t k=0;
    for(size_t i=1;i<path.size();i++)
        if(dist(robot.p,path[i])<dist(robot.p,path[k]))k=i;
    while(k+1<path.size()&&dist(robot.p,path[k])<.48)++k;
    Point t=path[k];
    double e=std::remainder(atan2(t.y-robot.p.y,t.x-robot.p.x)-robot.yaw,6.28318530718);
    if(std::abs(e)>.7)return {0,std::clamp(2*e,-1.3,1.3)};
    double v=std::min(.85,dist(robot.p,path.back()))*cos(e);
    // Preserve steering authority beside obstacles, even at low forward speeds.
    double w=std::clamp(2*v*sin(e)/std::max(.1,dist(robot.p,t)),-1.3,1.3);
    if(clearance<.65 && std::abs(e)>.25) v*=.25;
    return {v,w};
}
}
