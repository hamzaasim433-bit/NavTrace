#include "nav.hpp"
#include <cassert>
#include <iostream>
#include <random>
using namespace nav;

// Independent Dijkstra oracle for binary maps. Free cells cost one per axial step.
double oracle(const Grid& g){
    const int n=g.n;
    std::vector<double> best(n*n,1e6);
    std::vector<bool> done(n*n);
    best[0]=0;
    while(true){
        int a=-1;
        for(int i=0;i<n*n;++i)
            if(!done[i] && best[i]<1e6 && (a<0||best[i]<best[a]))a=i;
        if(a<0)return -1;
        if(a==n*n-1)return best[a];
        done[a]=true;
        for(int b=0;b<n*n;++b){
            int x=b%n,y=b/n,u=a%n,v=a/n;
            if(std::abs(x-u)>1||std::abs(y-v)>1)continue;
            if(g.data[b]||g.data[y*n+u]||g.data[v*n+x])continue;
            best[b]=std::min(best[b],best[a]+std::hypot(x-u,y-v));
        }
    }
}
int main(){
    std::mt19937 rng(431);
    int reachable=0;
    for(int trial=0;trial<500;trial++){
        Grid g(9,1);
        for(auto& cell:g.data)cell=rng()%100<30?100:0;
        g.data.front()=g.data.back()=0;
        auto route=g.plan(g.center(0),g.center(80));
        double expected=oracle(g);
        if(expected<0){assert(route.empty());continue;}
        ++reachable;
        assert(!route.empty()&&g.at(route.front())==0&&g.at(route.back())==80);
        double length=0;
        for(size_t i=1;i<route.size();i++){
            auto a=route[i-1],b=route[i];
            assert(dist(a,b)<=1.415 && g.data.at(g.at(b))==0);
            assert(!g.data.at(g.at({a.x,b.y}))&&!g.data.at(g.at({b.x,a.y})));
            length+=dist(a,b);
        }
        assert(std::abs(length-expected)<1e-7);
    }
    // Compare the reused kernel with a direct distance field. Cross grid
    // resolutions and change radii to catch accidental reuse of stale costs.
    for (double step : {.05, .1, .05}) {
        for (double radius : {.9, .45, .9}) {
            Grid grid(41,step);
            grid.data[0] = grid.data[840] = 100;
            grid.inflate(radius);
            for (int i=0; i<41*41; ++i) {
                int x=i%41, y=i/41;
                double nearest=std::min(std::hypot(x,y),std::hypot(x-20,y-20));
                int expected=int(100*(1-nearest*step/radius));
                assert(grid.data[i]==(expected>0 ? expected : -1));
            }
        }
    }
    Grid g(21,.1);
    assert(g.at({NAN,0})==-1 && g.at({1e100,0})==-1);
    g.ray(NAN,1,2);
    g.ray(0,NAN,2);
    for(auto v:g.data)assert(v==-1);
    g.data[g.at({0,0})]=55;
    assert(g.plan({0,0},{.5,.5}).empty());
    for(int i=-320;i<=320;i++){
        auto [v,w]=follow({{0,0},i*.01},{{1,0}});
        assert(v>=0 && v<=.85 && std::abs(w)<=1.3);
    }
    std::cout<<"500 binary maps matched Dijkstra. Reachable: "<<reachable<<"\n";
}
