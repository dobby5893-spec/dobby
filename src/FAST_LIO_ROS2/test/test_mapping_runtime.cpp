#include "mapping_runtime.hpp"
#include "estimator_guard.hpp"
#include "async_display.hpp"
#include <future>
#include <vector>
#include <iostream>
int main() {
    using Worker=mapping_runtime::AsyncDisplay<int,std::vector<int>>;
    std::promise<void> entered,resume,done;
    auto gate=resume.get_future().share();
    {
        Worker display([&](int value,Worker & worker) {
            if(value==1){entered.set_value();gate.wait();}
            worker.complete(std::make_shared<const std::vector<int>>(16,value));
            if(value==3)done.set_value();
        });
        display.submit(std::make_unique<int>(1));
        entered.get_future().wait();
        const bool initial=display.submit(std::make_unique<int>(2));
        const bool replaced=display.submit(std::make_unique<int>(3));
        resume.set_value();
        if(initial || !replaced)return 6;
        if(done.get_future().wait_for(std::chrono::seconds(2))!=std::future_status::ready)return 7;
        const auto result=display.snapshot();
        if(!result || *result!=std::vector<int>(16,3))return 8;
    }
    mapping_runtime::ScanQueue<int> q;
    q.push(1,10.,.1,false);
    q.push(2,11.,.2,false);
    q.pushed=true;q.end=10.1;q.mean=.1;q.samples=12;
    if(!q.push(3,1.,.3,true) || q.pushed || q.end || q.mean || q.samples)return 1;
    if(q.lidar_buffer.size()!=1 || q.time_buffer.size()!=1 ||
       q.lidar_buffer.front()!=3 || q.time_buffer.front()!=1. || q.pop()!=.3)return 2;
    if(!q.time_buffer.empty() || !q.lidar_buffer.empty())return 3;
    mapping_runtime::TimingRing ring;
    for(int i=0;i<1500011;++i)ring.append({double(i)});
    if(ring.size!=ring.capacity)return 4;
    for(size_t i=0;i<ring.size;++i)if(ring.at(i)[0]!=1500011-ring.capacity+i)return 5;
    mapping_runtime::StillWindow window;
    for(int i=0;i<80;++i)
        if(window.add(.01*i,{0,0,9.81,0,.4,0}))return 9;
    for(int i=80;i<120;++i)
        if(window.add(.01*i,{0,0,9.81,0,0,0}))return 10;
    if(window.add(1.2,{0,0,15.,0,0,0}) || window.count)return 11;
    for(int i=121;i<=180;++i)
        if(window.add(.01*i,{0,0,9.81,0,0,0}))return 12;
    if(!window.add(1.82,{0,0,9.81,0,0,0}))return 13;
    window={};
    for(int i=0;i<80;++i){
        const double sign=(i%2)?1.:-1.;
        if(window.add(.01*i,{.5*sign,0,9.81+sign,.04*sign,0,0}) && i<60)return 18;
    }
    if(!window.add(.80,{0,0,9.81,0,0,0}))return 19;
    window={};
    if(window.add(.82,{0,0,11.31,0,0,0}) || window.count)return 21;
    for(int i=0;i<100;++i)
        if(window.add(.01*i,{0,0,(i/10)%2?11.:8.6,0,0,0}))return 20;
    mapping_runtime::EstimateGuard g;
    if(g.valid(18.,0.,.1)||g.valid(0.,2.,.1)||g.valid(NAN,0.,.1))return 14;
    for(int i=0;i<4;++i)if(g.lost(false))return 15;
    if(!g.lost(false)||g.lost(true))return 16;
    if(!g.canRestart(false,1)||g.canRestart(false,2)||g.canRestart(true,0))return 17;
    return 0;
}
