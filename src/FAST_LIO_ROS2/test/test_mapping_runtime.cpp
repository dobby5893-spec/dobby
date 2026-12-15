#include "mapping_runtime.hpp"
#include <iostream>
int main() {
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
    return 0;
}
