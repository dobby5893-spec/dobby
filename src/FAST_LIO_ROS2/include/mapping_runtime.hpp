#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <thread>
#include <algorithm>
#include <utility>

namespace mapping_runtime {
using Clock=std::chrono::steady_clock;
inline int64_t wall_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now().time_since_epoch()).count();
}

// The queue lock is held by the caller. A rollback also invalidates
// a partially assembled scan retained by sync_packages.
template<class Cloud>
struct ScanQueue {
    std::deque<Cloud> lidar_buffer;
    std::deque<double> time_buffer, preprocess;
    bool pushed=false;
    double end=0, mean=0;
    uint64_t samples=0;
    void reset() {
        lidar_buffer.clear();
        time_buffer.clear();
        preprocess.clear();
        pushed=false;
        end=mean=0;
        samples=0;
    }
    bool push(Cloud cloud,double stamp,double cost,bool rollback) {
        const bool reset_needed=rollback || lidar_buffer.size()!=time_buffer.size() ||
            lidar_buffer.size()!=preprocess.size();
        if(reset_needed)reset();
        lidar_buffer.push_back(std::move(cloud));
        time_buffer.push_back(stamp);
        preprocess.push_back(cost);
        return reset_needed;
    }
    double pop() {
        const double cost=preprocess.front();
        lidar_buffer.pop_front();
        time_buffer.pop_front();
        preprocess.pop_front();
        pushed=false;
        return cost;
    }
};

struct TimingRing {
    using Row=std::array<double,11>;
    static constexpr size_t capacity=4096;
    std::array<Row,capacity> rows{};
    size_t head=0, size=0;
    void append(const Row & row) {
        rows[head]=row;
        head=(head+1)%capacity;
        if(size<capacity)++size;
    }
    const Row & at(size_t i) const {return rows[(head+capacity-size+i)%capacity];}
};

// Only the single-thread ROS executor writes stages. The monitor never
// takes a mapping, buffer or tree lock, including during a stalled callback.
struct Health {
    std::atomic<uint64_t> lidar{0},imu{0},empty_lidar{0},empty_imu{0},lag{0},sync{0},odom{0},reset{0};
    std::atomic<size_t> nl{0},ni{0};
    std::atomic<double> l0{0},l1{0},i0{0},i1{0},end{0};
    std::atomic<int64_t> published{wall_ms()},since{wall_ms()};
    std::atomic<const char *> stage{"startup"};
    void enter(const char * name) {since=wall_ms();stage=name;}
    struct Scope {
        Health & h;
        Scope(Health & health,const char * name):h(health){h.enter(name);}
        ~Scope(){h.enter("idle");}
    };
};
}
