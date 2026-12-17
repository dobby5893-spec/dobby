#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

namespace mapping_runtime {
// One in flight, one pending. No transform, voxel walk, serialization,
// disk IO or middleware call can hold the producer's lock.
template<class Frame, class Cloud>
class AsyncDisplay {
public:
    using Snapshot=std::shared_ptr<const Cloud>;
    template<class Process>
    explicit AsyncDisplay(Process process)
        : worker_([this,process=std::move(process)]() mutable {
            for (;;) {
                std::unique_ptr<const Frame> frame;
                {
                    std::unique_lock<std::mutex> guard(mutex_);
                    ready_.wait(guard,[this]{return stopping_ || pending_;});
                    if(stopping_)return;
                    frame=std::move(pending_);
                }
                process(*frame,*this);
            }
        }) {}
    ~AsyncDisplay() {
        {
            std::lock_guard<std::mutex> guard(mutex_);
            stopping_=true;
        }
        ready_.notify_one();
        worker_.join();
    }
    bool submit(std::unique_ptr<const Frame> frame) {
        {
            std::lock_guard<std::mutex> guard(mutex_);
            frame.swap(pending_);
        }
        ready_.notify_one();
        return bool(frame);
    }
    bool stopping() const {return stopping_.load();}
    void complete(Snapshot cloud) {std::atomic_store(&latest_,std::move(cloud));}
    Snapshot snapshot() const {return std::atomic_load(&latest_);}
private:
    std::mutex mutex_;
    std::condition_variable ready_;
    std::atomic<bool> stopping_{false};
    std::unique_ptr<const Frame> pending_;
    Snapshot latest_;
    std::thread worker_;
};

struct DisplayTiming {
    std::atomic<const char *> stage{"idle"};
    std::atomic<long> voxel{0},snapshot{0},convert{0},publish{0},registration{0};
    std::atomic<unsigned long> completed{0},coalesced{0},errors{0};
    using Clock=std::chrono::steady_clock;
    static long elapsed(Clock::time_point from) {
        return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-from).count();
    }
};
}
