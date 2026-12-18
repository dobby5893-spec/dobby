#pragma once
#include <array>
#include <cmath>
#include <cstddef>

namespace mapping_runtime {
struct StillWindow {
    using Sample=std::array<double,6>;
    double begin{},end{};
    size_t count{};
    Sample mean{},m2{};
    static double norm(const Sample &v,int k) {
        return std::sqrt(v[k]*v[k]+v[k+1]*v[k+1]+v[k+2]*v[k+2]);
    }
    double variance(int k)const {return count>1?(m2[k]+m2[k+1]+m2[k+2])/(count-1):0.;}
    bool add(double t,const Sample &v) {
        if(count && (t<=end || t-end>.05))*this={};
        const double g=norm(v,0),w=norm(v,3);
        if(!std::isfinite(t) || !(g>=8.3 && g<=11.3 && w<=.25)){*this={};return false;}
        if(!count)begin=t;
        end=t;++count;
        for(int i=0;i<6;++i){
            const double d=v[i]-mean[i];mean[i]+=d/count;m2[i]+=d*(v[i]-mean[i]);
        }
        if(count>=10 && (variance(0)>.36 || variance(3)>.0064)){*this={};return false;}
        if(end-begin<.6 || count<40)return false;
        if(norm(mean,3)>.06 || std::abs(norm(mean,0)-9.81)>.6){*this={};return false;}
        return true;
    }
};
struct EstimateGuard {
    unsigned misses=0;
    static bool canRestart(bool published,unsigned attempts){return !published && attempts<2;}
    static bool valid(double speed,double distance,double dt) {
        return std::isfinite(speed) && std::isfinite(distance) && std::isfinite(dt) &&
            dt>0 && speed<=5. && distance<=.25+5.*dt;
    }
    bool lost(bool matched){if(matched)misses=0;else ++misses;return misses>=5;}
};
}
