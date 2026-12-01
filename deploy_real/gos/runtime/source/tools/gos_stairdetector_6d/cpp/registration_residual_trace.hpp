#pragma once
#include "registration_core.hpp"

namespace gos6d {
// Diagnostic replay only. Never called to admit a scan or mutate the core.
struct ResidualSample {
    std::size_t index=0;
    Vec source=Vec::Zero(),nearest=Vec::Zero();
    double distance=std::numeric_limits<double>::infinity();
    bool found=false;
};
struct ResidualTrace {
    double p95=std::numeric_limits<double>::infinity();
    std::vector<ResidualSample> samples;
};
inline ResidualTrace trace_residual(const Points& source,const Points& target,
                                    const RegistrationProfile& p){
    ResidualTrace out;
    if(source.empty()||target.empty())return out;
    std::unordered_map<Key,std::vector<std::size_t>,KeyHash> grid;
    for(std::size_t i=0;i<target.size();++i)
        grid[cell<float>(target[i],p.residual_cell)].push_back(i);
    const auto stride=std::max<std::size_t>(1,source.size()/p.residual_sample_count);
    std::vector<double> distances;
    for(std::size_t i=0;i<source.size()&&out.samples.size()<std::size_t(p.residual_sample_count);i+=stride){
        ResidualSample sample;sample.index=i;sample.source=source[i];
        auto k=cell<float>(source[i],p.residual_cell);
        float best=std::numeric_limits<float>::infinity();
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z){
            auto it=grid.find({k.x+x,k.y+y,k.z+z});if(it==grid.end())continue;
            for(auto j:it->second){
                float dx=float(target[j].x())-float(source[i].x());
                float dy=float(target[j].y())-float(source[i].y());
                float dz=float(target[j].z())-float(source[i].z());
                float d=float(float(dx*dx+dy*dy)+dz*dz);
                if(d<best){sample.nearest=target[j];sample.found=true;}
                best=std::min(best,d);
            }
        }
        sample.distance=std::sqrt(best);distances.push_back(sample.distance);
        out.samples.push_back(sample);
    }
    std::sort(distances.begin(),distances.end());
    out.p95=distances[std::size_t(p.residual_quantile*(distances.size()-1))];
    return out;
}
inline Points registration_roi(const Points& points,const Vec& position,const RegistrationProfile& p){
    Points roi;
    for(const auto& x:points){
        float dx=float(x.x())-float(position.x()),dy=float(x.y())-float(position.y()),dz=float(x.z())-float(position.z());
        if(std::abs(dx)<p.roi_xy_m&&std::abs(dy)<p.roi_xy_m&&dz>p.roi_z_min&&dz<p.roi_z_max)roi.push_back(x);
    }
    return roi;
}
}
