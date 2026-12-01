#pragma once
#include "geometry.hpp"
#include <cstring>
namespace gos6d {
inline constexpr const char* point_role_field="m20_point_role_v1";
struct CurrentCloud {Points policy,support,all;bool role_tagged=false;};
// Used by the actual ROS reader and by layout/negative-control fixtures.
template<class Cloud> CurrentCloud decode_current_cloud(const Cloud& cloud,bool require_roles){
    const uint64_t count=uint64_t(cloud.width)*cloud.height;
    if(count>250000||!cloud.point_step||!cloud.height||uint64_t(cloud.row_step)<uint64_t(cloud.width)*cloud.point_step||
       cloud.data.size()<uint64_t(cloud.row_step)*(cloud.height-1)+uint64_t(cloud.width)*cloud.point_step)throw std::invalid_argument("cloud layout");
    std::array<int,3> offsets{-1,-1,-1};int role=-1;
    for(const auto& f:cloud.fields){
        for(int k=0;k<3;++k)if(f.name==std::array<std::string,3>{"x","y","z"}[k]){
            if(f.datatype!=7||f.count!=1||uint64_t(f.offset)+4>cloud.point_step||offsets[k]!=-1)throw std::invalid_argument("cloud fields");offsets[k]=f.offset;
        }
        if(f.name==point_role_field){if(role!=-1||f.datatype!=2||f.count!=1||f.offset>=cloud.point_step)throw std::invalid_argument("point role field");role=f.offset;}
    }
    if(*std::min_element(offsets.begin(),offsets.end())<0)throw std::invalid_argument("missing xyz");
    for(int k=0;k<3;++k){for(int j=0;j<k;++j)if(std::abs(offsets[k]-offsets[j])<4)throw std::invalid_argument("overlapping xyz");
        if(role>=offsets[k]&&role<offsets[k]+4)throw std::invalid_argument("overlapping point role");}
    if(require_roles&&role<0)throw std::invalid_argument("current support role required");
    if(!require_roles&&role>=0)throw std::invalid_argument("unexpected current support role");
    const uint16_t one=1;const bool host_big=*(reinterpret_cast<const uint8_t*>(&one))==0;
    CurrentCloud out;out.role_tagged=role>=0;out.policy.reserve(count);out.support.reserve(count);out.all.reserve(count);
    for(uint32_t row=0;row<cloud.height;++row)for(uint32_t col=0;col<cloud.width;++col){
        const auto* bytes=cloud.data.data()+size_t(row)*cloud.row_step+size_t(col)*cloud.point_step;
        Vec p;for(int k=0;k<3;++k){uint32_t u;std::memcpy(&u,bytes+offsets[k],4);if(cloud.is_bigendian!=host_big)u=__builtin_bswap32(u);float v;std::memcpy(&v,&u,4);p[k]=v;}
        if(!p.allFinite())throw std::invalid_argument("cloud nonfinite");const uint8_t mask=role>=0?bytes[role]:3;
        if(mask<1||mask>3)throw std::invalid_argument("point role value");
        out.all.push_back(p);if(mask&1)out.policy.push_back(p);if(mask&2)out.support.push_back(p);
    }
    return out;
}
}
