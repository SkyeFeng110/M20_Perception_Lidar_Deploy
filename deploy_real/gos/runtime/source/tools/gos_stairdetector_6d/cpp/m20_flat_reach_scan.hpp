#pragma once
#include "json.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace m20::flat_scan70395 {
inline constexpr int kRows=21,kColumns=9,kSamples=kRows*kColumns;
inline constexpr const char* kContract="m20_flat_reach_grid_v1";
// Grid from env.yaml: x=-.75..1.25, y=-.4...4, spacing=.1 m.
// Use the existing GOS 21x15 model grid; select the same 9 corridor columns
// as flat_reach_action.py. Unknown or expired cells never certify flatness.
template<class Heights,class Stamps>
nlohmann::json FromGrid(const Heights&heights,const Stamps&stamps,double acquisition,double timeout){
 int finite=0;double low=std::numeric_limits<double>::infinity(),high=-low,oldest=acquisition;
 for(int row=0;row<kRows;++row)for(int column=3;column<=11;++column){
  const int index=row*15+column;const double h=heights[index],stamp=stamps[index];
  if(std::isfinite(h)&&std::isfinite(stamp)&&stamp>0&&stamp<=acquisition+.000001&&acquisition-stamp<timeout){
   ++finite;low=std::min(low,h);high=std::max(high,h);oldest=std::min(oldest,stamp);
  }
 }
 const bool complete=finite==kSamples;const float relief=float(high)-float(low);
 return {{"contract",kContract},{"samples",kSamples},{"observed",finite},{"complete",complete},
         {"relief_m",complete?nlohmann::json(relief):nlohmann::json(nullptr)},
         {"flat",complete&&relief<.035f},{"expires_stamp_s",oldest+timeout},
         {"method","existing_model_height_grid_observed_cells"}};
}
struct View{bool available=false,flat=false,complete=false;double deadline=0;};
inline View Read(const nlohmann::json&packet){
 View out;if(!packet.contains("flat_reach_scan"))return out;
 const auto&p=packet.at("flat_reach_scan");
 if(p.at("contract")!=kContract||p.at("samples")!=kSamples||
    !p.at("observed").is_number_integer()||!p.at("complete").is_boolean()||!p.at("flat").is_boolean())
  throw std::runtime_error("flat_reach_scan_shape");
 const int observed=p.at("observed");out.complete=p.at("complete");out.flat=p.at("flat");
 if(observed<0||observed>kSamples||out.complete!=(observed==kSamples))
  throw std::runtime_error("flat_reach_scan_coverage");
 if(out.complete){
  if(!p.at("relief_m").is_number())throw std::runtime_error("flat_reach_scan_relief");
  const double relief=p.at("relief_m");
  if(!std::isfinite(relief)||relief<0||out.flat!=(relief<.035))throw std::runtime_error("flat_reach_scan_relief");
 }else if(out.flat||!p.at("relief_m").is_null())throw std::runtime_error("flat_reach_scan_unknown");
 if(!p.at("expires_stamp_s").is_number())throw std::runtime_error("flat_reach_scan_expiry");
 const double expiry=p.at("expires_stamp_s"),stamp=packet.at("source_stamp_s");
 if(!std::isfinite(expiry)||expiry<=0||expiry>stamp+.300001)throw std::runtime_error("flat_reach_scan_expiry");
 out.deadline=expiry;
 out.available=true;return out;
}
}
