#pragma once
// Port of the operator-supplied flat_reach.py / flat_reach_action.py.
// History is normalized executed leg action plus raw wheel action.
#include "trained_execution_contract.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace m20::flat70395 {
inline float Clip(float x,float lo,float hi){return std::max(lo,std::min(hi,x));}
inline constexpr std::array<float,16> scale{
 .125f,.25f,.25f,.125f,.25f,.25f,.125f,.25f,.25f,.125f,.25f,.25f,5.f,5.f,5.f,5.f};
// Hard stops read from the local M20 USD, not the prior deployment's margins.
inline constexpr std::array<float,4> hip_low{-2.582999675f,-2.582999675f,-2.285999955f,-2.285999955f};
inline constexpr std::array<float,4> hip_high{2.285999955f,2.285999955f,2.582999675f,2.582999675f};
inline constexpr std::array<float,4> knee_low{-2.792000030f,-2.792000030f,-2.808999786f,-2.808999786f};
inline constexpr std::array<float,4> knee_high{2.808999786f,2.808999786f,2.792000030f,2.792000030f};
inline float Ceiling(float hip,float knee,float hip_speed,float knee_speed,float direction){
 const float x=.25f*direction*(std::sin(hip)+std::sin(hip+knee));
 const float dx=.25f*direction*(std::cos(hip)*hip_speed+std::cos(hip+knee)*(hip_speed+knee_speed));
 const float predicted=x+.06f*std::max(0.f,dx);
 return .04f-Clip(5.5f*(predicted+.008f),0.f,.24f);
}
inline float LimitHip(float hip,float knee,float direction,float low,float high,float ceiling){
 constexpr float pi=3.14159265358979323846f;
 const float radius=.5f*std::cos(knee/2.f);
 const float phase=direction*(hip+knee/2.f);
 const float min_hip=Clip(-direction*pi/2.f-knee/2.f,low,high);
 const float min_reach=radius*std::sin(direction*(min_hip+knee/2.f));
 ceiling=std::max(ceiling,min_reach);
 if(!(radius*std::sin(phase)>ceiling))return hip;
 const float angle=std::asin(Clip(ceiling/radius,-1.f,1.f));
 const float period=2.f*pi*std::floor((phase-angle)/(2.f*pi));
 const float left=direction*(period+angle)-knee/2.f;
 const float right=direction*(period+pi-angle)-knee/2.f;
 const bool use_left=left>=low&&left<=high&&
  (std::abs(left-hip)<=std::abs(right-hip)||right<low||right>high);
 const float other=right>=low&&right<=high?right:min_hip;
 return use_left?left:other;
}
struct Result{std::array<float,16> target{},history{};};
inline Result Process(const std::array<float,16>&raw,const std::array<float,16>&q,
                      const std::array<float,16>&qd,bool flat){
 Result out;
 for(int i=0;i<16;++i){
  const float action=Clip(raw[i],-trained::action_clip,trained::action_clip);
  out.target[i]=Clip(trained::default_policy[i]+action*scale[i],-100.f,100.f);
  out.history[i]=i<12?(out.target[i]-trained::default_policy[i])/scale[i]:action;
 }
 if(flat)for(int leg=0;leg<4;++leg){
  const int hip=leg*3+1,knee=hip+1;const float direction=leg<2?1.f:-1.f;
  out.target[knee]=Clip(out.target[knee],knee_low[leg],knee_high[leg]);
  out.target[hip]=LimitHip(Clip(out.target[hip],hip_low[leg],hip_high[leg]),out.target[knee],
   direction,hip_low[leg],hip_high[leg],Ceiling(q[hip],q[knee],qd[hip],qd[knee],direction));
  out.history[hip]=(out.target[hip]-trained::default_policy[hip])/scale[hip];
  out.history[knee]=(out.target[knee]-trained::default_policy[knee])/scale[knee];
 }
 return out;
}
}
