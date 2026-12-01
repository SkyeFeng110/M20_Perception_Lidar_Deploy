#pragma once
#include "trained_execution_contract.hpp"
#include <string>
#include <sstream>
#include <cmath>
#include <stdexcept>
namespace m20 { template<class Getter> void ValidateTrainedModel(Getter get) {
if(get("base_link_name")!="base_link") throw std::runtime_error("Model metadata differs: base_link_name");
if(get("joint_names")!="fl_hipx_joint,fl_hipy_joint,fl_knee_joint,fr_hipx_joint,fr_hipy_joint,fr_knee_joint,hl_hipx_joint,hl_hipy_joint,hl_knee_joint,hr_hipx_joint,hr_hipy_joint,hr_knee_joint,fl_wheel_joint,fr_wheel_joint,hl_wheel_joint,hr_wheel_joint") throw std::runtime_error("Model metadata differs: joint_names");
if(get("m20_feature_contract")!="v11_signed_edges_v2") throw std::runtime_error("Model metadata differs: m20_feature_contract");
{const auto expected=trained::default_policy; std::istringstream stream(get("default_joint_pos")); std::string item; size_t i=0;
while(std::getline(stream,item,',')){size_t used=0;float v=std::stof(item,&used);
if(used!=item.size()||i>=expected.size()||!std::isfinite(v)||std::abs(v-expected[i])>1e-5f)
throw std::runtime_error("Model numeric metadata differs: default_joint_pos");++i;}
if(i!=expected.size())throw std::runtime_error("Missing numeric metadata: default_joint_pos");}
{const auto expected=std::array<float,16>{80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,80.000000000f,0.000000000f,0.000000000f,0.000000000f,0.000000000f}; std::istringstream stream(get("joint_stiffness")); std::string item; size_t i=0;
while(std::getline(stream,item,',')){size_t used=0;float v=std::stof(item,&used);
if(used!=item.size()||i>=expected.size()||!std::isfinite(v)||std::abs(v-expected[i])>1e-5f)
throw std::runtime_error("Model numeric metadata differs: joint_stiffness");++i;}
if(i!=expected.size())throw std::runtime_error("Missing numeric metadata: joint_stiffness");}
{const auto expected=std::array<float,16>{2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,2.000000000f,0.600000000f,0.600000000f,0.600000000f,0.600000000f}; std::istringstream stream(get("joint_damping")); std::string item; size_t i=0;
while(std::getline(stream,item,',')){size_t used=0;float v=std::stof(item,&used);
if(used!=item.size()||i>=expected.size()||!std::isfinite(v)||std::abs(v-expected[i])>1e-5f)
throw std::runtime_error("Model numeric metadata differs: joint_damping");++i;}
if(i!=expected.size())throw std::runtime_error("Missing numeric metadata: joint_damping");}
{const auto expected=std::array<float,16>{0.125000000f,0.250000000f,0.250000000f,0.125000000f,0.250000000f,0.250000000f,0.125000000f,0.250000000f,0.250000000f,0.125000000f,0.250000000f,0.250000000f,5.000000000f,5.000000000f,5.000000000f,5.000000000f}; std::istringstream stream(get("action_scale")); std::string item; size_t i=0;
while(std::getline(stream,item,',')){size_t used=0;float v=std::stof(item,&used);
if(used!=item.size()||i>=expected.size()||!std::isfinite(v)||std::abs(v-expected[i])>1e-5f)
throw std::runtime_error("Model numeric metadata differs: action_scale");++i;}
if(i!=expected.size())throw std::runtime_error("Missing numeric metadata: action_scale");}
}}
