#pragma once
#include "registration_core.hpp"
#include "timing_trace.hpp"

namespace gos6d {
inline TimingRow registration_pair_row(const RegistrationCore& core,double decision_mono) {
 auto r=TimingTrace::row();r.v[Kind]=RegistrationPairDecision;r.v[Mono]=decision_mono;
 if(core.selected_cloud){const auto& c=*core.selected_cloud;r.v[Stamp]=c.stamp;r.v[Receipt]=c.receipt_mono;
  if(c.source_stamp){r.v[CloudStampSec]=c.source_stamp->sec;r.v[CloudStampNanosec]=c.source_stamp->nanosec;}}
 if(core.selected_odom){const auto& o=*core.selected_odom;r.v[OdomStamp]=o.stamp;r.v[OdomReceipt]=o.receipt_mono;
  if(o.source_stamp){r.v[OdomStampSec]=o.source_stamp->sec;r.v[OdomStampNanosec]=o.source_stamp->nanosec;}}
 r.v[PairDelta]=core.selected_pair_delta;
 if(core.selected_cloud&&core.selected_odom&&std::isfinite(core.selected_cloud->receipt_mono)&&std::isfinite(core.selected_odom->receipt_mono)){
  r.v[PairReady]=std::max(core.selected_cloud->receipt_mono,core.selected_odom->receipt_mono);
  r.v[PairReadyWait]=decision_mono-r.v[PairReady];}
 return r;
}
inline TimingRow registration_receipt_row(const RegistrationStamp& stamp,double receipt_mono,bool odom) {
 auto r=TimingTrace::row();r.v[Kind]=odom?RegistrationOdomReceipt:RegistrationCloudIdentity;
 r.v[Mono]=receipt_mono;r.v[SourceSeq]=stamp.sec;r.v[PublishSeq]=stamp.nanosec;return r;
}
inline TimingRow registration_publish_row(const TimingRow& pair,RegistrationTimingKind kind,double begin,double end) {
 auto r=TimingTrace::row();r.v[Kind]=kind;r.v[Mono]=begin;r.v[BoundaryEnd]=end;r.v[Compute]=end-begin;
 for(auto slot:{CloudStampSec,CloudStampNanosec,OdomStampSec,OdomStampNanosec})r.v[slot]=pair.v[slot];
 return r;
}
struct RegistrationExecutorTrace {
 double start=0,source_total=0,source_max=0,output_total=0,output_max=0,last_start=0,last_source_end=0,last_end=0;
 std::uint64_t passes=0;
 void observe(double begin,double source_end,double end){
  if(!passes)start=begin;++passes;source_total+=source_end-begin;source_max=std::max(source_max,source_end-begin);
  output_total+=end-source_end;output_max=std::max(output_max,end-source_end);
  last_start=begin;last_source_end=source_end;last_end=end;
 }
 TimingRow row()const{
  auto r=TimingTrace::row();r.v[Kind]=RegistrationExecutorWindow;r.v[Mono]=start;r.v[BoundaryEnd]=last_end;
  r.v[ExecutorSourceTotal]=source_total;r.v[ExecutorSourceMax]=source_max;r.v[ExecutorOutputTotal]=output_total;
  r.v[ExecutorOutputMax]=output_max;r.v[ExecutorPasses]=passes;r.v[ExecutorSourceLastStart]=last_start;
  r.v[ExecutorSourceLastEnd]=last_source_end;r.v[ExecutorOutputLastEnd]=last_end;return r;
 }
};
}
