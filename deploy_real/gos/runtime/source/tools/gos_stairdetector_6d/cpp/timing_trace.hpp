#pragma once
// Single-writer bounded scalar trace. No per-frame formatting, flush or point data.
#include <array>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <unistd.h>
namespace gos6d {
// Optional observations only. Identity, time, geometry and quality guards never use this switch.
inline bool extra_diagnostics_enabled(){const char* value=std::getenv("M20_EXTRA_DIAGNOSTICS");if(!value)return false;if(std::strcmp(value,"0")==0)return false;if(std::strcmp(value,"1")==0)return true;throw std::invalid_argument("M20_EXTRA_DIAGNOSTICS must be 0 or 1");}

enum TimingField { Wall,Mono,Stamp,Receipt,PairDelta,QueueBefore,QueueAfter,OdomDepth,
 Age,Wait,Compute,PublishGap,Lateness,Skipped,SourceSeq,PublishSeq,Valid,
 IngestAge,InputBytes,InputLines,DroppedStale,DroppedSuperseded,Kind,Extra,TimingFields };
enum RegistrationTimingKind { RegistrationCloudIdentity=4,RegistrationOdomReceipt=5,
 RegistrationPairDecision=6,RegistrationExecutorWindow=7,RegistrationPublishOdom=8,
 RegistrationPublishTransform=9,RegistrationPublishCloud=10,RegistrationPublishScan=11 };
// Only the new registration kinds assign these slots the meanings below.
enum RegistrationTimingField {
 CloudStampSec=SourceSeq,CloudStampNanosec=PublishSeq,OdomStampSec=InputBytes,
 OdomStampNanosec=InputLines,OdomReceipt=IngestAge,PairReady=Extra,PairReadyWait=Wait,
 OdomStamp=PublishGap,BoundaryEnd=Extra,ExecutorSourceTotal=Compute,
 ExecutorSourceMax=Lateness,ExecutorOutputTotal=Wait,ExecutorOutputMax=PublishGap,
 ExecutorPasses=InputLines,ExecutorSourceLastStart=Receipt,
 ExecutorSourceLastEnd=PairDelta,ExecutorOutputLastEnd=Stamp
};
struct TimingRow {std::uint64_t begin=0;std::array<double,TimingFields> v{};char reason[40]{};std::uint64_t end=0;};
struct TimingHeader {std::uint64_t magic=0x4d323054494d4531ULL,version=1,row_size=sizeof(TimingRow),capacity=8192,written=0;};
class TimingTrace {
 void* mapping_=MAP_FAILED;std::size_t bytes_=0;int fd_=-1;
 public:
 TimingTrace(const std::string& path,bool enabled) {
  if(!enabled)return;bytes_=sizeof(TimingHeader)+8192*sizeof(TimingRow);
  fd_=::open(path.c_str(),O_RDWR|O_CREAT|O_EXCL,0600);
  if(fd_<0)throw std::runtime_error("timing trace exclusive open");
  if(ftruncate(fd_,bytes_)!=0){close(fd_);throw std::runtime_error("timing trace size");}
  mapping_=mmap(nullptr,bytes_,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0);
  if(mapping_==MAP_FAILED){close(fd_);throw std::runtime_error("timing trace mmap");}
  *static_cast<TimingHeader*>(mapping_)=TimingHeader{};
 }
 TimingTrace(const TimingTrace&)=delete;TimingTrace& operator=(const TimingTrace&)=delete;
 ~TimingTrace(){if(mapping_!=MAP_FAILED)munmap(mapping_,bytes_);if(fd_>=0)close(fd_);}
 bool enabled()const{return mapping_!=MAP_FAILED;}
 static TimingRow row(){TimingRow r;r.v.fill(std::numeric_limits<double>::quiet_NaN());return r;}
 void put(TimingRow r,const std::string& reason) {
  if(mapping_==MAP_FAILED)return;auto*h=static_cast<TimingHeader*>(mapping_);auto seq=h->written+1;
  auto*rows=reinterpret_cast<TimingRow*>(static_cast<char*>(mapping_)+sizeof(TimingHeader));
  auto&dst=rows[(seq-1)%h->capacity];__atomic_store_n(&dst.begin,0,__ATOMIC_RELEASE);__atomic_thread_fence(__ATOMIC_SEQ_CST);
  dst.v=r.v;std::memset(dst.reason,0,sizeof(dst.reason));std::memcpy(dst.reason,reason.data(),std::min(reason.size(),sizeof(dst.reason)-1));
  __atomic_store_n(&dst.end,seq,__ATOMIC_RELEASE);__atomic_store_n(&dst.begin,seq,__ATOMIC_RELEASE);__atomic_store_n(&h->written,seq,__ATOMIC_RELEASE);
 }
};
// A late tick advances to a future absolute deadline; never emit catch-up bursts.
struct Cadence {
 double next,period,lateness=0;std::uint64_t skipped=0;bool absolute;
 Cadence(double start,double p,bool a):next(start),period(p),absolute(a){}
 bool due(double now){if(now<next)return false;lateness=now-next;if(absolute){auto slots=std::uint64_t(std::floor(lateness/period))+1;next+=slots*period;skipped+=slots-1;if(next-now<period*.5){next+=period;++skipped;}}else next=now+period;return true;}
};
}
