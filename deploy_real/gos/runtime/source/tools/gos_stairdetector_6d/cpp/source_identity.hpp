#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace gos6d {
enum class SourceIdentityObservation {Pinned,Unchanged,Changed,Rejected};

// A WORLD-coordinate source may stop briefly, but it may not silently restart.
// There is deliberately no reset: a different publisher requires a new process.
class SourceIdentityGuard {
 public:
  SourceIdentityObservation observe(const std::uint8_t* bytes,std::size_t size){
    if(failed())return SourceIdentityObservation::Rejected;
    if(!valid(bytes,size)){block("source_gid_invalid");return SourceIdentityObservation::Rejected;}
    if(!pinned()){
      std::copy(bytes,bytes+size,gid_.begin());size_=size;
      return SourceIdentityObservation::Pinned;
    }
    if(matches(bytes,size))return SourceIdentityObservation::Unchanged;
    block("source_gid_changed");return SourceIdentityObservation::Changed;
  }
  bool pinned()const{return size_!=0;}
  bool failed()const{return !reason_.empty();}
  const char* reason()const{return reason_.c_str();}
  bool matches(const std::uint8_t* bytes,std::size_t size)const{
    return !failed()&&pinned()&&valid(bytes,size)&&size==size_&&std::memcmp(gid_.data(),bytes,size)==0;
  }
  void block(const char* reason="source_identity_failed"){
    if(!failed())reason_=reason&&*reason?reason:"source_identity_failed";
  }
 private:
  static bool valid(const std::uint8_t* bytes,std::size_t size){
    return bytes&&size>0&&size<=64&&std::any_of(bytes,bytes+size,[](std::uint8_t byte){return byte!=0;});
  }
  std::array<std::uint8_t,64> gid_{};
  std::size_t size_=0;
  std::string reason_;
};
}
