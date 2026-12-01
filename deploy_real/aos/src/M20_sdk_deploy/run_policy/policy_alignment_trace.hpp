#pragma once
// Diagnostic only: fixed queue, nonblocking producers, formatting/disk on one
// low priority worker. Loss never changes commands; it invalidates the capture.
#include "json.hpp"
#include "v11_source_identity.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <memory>
#include <stdexcept>
#include <sys/resource.h>
#include <sys/statvfs.h>
#include <thread>
#include <unistd.h>

namespace m20 { namespace alignment {
inline double mono(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
inline double wall(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
enum class Kind { Packet, Inference, Publish, Decision };
struct Event {
    Kind kind=Kind::Packet;
    v11::SourceIdentity source{};
    v11::ObservationLease lease{};
    std::uint64_t inference_id=0,policy_episode=0,update_revision=0,wire_size=0,snapshot_revision=0,admitted_fault_generation=0;
    v11::CommitResult guard{};
    bool observation_valid=false,unique_publisher=false,policy_guarded=false;
    char contract[96]{};
    double publish_begin_mono_s=0,publish_duration_s=0;
    double mono_s=0,wall_s=0,infer_start_s=0,infer_end_s=0,deadline_s=0;
    bool accepted=false,observation_built=false,inferred=false,action_ready=false,wheel_stop_enabled=false;
    std::array<float,6> received_6d{};
    std::array<float,63> obs63{};
    std::array<float,16> raw_action{},processed_action{},q_policy{},qd_policy{};
    bool flat_scan_available=false,flat_terrain=false;
    // Actual DDS array order; each row: kp,position,kd,velocity,torque.
    std::array<float,80> command{};
    std::array<float,16> hardware_dir{},hardware_offset{},action_scale{},default_pos{};
    std::array<int,16> policy_index_for_robot{};
    char reason[96]{};
    char wire[16385]{};
};
inline void reason(Event&e,const std::string&s){std::memcpy(e.reason,s.data(),std::min(s.size(),sizeof(e.reason)-1));}
inline nlohmann::json encode(const Event&e){
    using J=nlohmann::json;
    J j={{"schema",1},{"mono_s",e.mono_s},{"wall_s",e.wall_s},
         {"inference_id",e.inference_id},{"epoch",e.source.epoch.data()},
         {"source_seq",e.source.source_seq},{"publish_seq",e.source.publish_seq},
         {"source_stamp_s",e.source.source_stamp_s},{"receipt_mono_s",e.source.receipt_mono_s},
         {"reason",e.reason}};
    j["policy_guarded"]=e.policy_guarded;j["admitted_fault_generation"]=e.admitted_fault_generation;
    j["guarded_store_revision"]=e.guard.store_revision;
    j["guard_mono_s"]=e.guard.guard_mono_s;
    j["guard_fault_generation"]=e.guard.fault_generation;
    j["guard_status"]=int(e.guard.status);
    if(e.kind==Kind::Packet){
        j["event"]="gos_packet_received";j["accepted"]=e.accepted;
        j["update_revision"]=e.update_revision;j["unique_publisher"]=e.unique_publisher;
        j["contract"]=e.contract;j["wire_size"]=e.wire_size;j["snapshot_revision"]=e.snapshot_revision;
        if(e.wire_size<=16384)j["wire"]=e.wire;
        // Preserve rejected/invalid wire as well; decoding failure is data.
        auto p=J::parse(e.wire,nullptr,false);
        if(p.is_discarded()){j["wire"]=e.wire;j["decode_error"]=true;}else j["packet"]=std::move(p);
    }else if(e.kind==Kind::Inference){
        const auto& l=e.lease;
        j["observation_lease"]={{"wire_schema",l.wire_schema},{"selection",int(l.selection)},
            {"selection_mono_s",l.selection_mono_s},{"selection_budget_s",l.selection_budget_s},
            {"flat_scan_active",l.flat_scan_active},{"flat_scan_deadline_s",l.flat_scan_deadline_s},
            {"health_deadline_s",l.health_deadline_s},{"geometry_deadline_s",l.geometry_deadline_s},{"grace_deadline_s",l.grace_deadline_s},
            {"fault_generation",l.fault_generation},{"store_revision",l.store_revision},
            {"health_source",{{"epoch",l.health_source.epoch.data()},
                {"source_seq",l.health_source.source_seq},{"publish_seq",l.health_source.publish_seq},
                {"source_stamp_s",l.health_source.source_stamp_s},{"receipt_mono_s",l.health_source.receipt_mono_s}}}};
        j["event"]="policy_inference";j["received_6d"]=e.received_6d;
        j["observation_valid"]=e.observation_valid;j["policy_episode"]=e.policy_episode;
        j["observation_built"]=e.observation_built;j["inferred"]=e.inferred;
        j["flat_scan_available"]=e.flat_scan_available;j["flat_terrain"]=e.flat_terrain;
        j["joint_position_policy"]=e.q_policy;j["joint_velocity_policy"]=e.qd_policy;
        j["action_ready"]=e.action_ready;j["wheel_stop_enabled"]=e.wheel_stop_enabled;
        j["action_scale_robot"]=e.action_scale;j["default_position_robot"]=e.default_pos;j["policy_index_for_robot"]=e.policy_index_for_robot;
        j["intended_command_16x5"]=e.command;j["source_deadline_mono_s"]=e.deadline_s;
        j["infer_start_mono_s"]=e.infer_start_s;j["infer_end_mono_s"]=e.infer_end_s;
        if(e.observation_built){j["obs63"]=e.obs63;j["actor_6d"]=std::array<float,6>{e.obs63[57],e.obs63[58],e.obs63[59],e.obs63[60],e.obs63[61],e.obs63[62]};}
        if(e.inferred){j["raw_action16"]=e.raw_action;j["processed_action16"]=e.processed_action;}
    }else if(e.kind==Kind::Publish){
        j["event"]="joint_command_published";j["dds_command_16x5"]=e.command;
        j["publish_begin_mono_s"]=e.publish_begin_mono_s;j["publish_duration_s"]=e.publish_duration_s;
        j["hardware_dir"]=e.hardware_dir;j["hardware_offset"]=e.hardware_offset;
        j["columns"]={"kp","position","kd","velocity","torque"};
    }else {j["event"]="policy_command_decision";j["committed"]=e.accepted;}
    return j;
}
class Journal {
    static constexpr std::size_t capacity=512;
    struct Cell { std::atomic<std::uint64_t> sequence{0};Event event{}; };
    std::unique_ptr<Cell[]> queue_;
    std::atomic<std::uint64_t> enqueue_{0};
    std::uint64_t dequeue_=0; // single consumer only
    std::atomic<bool> stopping_{false},failed_{false};
    std::atomic<std::uint64_t> dropped_{0},submitted_{0};
    std::thread worker_;
    int fd_=-1;
    std::uint64_t written_=0,bytes_=0;
    const std::uint64_t max_bytes_;
    bool append(const std::string&s){
        const char*p=s.data();std::size_t left=s.size();
        while(left){auto n=::write(fd_,p,left);if(n<0&&errno==EINTR)continue;if(n<=0)return false;p+=n;left-=n;}
        return true;
    }
    bool write_line(const nlohmann::json&j){
        auto s=j.dump()+"\n";
        if(bytes_+s.size()>max_bytes_)return false;
        if(!append(s))return false;
        bytes_+=s.size();return true;
    }
    void work() noexcept {
        setpriority(PRIO_PROCESS,0,10); // affects this Linux thread only
        try{
            Event e;
            for(;;){
                bool have=false;
                auto&cell=queue_[dequeue_%capacity];
                if(cell.sequence.load(std::memory_order_acquire)==dequeue_+1){
                    e=cell.event;cell.sequence.store(dequeue_+capacity,std::memory_order_release);++dequeue_;have=true;
                }
                if(have){
                    if(!failed_){if(write_line(encode(e)))++written_;else failed_=true;}
                    else ++dropped_;
                }else if(stopping_)break;
                else std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            // Reserve room for summary even after the data limit is reached.
            if(::fsync(fd_)!=0)failed_=true;
            const auto s=nlohmann::json({{"event","capture_end"},{"submitted",submitted_.load()},
                {"written",written_},{"dropped",dropped_.load()},{"io_or_limit_error",failed_.load()},
                {"complete",!failed_&&dropped_==0}}).dump()+"\n";
            if(!append(s)||::fsync(fd_)!=0){
                failed_=true;
                // An extra terminal row makes the offline checker reject an
                // optimistic footer if its final durability operation failed.
                (void)append("{\"event\":\"capture_error\",\"reason\":\"footer_io\"}\n");
            }
        }catch(...){failed_=true;}
        if(failed_||dropped_)std::fprintf(stderr,"[ALIGNMENT_CAPTURE_INCOMPLETE] dropped=%llu io_or_limit_error=%d\n",(unsigned long long)dropped_.load(),int(failed_.load()));
    }
public:
    explicit Journal(const std::string&path,std::uint64_t max_bytes=256ULL*1024*1024):max_bytes_(max_bytes){
        if(path.empty())return;
        struct statvfs v{};auto parent=std::filesystem::path(path).parent_path();if(parent.empty())parent=".";
        if(statvfs(parent.c_str(),&v)||double(v.f_bavail)*v.f_frsize<max_bytes_+512ULL*1024*1024)
            throw std::runtime_error("alignment capture disk reserve unavailable");
        queue_=std::make_unique<Cell[]>(capacity); // prefault before control
        for(std::size_t i=0;i<capacity;++i)queue_[i].sequence.store(i,std::memory_order_relaxed);
        fd_=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
        if(fd_<0)throw std::runtime_error("alignment capture exclusive open failed");
        const char*model=std::getenv("M20_POLICY_PATH");const char*contract=std::getenv("M20_V11_FEATURE_CONTRACT");
        const char*model_sha=std::getenv("M20_ALIGNMENT_MODEL_SHA256");
        const char*scope=std::getenv("M20_ALIGNMENT_SCOPE");
        try{
            if(!write_line({{"event","capture_start"},{"schema",1},{"pid",getpid()},
                {"wall_s",wall()},{"mono_s",mono()},{"model_path",model?model:""},
                {"capture_scope",scope?scope:"online_aos_controller"},{"contract",contract?contract:""},{"model_sha256",model_sha?model_sha:""},{"max_bytes",max_bytes_},
                {"pairing","epoch+source_seq+publish_seq; inference_id within this process"},
                {"clock_note","Cross-board steady clocks cannot be subtracted"}}))throw std::runtime_error("alignment capture header failed");
            worker_=std::thread([this]{work();});
        }catch(...){::close(fd_);fd_=-1;throw;}
    }
    // Caller must stop and join every producer before destroying this journal.
    ~Journal(){if(fd_>=0){stopping_=true;if(worker_.joinable())worker_.join();::close(fd_);}}
    bool enabled()const{return fd_>=0;}
    void put(const Event&e) noexcept {
        if(!enabled())return;++submitted_;
        if(failed_){++dropped_;return;}
        auto position=enqueue_.load(std::memory_order_relaxed);
        // Bounded MPSC reservation: no producer waits for disk or another
        // producer. A full queue or repeated contention is explicit loss.
        for(int attempt=0;attempt<16;++attempt){
            auto&cell=queue_[position%capacity];
            auto sequence=cell.sequence.load(std::memory_order_acquire);
            auto difference=static_cast<std::int64_t>(sequence-position);
            if(difference==0){
                if(enqueue_.compare_exchange_weak(position,position+1,std::memory_order_relaxed)){
                    cell.event=e;cell.sequence.store(position+1,std::memory_order_release);return;
                }
            }else if(difference<0){++dropped_;return;}
            else position=enqueue_.load(std::memory_order_relaxed);
        }
        ++dropped_;
    }
    static Journal& global(){static Journal j(std::getenv("M20_ALIGNMENT_TRACE_PATH")?std::getenv("M20_ALIGNMENT_TRACE_PATH"):"");return j;}
};
struct Context {std::uint64_t inference_id=0;v11::SourceIdentity source{};};
inline Context& context(){static thread_local Context c;return c;}
class PolicyScope {
    Context previous_;
public:
    PolicyScope(std::uint64_t id,const v11::SourceIdentity&s):previous_(context()){context()={id,s};}
    ~PolicyScope(){context()=previous_;}
};
}}
