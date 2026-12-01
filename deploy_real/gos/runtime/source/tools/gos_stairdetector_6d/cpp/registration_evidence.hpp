#pragma once
// Always-on evidence from the actual quality decision. One producer and one
// background disk worker; recording never publishes or admits sensor data.
#include "registration_core.hpp"
#include "json.hpp"
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <fcntl.h>
#include <unistd.h>

namespace gos6d {
class RegistrationEvidence {
    static constexpr std::size_t capacity=64;
    const std::size_t segments_,segment_bytes_;
    struct Event {
        double wall=0,mono=0,stamp=0,pair_delta=0,p95=0,threshold=0,age=0;
        std::int32_t sec=0;std::uint32_t nanosec=0;
        std::uint64_t check=0,matched=0,forwarded=0,roi=0,reference=0;
        int oldest=0,newest=0,code=0;
        bool checked=false,quality_ok=false;
        std::size_t current_roi=0,common_roi=0;double common_fraction=1.;
        Vec position=Vec::Zero();Eigen::Vector4d orientation{0,0,0,1};
        char reason[96]{};
        std::array<DecisionResidualSample,128> samples{};std::size_t count=0;
        std::shared_ptr<const ResidualScene> scene;
    };
    std::unique_ptr<Event[]> queue_{new Event[capacity]};
    std::atomic<std::uint64_t> head_{0},tail_{0},dropped_{0};
    std::atomic<bool> stopping_{false},failed_{false};
    std::thread worker_;std::filesystem::path directory_;
    std::uint64_t last_check_=0;std::size_t segment_=0,bytes_=0;
    int fd_=-1,post_fd_=-1;bool first_rejection_saved_=false,first_residual_saved_=false,first_quality_saved_=false,residual_active_=false;
    unsigned episodes_=0;double post_until_=0;std::size_t post_bytes_=0;
    static nlohmann::json number(double v){return std::isfinite(v)?nlohmann::json(v):nlohmann::json();}
    static nlohmann::json xyz(const Vec& p){return {p.x(),p.y(),p.z()};}
    static nlohmann::json encode(const Event& e){
        using J=nlohmann::json;
        J j={{"schema",1},{"event","registration_quality"},{"wall_s",e.wall},{"mono_s",e.mono},
            {"source_stamp_s",e.stamp},{"source_sec",e.sec},{"source_nanosec",e.nanosec},
            {"source_age_s",e.age},{"pair_delta_s",number(e.pair_delta)},
            {"decision",e.reason},{"decision_code",e.code},{"quality_checked",e.checked},
            {"quality_check",e.check},{"quality_ok",e.quality_ok},{"matched",e.matched},{"forwarded",e.forwarded},
            {"position",xyz(e.position)},{"orientation_xyzw",{e.orientation[0],e.orientation[1],e.orientation[2],e.orientation[3]}}};
        if(e.checked){
            j["p95_m"]=number(e.p95);j["p95_finite"]=std::isfinite(e.p95);j["threshold_m"]=e.threshold;
            j["current_roi_points"]=e.current_roi;j["common_roi_points"]=e.common_roi;j["common_roi_fraction"]=e.common_fraction;
            j["roi_points"]=e.roi;j["reference_points"]=e.reference;
            j["reference_oldest_matched"]=e.oldest;j["reference_newest_matched"]=e.newest;
            j["reference_newest_age_frames"]=e.matched-e.newest;
            const auto found=std::count_if(e.samples.begin(),e.samples.begin()+e.count,[](const auto& s){return s.found;});
            j["residual_sample_count"]=e.count;j["residual_neighbour_count"]=found;
            j["residual_neighbour_fraction"]=e.count?double(found)/e.count:0.;
            j["samples"]=J::array();
            for(std::size_t i=0;i<e.count;++i){const auto& s=e.samples[i];
                j["samples"].push_back({{"source_world",xyz(s.source)},
                    {"nearest_world",s.found?xyz(s.nearest):J()},
                    {"found",s.found},{"distance_m",number(s.distance)}});}
        }
        return j;
    }
    static bool write_all(int fd,const std::string& s){
        auto* p=s.data();auto left=s.size();
        while(left){auto n=::write(fd,p,left);if(n<0&&errno==EINTR)continue;if(n<=0)return false;p+=n;left-=n;}
        return true;
    }
    void open_segment(){
        if(fd_>=0){if(::fsync(fd_)!=0)throw std::runtime_error("evidence sync");::close(fd_);}
        const auto p=directory_/("segment_"+std::to_string(segment_)+".jsonl");
        // A fresh inode preserves immutable hard links saved at a fault.
        const auto next=p.string()+".next";
        fd_=::open(next.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd_<0)throw std::runtime_error("evidence open");
        if(::rename(next.c_str(),p.c_str())!=0)throw std::runtime_error("evidence rotate");bytes_=0;
    }
    void exclusive_row(const std::filesystem::path& p,const std::string& row){
        int f=::open(p.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(f<0)throw std::runtime_error("first evidence open");
        const bool ok=write_all(f,row)&&::fsync(f)==0;::close(f);
        if(!ok)throw std::runtime_error("first evidence write");
    }
    void capture_fault(const Event& e,const std::string& row){
        const bool residual=std::strcmp(e.reason,"registration_residual")==0;
        const bool quality_fault=residual||std::strcmp(e.reason,"registration_overlap")==0;
        if(residual&&!first_residual_saved_){exclusive_row(directory_/"first_residual_rejection.json",row);first_residual_saved_=true;}
        if(quality_fault&&!first_quality_saved_){exclusive_row(directory_/"first_quality_rejection.json",row);first_quality_saved_=true;}
        if(quality_fault&&!residual_active_&&episodes_<2){
            if(post_fd_>=0){::close(post_fd_);post_fd_=-1;}
            const auto episode=directory_/("residual_fault_"+std::to_string(episodes_++));
            if(!std::filesystem::create_directory(episode))throw std::runtime_error("new fault evidence directory required");
            ::chmod(episode.c_str(),0700);
            if(::fsync(fd_)!=0)throw std::runtime_error("fault evidence sync");
            for(std::size_t i=0;i<segments_;++i){
                const auto name="segment_"+std::to_string(i)+".jsonl";
                if(std::filesystem::exists(directory_/name))std::filesystem::create_hard_link(directory_/name,episode/name);
            }
            exclusive_row(episode/"trigger.json",row);
            if(e.scene){
                // Formatting and disk I/O stay on this worker. The decision
                // thread moves already allocated ROI/reference buffers once.
                const auto& scene=*e.scene;
                nlohmann::json context={{"schema",1},{"event","registration_fault_scene"},
                    {"mono_s",e.mono},{"source_stamp_s",e.stamp},{"threshold_m",e.threshold},
                    {"source_points",scene.source_roi.size()},{"reference_points",scene.reference.size()},
                    {"complete",scene.source_roi.size()+scene.reference.size()<=100000}};
                std::size_t remaining=100000;
                for(const auto& item:{std::make_pair("source_roi",&scene.source_roi),std::make_pair("reference",&scene.reference)}){
                    auto& points=context[item.first];points=nlohmann::json::array();
                    for(const auto& p:*item.second){if(!remaining)break;points.push_back(xyz(p));--remaining;}
                }
                exclusive_row(episode/"scene.json",context.dump()+"\n");
            }
            post_fd_=::open((episode/"post.jsonl").c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
            if(post_fd_<0)throw std::runtime_error("post evidence open");
            post_until_=e.mono+10.;post_bytes_=0;
        }
        if(quality_fault)residual_active_=true;
        else if(e.checked&&e.quality_ok)residual_active_=false;
        if(post_fd_>=0){
            if(e.mono>post_until_||post_bytes_+row.size()>8*1024*1024){
                if(::fsync(post_fd_)!=0)throw std::runtime_error("post evidence sync");::close(post_fd_);post_fd_=-1;
            }else{if(!write_all(post_fd_,row))throw std::runtime_error("post evidence write");post_bytes_+=row.size();}
        }
    }
    void work()noexcept{
        try{
            double last_sync=0;
            while(!stopping_||tail_.load()!=head_.load()){
                const auto t=tail_.load(std::memory_order_relaxed);
                if(t==head_.load(std::memory_order_acquire)){
                    if(bytes_&&last_sync>0){
                        auto now=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
                        if(now-last_sync>1){if(::fsync(fd_)!=0)throw std::runtime_error("evidence sync");last_sync=now;}}
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));continue;}
                const auto e=queue_[t%capacity];tail_.store(t+1,std::memory_order_release);
                const auto row=encode(e).dump()+"\n";
                if(row.size()>segment_bytes_)throw std::runtime_error("evidence record size");
                if(bytes_+row.size()>segment_bytes_){segment_=(segment_+1)%segments_;open_segment();}
                if(!write_all(fd_,row))throw std::runtime_error("evidence write");bytes_+=row.size();
                if(e.code==RegistrationDecision::Reject&&!first_rejection_saved_){
                    exclusive_row(directory_/"first_rejection.json",row);first_rejection_saved_=true;
                }
                capture_fault(e,row);
                if(e.mono-last_sync>1){if(::fsync(fd_)!=0)throw std::runtime_error("evidence sync");last_sync=e.mono;}
            }
            if(::fsync(fd_)!=0||(post_fd_>=0&&::fsync(post_fd_)!=0))throw std::runtime_error("evidence final sync");
        }catch(...){failed_=true;std::fprintf(stderr,"[REGISTRATION_EVIDENCE_FAILED] inspect evidence_write_failed status\n");}
    }
public:
    explicit RegistrationEvidence(const std::string& path,std::size_t segment_bytes=8*1024*1024,std::size_t segments=4):directory_(path),segments_(segments),segment_bytes_(segment_bytes){
        if(segments_<2||segments_>8||segment_bytes_<32768||segment_bytes_>8*1024*1024)throw std::invalid_argument("evidence ring bounds");
        if(!std::filesystem::create_directory(directory_))throw std::runtime_error("new registration evidence directory required");
        ::chmod(directory_.c_str(),0700);struct statvfs v{};
        if(::statvfs(directory_.c_str(),&v)!=0||double(v.f_bavail)*v.f_frsize<512*1024*1024)
            throw std::runtime_error("registration evidence disk reserve");
        open_segment();worker_=std::thread([this]{work();});
    }
    ~RegistrationEvidence(){stopping_=true;if(worker_.joinable())worker_.join();if(fd_>=0)::close(fd_);if(post_fd_>=0)::close(post_fd_);}
    bool failed()const{return failed_.load();}
    std::uint64_t dropped()const{return dropped_.load();}
    void record(const RegistrationCore& core,const RegistrationDecision& decision,double wall,double mono){
        const bool checked=core.state.quality_checks!=last_check_;
        last_check_=core.state.quality_checks;
        if(!checked&&decision.code!=RegistrationDecision::Reject)return;
        if(failed_)return;
        const auto h=head_.load(std::memory_order_relaxed);
        if(h-tail_.load(std::memory_order_acquire)>=capacity){++dropped_;return;}
        auto& e=queue_[h%capacity];e=Event{};
        const auto& s=core.state;e.wall=wall;e.mono=mono;e.stamp=core.selected_cloud->stamp;e.age=wall-e.stamp;
        if(core.selected_cloud->source_stamp){e.sec=core.selected_cloud->source_stamp->sec;e.nanosec=core.selected_cloud->source_stamp->nanosec;}
        e.pair_delta=core.selected_pair_delta;e.code=decision.code;e.checked=checked;e.check=s.quality_checks;
        e.quality_ok=s.quality_ok;e.matched=s.matched;e.forwarded=s.forwarded;
        e.current_roi=s.quality_current_roi_points;e.common_roi=s.quality_common_roi_points;e.common_fraction=s.quality_common_roi_fraction;
        e.scene=s.quality_scene;
        std::strncpy(e.reason,decision.reason.c_str(),sizeof(e.reason)-1);
        if(core.selected_odom){e.position=core.selected_odom->position;e.orientation=core.selected_odom->q;}
        if(checked){e.p95=s.last_residual;e.threshold=core.profile.residual_max;
            e.roi=s.quality_roi_points;e.reference=s.quality_reference_points;
            e.oldest=s.quality_reference_oldest;e.newest=s.quality_reference_newest;
            e.count=std::min(e.samples.size(),s.residual_samples.size());
            std::copy_n(s.residual_samples.begin(),e.count,e.samples.begin());}
        head_.store(h+1,std::memory_order_release);
    }
};
}
