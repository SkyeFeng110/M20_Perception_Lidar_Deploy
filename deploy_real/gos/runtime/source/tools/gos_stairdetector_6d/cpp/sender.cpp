#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <poll.h>
#include <unistd.h>
#include <fstream>
#include <cmath>
#include <csignal>
#include "direct_policy_packet.hpp"
#include "timing_trace.hpp"
#include "json.hpp"
using Json=nlohmann::json;
static volatile std::sig_atomic_t running=1;
int main(int argc,char**argv){
 try{
    if(argc!=4&&argc!=5)return 2;const double seconds=std::stod(argv[2]);if(!(seconds>=0&&seconds<=130)||std::ifstream(argv[3]).good())return 2;
    const bool diagnostics=gos6d::extra_diagnostics_enabled();
    bool optimized=false,tracing=false;std::unique_ptr<gos6d::DirectPolicyPacket> formal;
    if(argc==5){std::ifstream profile_file(argv[4]);Json profile;profile_file>>profile;optimized=profile.value("timing_optimized",false);tracing=diagnostics&&profile.value("timing_trace",false);formal=std::make_unique<gos6d::DirectPolicyPacket>(profile);}
    setenv("ROS_DOMAIN_ID","0",1);setenv("ROS_LOCALHOST_ONLY","0",1);setenv("FASTRTPS_DEFAULT_PROFILES_FILE",argv[1],1);
    int rosargc=1;rclcpp::init(rosargc,argv);auto node=std::make_shared<rclcpp::Node>("gos_split_aos_sender");
    auto publisher=node->create_publisher<std_msgs::msg::String>("/M20_V11_STAIRCASE_PACKET_PREVIEW",optimized?rclcpp::QoS(1).best_effort():rclcpp::QoS(100).reliable());
    rclcpp::Node::SharedPtr formal_node;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr formal_pub;
    if(formal){formal_node=std::make_shared<rclcpp::Node>("staircase_gos_policy_preview_sender");formal_pub=formal_node->create_publisher<std_msgs::msg::String>("/M20_V11_STAIRCASE_PACKET",rclcpp::QoS(2).best_effort());}
    std::signal(SIGINT,[](int){running=0;});std::signal(SIGTERM,[](int){running=0;});
    uint64_t count=0,rejected=0;std::string buffer;const auto start=std::chrono::steady_clock::now();bool eof=false;
    std::ofstream events;if(diagnostics)events.open(std::string(argv[3])+".events.jsonl");uint64_t event_count=0;std::string last_reason;double last_source_receipt=0;
    const auto steady=[](){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();};
    gos6d::Cadence cadence(std::chrono::duration<double>(start.time_since_epoch()).count(),.02,optimized);gos6d::TimingTrace trace(std::string(argv[3])+".timing.bin",tracing);double prior_publish=0,last_stamp=0;uint64_t last_seq=0,input_lines=0,input_bytes=0;std::string preview_pending;uint64_t formal_count=0,formal_valid=0;Json formal_rows=Json::array(),formal_reasons=Json::object();
    auto publish_formal=[&]{
        auto now=std::chrono::steady_clock::now();double mono=std::chrono::duration<double>(now.time_since_epoch()).count();
        double wall=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        auto p=formal->packet(wall,mono);const auto& current=p.at("schema")==2?p.at("current"):p;std_msgs::msg::String msg;msg.data=p.dump();formal_pub->publish(msg);++formal_count;auto tr=gos6d::TimingTrace::row();tr.v[gos6d::Wall]=wall;tr.v[gos6d::Mono]=mono;tr.v[gos6d::Stamp]=last_stamp;tr.v[gos6d::SourceSeq]=last_seq;tr.v[gos6d::PublishSeq]=formal_count;tr.v[gos6d::Valid]=current.at("valid").get<bool>()?1:0;tr.v[gos6d::Age]=wall-last_stamp;tr.v[gos6d::Receipt]=last_source_receipt;tr.v[gos6d::IngestAge]=last_source_receipt>0?mono-last_source_receipt:0;tr.v[gos6d::PublishGap]=prior_publish>0?mono-prior_publish:0;tr.v[gos6d::Lateness]=cadence.lateness;tr.v[gos6d::Skipped]=cadence.skipped;tr.v[gos6d::InputLines]=input_lines;tr.v[gos6d::InputBytes]=input_bytes;tr.v[gos6d::Kind]=3;tr.v[gos6d::Compute]=steady()-mono;trace.put(tr,current.at("reason").get<std::string>());prior_publish=mono;
        if(current.at("valid")==true)++formal_valid;
        const auto reason=current.at("reason").get<std::string>();formal_reasons[reason]=formal_reasons.value(reason,uint64_t(0))+1;
        if(diagnostics&&reason!=last_reason&&event_count<1000){p["diagnostic_wall_s"]=wall;p["reader_receipt_gap_s"]=last_source_receipt>0?mono-last_source_receipt:0.;events<<p.dump()<<std::endl;++event_count;}
        last_reason=reason;
        if(diagnostics&&formal_rows.size()<6500)formal_rows.push_back(p);
    };
    while(running&&rclcpp::ok()&&!eof&&(seconds==0||std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<seconds)){
        pollfd fd{STDIN_FILENO,POLLIN,0};const int ready=(optimized&&buffer.find('\n')!=std::string::npos)?0:poll(&fd,1,formal?2:20);
        if(ready<0){if(errno==EINTR)continue;throw std::runtime_error("stdin poll");}
        if(ready>0&&(fd.revents&(POLLIN|POLLHUP))){
            char raw[8192];ssize_t n=read(STDIN_FILENO,raw,sizeof(raw));if(n==0)eof=true;else if(n>0)buffer.append(raw,size_t(n));else if(errno!=EINTR)throw std::runtime_error("stdin read");
        }
        {size_t batch=0;size_t end;while((end=buffer.find('\n'))!=std::string::npos&&(!optimized||batch<4)){++batch;++input_lines;
                auto line=buffer.substr(0,end);buffer.erase(0,end+1);input_bytes+=line.size()+1;
                try{
                    if(line.size()>16384)throw std::runtime_error("packet quota");auto value=Json::parse(line);
                    if(value.at("valid")!=false||value.at("policy_input")!=false||value.at("tracker_applied")!=false||value.at("extrinsic_verified")!=false||value.at("height_verified")!=false||value.at("flat_verified")!=false)throw std::runtime_error("preview flags");
                    if(value.at("schema")!=1||value.at("source")!="gos_staircase"||value.at("frame")!="gos_odom"||
                       value.at("contract")!="v11_signed_edges_v2"||value.at("layout")!="B1,signedH1,D1,B2,signedH2,D2")throw std::runtime_error("preview contract");
                    const auto& f=value.at("features");if(!f.is_array()||f.size()!=6)throw std::runtime_error("feature shape");
                    for(const auto& x:f)if(!x.is_number()||!std::isfinite(x.get<double>()))throw std::runtime_error("feature finite");
                    for(int i:{0,3})if((f[i]!=0&&f[i]!=1)||(f[i]==0&&(f[i+1]!=0||f[i+2]!=0)))throw std::runtime_error("feature mask");
                    if(f[3]==1&&f[0]==0)throw std::runtime_error("second without first");
                    if(value.at("source_valid")==true){
                        const double stamp=value.at("source_stamp_s").get<double>();
                        const double age=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()-stamp;
                        if(!std::isfinite(stamp)||age<-.05||age>=.3)throw std::runtime_error("expired in sender");
                    }else if(f!=Json::array({0,0,0,0,0,0}))throw std::runtime_error("invalid source with nonzero features");
                    last_stamp=value.at("source_stamp_s").get<double>();last_seq=value.at("source_seq").get<uint64_t>();
                    if(formal){const auto now=std::chrono::steady_clock::now();last_source_receipt=std::chrono::duration<double>(now.time_since_epoch()).count();formal->ingest(value,std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(),last_source_receipt);}
                    if(diagnostics||!formal){if(optimized)preview_pending=line;else{std_msgs::msg::String message;message.data=line;publisher->publish(message);}}++count;
                }catch(const std::exception&){++rejected;if(formal)formal->invalidate_source("rejected_reader_packet");}
            }
            if(buffer.size()>16384)throw std::runtime_error("unterminated packet quota");
        }
        rclcpp::spin_some(node);
        if(formal){rclcpp::spin_some(formal_node);if(cadence.due(steady()))publish_formal();}
        if(optimized&&!preview_pending.empty()){std_msgs::msg::String message;message.data=std::move(preview_pending);preview_pending.clear();publisher->publish(message);}
    }
    if(formal&&rclcpp::ok()){formal->invalidate_source(eof?"reader_eof":"sender_deadline");publish_formal();}
    rclcpp::shutdown();Json result={{"published",count},{"rejected",rejected},{"scope",formal?"C++ preview + tracked formal-topic sender; no motors":"C++ domain0 preview sender only; no motors"},{"motor_commands",0}};
    result["formal_enabled"]=bool(formal);result["formal_published"]=formal_count;result["formal_valid"]=formal_valid;result["formal_reasons"]=formal_reasons;result["formal_rows"]=formal_rows;
    std::ofstream output(argv[3]);output<<result.dump(2)<<'\n';return output.good()&&rejected==0&&buffer.empty()?0:1;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
