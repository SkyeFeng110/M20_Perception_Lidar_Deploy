#pragma once
#include "common.hpp"
#include "runtime_diagnostics.hpp"
#include "gos_resources.hpp"
#include <future>
#include <sched.h>
namespace m20deploy {
inline std::string udp_only_profile(std::string xml){
 const std::string begin="<useBuiltinTransports>",end="</useBuiltinTransports>";
 auto p=xml.find(begin),q=p==xml.npos?xml.npos:xml.find(end,p+begin.size());
 require(p!=xml.npos&&q!=xml.npos&&xml.find(begin,p+begin.size())==xml.npos,"Exactly one builtin transport setting required");
 auto value=trim(xml.substr(p+begin.size(),q-p-begin.size()));
 require(value=="true"||value=="false","Invalid builtin transport setting");
 require(xml.find("<type>UDPv4</type>")!=xml.npos&&xml.find("<userTransports>")!=xml.npos&&xml.find("<type>SHM</type>")==xml.npos,"Explicit UDP transport required; custom SHM is not supported");
 xml.replace(p+begin.size(),q-p-begin.size(),"false");return xml;
}
inline void gos_udp_profile(Options&o){auto source=fs::canonical(o.need("--source"));fs::path output=o.need("--output");o.finish();require(!fs::exists(output),"Profile output already exists");auto xml=udp_only_profile(read(source));write(output,xml);std::cout<<"GOS_UDP_PROFILE=PASS file="<<output<<" sha256="<<sha(output)<<'\n';}
inline std::set<std::string> gos_bundle_patch_members(){return {
 "cpp/direct_policy_packet.hpp","cpp/direct_policy_packet_test.cpp","cpp/observation_bundle_test.cpp",
 "cpp/sender.cpp","cpp/verify_run.cpp","cpp/verify_run_test.cpp",
 "current_include/staircase_packet.hpp","current_include/v11_source_identity.hpp",
 "current_include/v11_observation_bundle.hpp","current_include/v11_observation_store.hpp"};}
inline std::set<std::string> gos_front_ground_patch_members(){return {
 "cpp/ground_reference.hpp","cpp/ground_reference_test.cpp","cpp/ground_anchor_test.cpp","cpp/geometry.hpp",
 "cpp/native.hpp","cpp/native_height_test.cpp","cpp/reader.cpp","cpp/registered_scan_replay.cpp","cpp/registered_scan_capture.cpp",
 "cpp/registration.cpp","cpp/registration_core.hpp","cpp/registration_replay.cpp","cpp/spatial_front_roi_test.cpp",
 "detector_parameters.json","spatial_prefilter_profile.json"};}
inline std::set<std::string> gos_ground_gap_patch_members(){
 auto members=gos_front_ground_patch_members();
 members.insert({"cpp/source_identity.hpp","cpp/source_identity_test.cpp"});
 return members;
}
inline std::set<std::string> gos_current_support_patch_members(){return {
 "cpp/registration_core.hpp","cpp/registration.cpp","cpp/current_cloud.hpp","cpp/current_support_test.cpp","cpp/native_current_support_test.cpp",
 "cpp/reader.cpp","cpp/native.hpp","cpp/geometry.hpp","cpp/ground_reference.hpp","cpp/registered_scan_replay.cpp",
 "detector_parameters.json","spatial_prefilter_profile.json","edge_validation_profile.json"};}
inline std::set<std::string> gos_climb_continuity_patch_members(){return {
 "cpp/geometry.hpp","cpp/ground_reference.hpp","cpp/native.hpp","cpp/reader.cpp","cpp/registered_scan_replay.cpp",
 "cpp/direct_policy_packet.hpp","cpp/direct_policy_packet_test.cpp","cpp/edge_proposals.hpp","cpp/climb_continuity_test.cpp","cpp/native_current_support_test.cpp"};}
inline std::set<std::string> gos_point_memory_patch_members(){return {
 "cpp/reader.cpp","cpp/direct_policy_packet.hpp","cpp/point_memory_admission.hpp","cpp/online_point_memory.hpp",
 "cpp/local_point_memory.hpp","cpp/local_point_keyframe.hpp","cpp/point_memory_live_test.cpp","cpp/native_point_memory_test.cpp",
 "cpp/registered_scan_replay.cpp","cpp/climb_continuity_test.cpp","cpp/ground_reference.hpp","policy_profile.json"};}
inline void gos_prepare(Options&o){
 auto base=fs::canonical(o.need("--base"));fs::path root=o.need("--runtime"),patch=fs::canonical(o.need("--patch"));auto expected=o.need("--patch-sha256");auto timing=o.get("--timing-policy","unchanged"),wire=o.get("--wire-schema","unchanged");o.finish();require(timing=="unchanged"||timing=="baseline"||timing=="optimized","Unknown timing policy");require(wire=="unchanged"||wire=="2","Unknown wire schema selection");
 require(!fs::exists(root),"GOS candidate already exists");require(sha(patch)==expected,"GOS patch checksum mismatch");
 const std::set<std::string> diagnostic={"cpp/reader.cpp","cpp/sender.cpp","cpp/registration.cpp"};
 auto diagnostic_modes=diagnostic;diagnostic_modes.insert("cpp/timing_trace.hpp");
 const std::set<std::string> scheduling={"cpp/reader.cpp","cpp/sender.cpp","cpp/registration.cpp","cpp/registration_core.hpp","cpp/timing_trace.hpp","cpp/timing_trace_dump.cpp","cpp/timing_policy_test.cpp"};
 auto observed_scheduling=scheduling;observed_scheduling.insert({"cpp/registration_timing.hpp","cpp/registration_timing_test.cpp"});
 const std::set<std::string> admission={"cpp/direct_policy_packet.hpp","cpp/direct_policy_packet_test.cpp","current_include/staircase_packet.hpp"};
 const auto bundle_admission=gos_bundle_patch_members();
 const auto front_ground=gos_front_ground_patch_members();
 const auto ground_gap=gos_ground_gap_patch_members();
 const auto current_support=gos_current_support_patch_members();
 const auto climb_continuity=gos_climb_continuity_patch_members();
 const auto point_memory=gos_point_memory_patch_members();
 const std::set<std::string> perception={"cpp/geometry.hpp","cpp/sim_alignment_test.cpp","cpp/direct_policy_packet.hpp","cpp/direct_policy_packet_test.cpp","current_include/v11_riser_extractor.hpp"};
 const std::set<std::string> native_adapter={"cpp/native.hpp"};
 const std::set<std::string> owned_geometry={"cpp/reader.cpp","cpp/native.hpp","cpp/owned_native.hpp","cpp/face_recovery.hpp","cpp/edge_validation.hpp","cpp/geometry_frozen.hpp"};
 auto listing=checked({"tar","-tzf",patch.string()});std::istringstream paths(listing);std::string path;std::set<std::string>members;
 while(std::getline(paths,path)){require(diagnostic.count(path)||admission.count(path)||bundle_admission.count(path)||observed_scheduling.count(path)||perception.count(path)||native_adapter.count(path)||owned_geometry.count(path)||front_ground.count(path)||ground_gap.count(path)||current_support.count(path)||climb_continuity.count(path)||point_memory.count(path),"Unexpected GOS patch member: "+path);require(members.insert(path).second,"Duplicate patch member");}
 require(members==diagnostic_modes||members==diagnostic||members==admission||members==bundle_admission||members==scheduling||members==observed_scheduling||members==perception||members==native_adapter||members==owned_geometry||members==front_ground||members==ground_gap||members==current_support||members==climb_continuity||members==point_memory,"Incomplete or mixed GOS patch");require(timing=="unchanged"||members==scheduling,"Timing mode requires full scheduling patch");
 require((wire=="2")== (members==bundle_admission),"Schema 2 selection requires its complete bundle patch and explicit selection");
 if(wire=="2")require(load(base/"policy_profile.json").value("stair_hold_s",0.)==.2,"Schema 2 requires existing 200ms retention profile");
 require(fs::space(base).available>128*1024*1024,"GOS clone disk budget");
 fs::create_directories(root);try{
  for(auto&name:{"cpp","current_include"})fs::copy(base/name,root/name,fs::copy_options::recursive|fs::copy_options::copy_symlinks);
  for(auto&f:fs::directory_iterator(base))if(f.is_regular_file()&&(f.path().extension()==".json"||f.path().filename()=="sender_udp_only.xml"))fs::copy_file(f.path(),root/f.path().filename());
  fs::copy(fs::canonical(base/"build"),root/"cached_build",fs::copy_options::recursive|fs::copy_options::copy_symlinks);fs::create_directory_symlink("cached_build",root/"build");
  execute({"tar","--warning=no-timestamp","-xzf",patch.string(),"-C",root.string()});
  if(members==current_support){
   auto spatial=load(root/"spatial_prefilter_profile.json"),detector=load(root/"detector_parameters.json"),geometry=load(root/"edge_validation_profile.json");
   const auto support=spatial.at("current_support");require(support.at("enabled")==true&&geometry.at("current_support_geometry")==true,"Current support requires matching producer/reader profiles");
   require(detector.at("ground_anchor").at("enabled")==true&&detector.at("ground_anchor").at("min_x_m")==support.at("min_x_m"),"Support witness/ground bounds mismatch");
   spatial.erase("current_support");geometry.erase("current_support_geometry");detector["ground_anchor"]["min_x_m"]=load(base/"detector_parameters.json").at("ground_anchor").at("min_x_m");
   require(spatial==load(base/"spatial_prefilter_profile.json")&&geometry==load(base/"edge_validation_profile.json")&&detector==load(base/"detector_parameters.json"),"Current support patch changed unrelated perception parameters");
  }
  if(members==point_memory){
   auto candidate=load(root/"policy_profile.json"),original=load(base/"policy_profile.json");
   auto memory=candidate.at("point_memory");candidate.erase("point_memory");
   require(candidate==original&&memory.at("enabled")==true&&memory.at("mode")=="last_successful_complete_pointcloud"&&memory.at("history_seconds")==3.,"Memory patch must preserve original policy and timing");
  }
  if(timing!="unchanged")for(const auto&name:{"policy_profile.json","registration_runtime_profile.json"}){auto j=load(root/name);j["timing_trace"]=true;j["timing_optimized"]=timing=="optimized";write(root/name,j.dump(2)+"\n");}
  if(wire=="2"){auto j=load(root/"policy_profile.json");j["wire_schema"]=2;write(root/"policy_profile.json",j.dump(2)+"\n");}
 }catch(...){fs::remove_all(root);throw;}std::cout<<"GOS_CANDIDATE_PREPARED="<<root<<'\n';
}
inline Args make_flags(const fs::path&p,const std::string&key){std::istringstream in(read(p));std::string line;while(std::getline(in,line))if(line.rfind(key+" = ",0)==0)return words(line.substr(key.size()+3));throw std::runtime_error("Missing "+key+" in "+p.string());}
inline Args registered_message_link(Args native,const Args&ros){
 // Keep the native detector/PCL objects, but use the message workspace that
 // supplies RegisteredScan. The native workspace may have an older same-SONAME library.
 std::map<std::string,std::string> directories;size_t matched=0;
 for(auto&lib:native){fs::path p=lib;if(p.filename().string().rfind("libstaircase_msgs__",0)!=0)continue;
  auto replacement=std::find_if(ros.begin(),ros.end(),[&](const auto&s){return fs::path(s).filename()==p.filename();});
  require(replacement!=ros.end(),"ROS workspace lacks message library "+p.filename().string());
  directories[p.parent_path().string()]=fs::path(*replacement).parent_path().string();lib=*replacement;++matched;
 }
 require(matched>0,"Native link has no staircase message libraries");
 for(auto&arg:native)if(arg.rfind("-Wl,-rpath,",0)==0)for(const auto&[old_dir,new_dir]:directories){size_t pos=0;while((pos=arg.find(old_dir,pos))!=std::string::npos){arg.replace(pos,old_dir.size(),new_dir);pos+=new_dir.size();}}
 return native;
}
inline Args native_core_objects(const fs::path&target){
 Args objects;for(const auto&s:{"src/core/stair_detector.cpp.o","src/utils/line_extraction/line.cpp.o","src/utils/line_extraction/line_extractor.cpp.o"})objects.push_back((target/s).string());return objects;
}
inline void record_native_core_inputs(Json&inputs,const Args&objects){
 for(const auto&object:objects){require(fs::is_regular_file(object),"Missing Native core object: "+object);inputs[object]=sha(object);}
}
inline Json native_candidate_artifacts(const fs::path&base){
 auto target=base/"CMakeFiles/staircase_estimation_robot_node.dir";Json result=Json::object();
 record_native_core_inputs(result,native_core_objects(target));
 for(const auto&name:{"flags.make","link.txt"})result[(target/name).string()]=sha(target/name);
 if(fs::is_directory(base/"native_include"))for(const auto&f:fs::recursive_directory_iterator(base/"native_include"))if(f.is_regular_file())result[f.path().string()]=sha(f.path());
 return result;
}
inline void verify_native_candidate(const fs::path&base){
 auto receipt=base/"native_build_receipt.json";if(!fs::exists(receipt)){
  require(!fs::exists(base/"native_include"),"Native candidate headers require their build receipt");return;
 }
 auto r=load(receipt),actual=native_candidate_artifacts(base);
 if(r.contains("artifacts")){require(actual==r.at("artifacts"),"Native candidate artifacts changed since object compilation");return;}
 require(!fs::exists(base/"native_include"),"Legacy Native receipt cannot verify changed headers");
 auto objects=native_core_objects(base/"CMakeFiles/staircase_estimation_robot_node.dir");
 for(const auto&p:objects)require(r.at("objects").at(p)==actual.at(p),"Legacy Native object changed since compilation");
 auto original=fs::path(r.at("baseline_build").get<std::string>())/"CMakeFiles/staircase_estimation_robot_node.dir";
 for(const auto&name:{"flags.make","link.txt"})require(r.at("inputs").at((original/name).string())==actual.at((base/"CMakeFiles/staircase_estimation_robot_node.dir"/name).string()),"Legacy Native compiler settings changed");
}
// Build one verified Native source replacement into a new legacy-layout object
// directory. gos-build consumes it through --native-build; no runtime is changed.
inline void build_native_candidate(const fs::path&base,const fs::path&source,const std::string&source_hash,
 const std::string&base_hash,const fs::path&include,const fs::path&requested_out,
 const std::string&component="line-extractor",const fs::path&header={},const std::string&header_hash={}){
 const auto out=fs::weakly_canonical(requested_out);
 require(component=="line-extractor"||component=="detector","Unknown Native component");
 const size_t replaced=component=="detector"?0:2;
 require(header.empty()==header_hash.empty(),"Native header and checksum must be supplied together");
 require(header.empty()||component=="detector","Only the detector candidate may replace its header");
 require(!fs::exists(out)&&!beneath(out,base)&&!beneath(out,include),"Native candidate output must be new and outside the baseline");
 verify_native_candidate(base);
 require(sha(source)==source_hash,"Native candidate source checksum mismatch");
 auto old=base/"CMakeFiles/staircase_estimation_robot_node.dir",dest=out/"CMakeFiles/staircase_estimation_robot_node.dir";
 auto objects=native_core_objects(old);require(sha(objects.at(replaced))==base_hash,"Native baseline object checksum mismatch");
 auto includes=make_flags(old/"flags.make","CXX_INCLUDES");
 require(std::find(includes.begin(),includes.end(),"-I"+include.string())!=includes.end(),"Native include path differs from original compiler flags");
 Json inputs=Json::object();record_native_core_inputs(inputs,objects);inputs[source.string()]=source_hash;
 for(const auto&name:{"flags.make","link.txt"})inputs[(old/name).string()]=sha(old/name);
 for(const auto&f:fs::recursive_directory_iterator(include))if(f.is_regular_file())inputs[f.path().string()]=sha(f.path());
 const fs::path header_relative="staircase_perception/core/stair_detector.hpp";
 if(!header.empty()){
  require(fs::is_regular_file(include/header_relative),"Missing baseline detector header");
  require(sha(header)==header_hash,"Native candidate header checksum mismatch");inputs[header.string()]=header_hash;
 }
 fs::create_directories(dest);try{
  for(const auto&name:{"flags.make","link.txt"})fs::copy_file(old/name,dest/name);
  if(!header.empty()){
   const auto copied_include=out/"native_include";
   fs::copy(include,copied_include,fs::copy_options::recursive);
   fs::copy_file(header,copied_include/header_relative,fs::copy_options::overwrite_existing);
   for(auto&flag:includes)if(flag=="-I"+include.string())flag="-I"+copied_include.string();
   std::istringstream original(read(old/"flags.make"));std::string line,updated;
   while(std::getline(original,line))updated+=(line.rfind("CXX_INCLUDES = ",0)==0?"CXX_INCLUDES = "+command(includes):line)+"\n";
   write(dest/"flags.make",updated);
   for(const auto&f:fs::recursive_directory_iterator(copied_include))if(f.is_regular_file())inputs[f.path().string()]=sha(f.path());
  }
  for(const auto&name:{"flags.make","link.txt"})inputs[(dest/name).string()]=sha(dest/name);
  auto replacements=native_core_objects(dest);
  for(size_t i=0;i<replacements.size();++i){fs::create_directories(fs::path(replacements[i]).parent_path());if(i!=replaced)fs::copy_file(objects[i],replacements[i]);}
  Args compile={"prlimit","--as=4294967296","--","g++"};
  for(const auto&key:{"CXX_DEFINES","CXX_INCLUDES","CXX_FLAGS"}){auto flags=make_flags(dest/"flags.make",key);compile.insert(compile.end(),flags.begin(),flags.end());}
  compile.insert(compile.end(),{"-c",source.string(),"-o",replacements.at(replaced)});execute(compile,{},600);
  for(auto&[path,h]:inputs.items())require(sha(path)==h.get<std::string>(),"Native build input changed: "+path);
  Json outputs=Json::object();record_native_core_inputs(outputs,replacements);
  write(out/"native_build_receipt.json",Json({{"inputs",inputs},{"objects",outputs},{"artifacts",native_candidate_artifacts(out)},{"compile_argv",compile},
   {"compiler",checked({"g++","--version"},{},10)},{"baseline_build",base.string()},{"component",component},{"motor_commands",0}}).dump(2)+"\n");
 }catch(...){fs::remove_all(out);throw;}
}
inline void gos_native_build(Options&o){
 auto base=fs::canonical(o.need("--base-build")),source=fs::canonical(o.need("--source")),include=fs::canonical(o.need("--native-include"));
 auto source_hash=o.need("--source-sha256"),base_hash=o.need("--base-object-sha256"),component=o.get("--component","line-extractor");
 fs::path header=o.get("--candidate-header","");auto header_hash=o.get("--candidate-header-sha256","");if(!header.empty())header=fs::canonical(header);
 fs::path out=fs::absolute(o.need("--output"));o.finish();
 budget(base,1);build_tool_placement();build_native_candidate(base,source,source_hash,base_hash,include,out,component,header,header_hash);
 std::cout<<"GOS_NATIVE_CORE_BUILD=PASS scope=isolated_objects_no_runtime_switch output="<<out<<'\n';
}
inline void build_native_bundle(const fs::path&base,const fs::path&include,const fs::path&manifest,
 const std::string&manifest_hash,const fs::path&requested_out){
 const auto out=fs::weakly_canonical(requested_out),bundle=fs::canonical(manifest.parent_path());
 require(!fs::exists(out)&&!beneath(out,base)&&!beneath(out,include)&&!beneath(out,bundle),"Native bundle output must be new and outside all inputs");
 verify_native_candidate(base);
 require(sha(manifest)==manifest_hash,"Native bundle manifest checksum mismatch");
 auto spec=load(manifest);auto original=native_candidate_artifacts(base);
 require(spec.at("baseline_artifacts")==original,"Native bundle baseline differs from verified artifacts");
 const Args sources={"src/core/stair_detector.cpp","src/utils/line_extraction/line.cpp","src/utils/line_extraction/line_extractor.cpp"};
 const std::set<std::string>source_set(sources.begin(),sources.end());
 const auto&files=spec.at("files");require(files.is_object(),"Native bundle files must be a hash map");
 Json inputs=original;inputs[manifest.string()]=manifest_hash;
 for(const auto&s:sources)require(files.contains(s),"Missing Native bundle source: "+s);
 for(const auto&f:fs::recursive_directory_iterator(include)){
  require(!f.is_symlink(),"Native baseline include symlinks are not supported");
  if(f.is_regular_file()){
   require(files.contains("include/"+f.path().lexically_relative(include).generic_string()),"Native bundle omits a baseline header");
   inputs[f.path().string()]=sha(f.path());
  }
 }
 for(const auto&[name,hash]:files.items()){
  fs::path rel(name);require(!rel.is_absolute()&&rel.lexically_normal()==rel,"Invalid Native bundle path");
  for(const auto&part:rel)require(part!=".."&&part!=".","Native bundle traversal");
  require(source_set.count(name)||(name.rfind("include/",0)==0&&rel.extension()==".hpp"),"Unexpected Native bundle member: "+name);
  auto path=bundle/rel;require(beneath(path,bundle)&&fs::is_regular_file(path),"Missing or escaping Native bundle file");
  auto cursor=bundle;for(const auto&part:rel){cursor/=part;require(!fs::is_symlink(cursor),"Native bundle symlink rejected");}
  require(sha(path)==hash.get<std::string>(),"Native bundle file checksum mismatch: "+name);inputs[path.string()]=hash;
 }
 auto old=base/"CMakeFiles/staircase_estimation_robot_node.dir",dest=out/"CMakeFiles/staircase_estimation_robot_node.dir";
 auto includes=make_flags(old/"flags.make","CXX_INCLUDES");
 require(std::count(includes.begin(),includes.end(),"-I"+include.string())==1,"Native bundle include must match the original compiler flags exactly once");
 try{
  fs::create_directories(dest);
  for(const auto&[name,hash]:files.items()){
   auto target=name.rfind("include/",0)==0?out/"native_include"/name.substr(8):out/"native_sources"/name;
   fs::create_directories(target.parent_path());fs::copy_file(bundle/name,target);
   require(sha(target)==hash.get<std::string>(),"Native bundle copy checksum mismatch");inputs[target.string()]=hash;
  }
  fs::copy_file(old/"link.txt",dest/"link.txt");
  for(auto&flag:includes)if(flag=="-I"+include.string())flag="-I"+(out/"native_include").string();
  std::istringstream original_flags(read(old/"flags.make"));std::string line,updated;
  while(std::getline(original_flags,line))updated+=(line.rfind("CXX_INCLUDES = ",0)==0?"CXX_INCLUDES = "+command(includes):line)+"\n";
  write(dest/"flags.make",updated);
  for(const auto&name:{"flags.make","link.txt"})inputs[(dest/name).string()]=sha(dest/name);
  auto objects=native_core_objects(dest);Json commands=Json::array();
  for(size_t i=0;i<sources.size();++i){
   fs::create_directories(fs::path(objects[i]).parent_path());Args compile={"prlimit","--as=4294967296","--","g++"};
   for(const auto&key:{"CXX_DEFINES","CXX_INCLUDES","CXX_FLAGS"}){auto flags=make_flags(dest/"flags.make",key);compile.insert(compile.end(),flags.begin(),flags.end());}
   compile.insert(compile.end(),{"-c",(out/"native_sources"/sources[i]).string(),"-o",objects[i]});execute(compile,{},600);commands.push_back(compile);
  }
  for(const auto&[path,hash]:inputs.items())require(sha(path)==hash.get<std::string>(),"Native bundle input changed during compilation: "+path);
  Json outputs=Json::object();record_native_core_inputs(outputs,objects);
  write(out/"native_build_receipt.json",Json({{"inputs",inputs},{"objects",outputs},{"artifacts",native_candidate_artifacts(out)},
   {"compile_argv",commands},{"compiler",checked({"g++","--version"},{},10)},{"baseline_build",base.string()},{"component","full-core-bundle"},{"motor_commands",0}}).dump(2)+"\n");
 }catch(...){fs::remove_all(out);throw;}
}
inline void gos_native_bundle_build(Options&o){
 auto base=fs::canonical(o.need("--base-build")),include=fs::canonical(o.need("--native-include")),manifest=fs::canonical(o.need("--bundle-manifest"));
 auto hash=o.need("--bundle-sha256");fs::path out=fs::absolute(o.need("--output"));o.finish();
 budget(base,1);build_tool_placement();build_native_bundle(base,include,manifest,hash,out);
 std::cout<<"GOS_NATIVE_BUNDLE_BUILD=PASS scope=isolated_full_core_no_runtime_switch output="<<out<<'\n';
}
inline void gos_build(Options&o){
 fs::path root=fs::canonical(o.need("--runtime")),native=fs::canonical(o.need("--native-build")),ros=fs::canonical(o.need("--ros-build")),inc=fs::canonical(o.need("--json-include"));fs::path out=o.need("--output");int jobs=std::stoi(o.get("--jobs","2"));auto targets=o.get("--targets","all"),diagnostics=o.get("--reader-diagnostics","false");o.finish();require(targets=="all"||targets=="reader"||targets=="sender","targets must be all, reader or sender");require(diagnostics=="true"||diagnostics=="false","reader-diagnostics must be true or false");require(!fs::exists(out),"Build output already exists");require(!fs::is_regular_file(root/"cpp/timing_trace.hpp")||targets=="all","Timing update requires all pipeline binaries rebuilt together");budget(root,jobs);fs::create_directories(out);
 const bool bundle=load(root/"policy_profile.json").value("wire_schema",1)==2;
 if(bundle){
  require(targets=="all","Schema 2 requires the complete pipeline rebuilt together");
  require(inc==fs::canonical(root/"current_include"),"Schema 2 must compile its own verified consumer header tree");
  for(const auto&name:gos_bundle_patch_members())require(fs::is_regular_file(root/name),"Missing schema 2 build dependency: "+name);
 }
 verify_native_candidate(native);build_tool_placement();
 ros_env({},"/home/user/staircase_policy_ws/install/staircase_msgs");set("LD_LIBRARY_PATH","/home/user/staircase_direct_edges_test_20261017/lio_release/lib:"+env("LD_LIBRARY_PATH"));
 auto target=native/"CMakeFiles/staircase_estimation_robot_node.dir";Args includes=make_flags(target/"flags.make","CXX_INCLUDES"),extra=make_flags(ros/"CMakeFiles/staircase_estimation_robot_node.dir/flags.make","CXX_INCLUDES");includes.insert(includes.end(),extra.begin(),extra.end());includes.insert(includes.begin(),{"-I"+inc.string(),"-I"+(root/"cpp").string()});Args link=words(read(target/"link.txt"));auto begin=std::find_if(link.begin(),link.end(),[](const std::string&s){return s.rfind("-Wl,-rpath,",0)==0;});require(begin!=link.end(),"Missing native linker dependencies");Args libs=registered_message_link(Args(begin,link.end()),words(read(ros/"CMakeFiles/staircase_estimation_robot_node.dir/link.txt")));
 Json inputs=Json::object();for(auto&dir:{root/"cpp",inc})for(auto&f:fs::directory_iterator(dir))if(f.is_regular_file()&&(f.path().extension()==".cpp"||f.path().extension()==".hpp"))inputs[f.path().string()]=sha(f.path());for(auto&f:{target/"flags.make",target/"link.txt",ros/"CMakeFiles/staircase_estimation_robot_node.dir/flags.make",ros/"CMakeFiles/staircase_estimation_robot_node.dir/link.txt"})inputs[f.string()]=sha(f);
 for(const auto&name:{"policy_profile.json","edge_validation_profile.json","actor_contract_limits.json",
     "detector_parameters.json","spatial_prefilter_profile.json","registration_runtime_profile.json",
     "registration_criteria.json"})inputs[(root/name).string()]=sha(root/name);
 const Args core_objects=native_core_objects(target);if(targets!="sender"||diagnostics=="true")record_native_core_inputs(inputs,core_objects);
 if(fs::is_directory(native/"native_include")){
  require(std::find(includes.begin(),includes.end(),"-I"+(native/"native_include").string())!=includes.end(),"Candidate Native headers missing from consumer flags");
  for(const auto&f:fs::recursive_directory_iterator(native/"native_include"))if(f.is_regular_file())inputs[f.path().string()]=sha(f.path());
 }
 Args names=targets=="all"?Args{"reader","sender","registration"}:Args{targets};
 Json reused=Json::object();if(targets!="all")for(const auto& name:{"reader","sender","registration"}){if(targets==name)continue;auto source=root/"build"/(std::string("gos6d_")+name);reused[name]=sha(source);fs::copy_file(source,out/(std::string("gos6d_")+name));}
 auto compile=[&](const std::string&name,bool with_core,const std::string&output){
  Args a={"prlimit","--as=4294967296","--","g++","-O2","-ffp-contract=off","-DNDEBUG","-std=c++17"};a.insert(a.end(),includes.begin(),includes.end());a.insert(a.end(),{"-c",(root/"cpp"/(name+".cpp")).string(),"-o",(out/(name+".o")).string()});execute(a,{},600);
  Args l={"g++",(out/(name+".o")).string()};if(with_core)l.insert(l.end(),core_objects.begin(),core_objects.end());l.insert(l.end(),libs.begin(),libs.end());l.insert(l.end(),{"-o",(out/output).string()});execute(l,{},60);
 };
 for(size_t first=0;first<names.size();first+=jobs){std::vector<std::future<void>>workers;for(size_t i=first;i<std::min(names.size(),first+jobs);++i)workers.push_back(std::async(std::launch::async,[&,name=names[i]]{compile(name,name=="reader","gos6d_"+name);}));for(auto&w:workers)w.get();}
 Json diagnostic_bins=Json::object();if(fs::is_regular_file(root/"cpp/timing_trace_dump.cpp")){compile("timing_trace_dump",false,"timing_trace_dump");diagnostic_bins["timing_trace_dump"]=sha(out/"timing_trace_dump");compile("timing_policy_test",false,"timing_policy_test");execute({(out/"timing_policy_test").string()},{},60);diagnostic_bins["timing_policy_test"]=sha(out/"timing_policy_test");}
 if(fs::is_regular_file(root/"cpp/edge_proposals.hpp")){
  require(fs::is_regular_file(root/"cpp/climb_continuity_test.cpp"),"Climb continuity regression missing");
  compile("climb_continuity_test",false,"climb_continuity_test");
  execute({(out/"climb_continuity_test").string(),(root/"edge_validation_profile.json").string(),(root/"detector_parameters.json").string()},{},60);
  diagnostic_bins["climb_continuity_test"]=sha(out/"climb_continuity_test");
 }
 if(fs::is_regular_file(root/"cpp/source_identity.hpp")){
  require(fs::is_regular_file(root/"cpp/source_identity_test.cpp"),"Source identity test dependency missing");
  compile("source_identity_test",false,"source_identity_test");
  execute({(out/"source_identity_test").string()},{},60);
  diagnostic_bins["source_identity_test"]=sha(out/"source_identity_test");
 }
 if(fs::is_regular_file(root/"cpp/registration_timing.hpp")){
  require(fs::is_regular_file(root/"cpp/registration_timing_test.cpp"),"Registration timing test dependency missing");
  compile("registration_timing_test",false,"registration_timing_test");
  execute({(out/"registration_timing_test").string(),(out/"registration_timing_fixture.bin").string()},{},60);
  diagnostic_bins["registration_timing_test"]=sha(out/"registration_timing_test");
 }
 if(fs::is_regular_file(root/"cpp/spatial_front_roi_test.cpp")){
  compile("spatial_front_roi_test",false,"spatial_front_roi_test");
  execute({(out/"spatial_front_roi_test").string()},{},60);
  diagnostic_bins["spatial_front_roi_test"]=sha(out/"spatial_front_roi_test");
 }
 if(fs::is_regular_file(root/"cpp/current_cloud.hpp")){
  require(fs::is_regular_file(root/"cpp/current_support_test.cpp"),"Current support regression missing");
  compile("current_support_test",false,"current_support_test");
  execute({(out/"current_support_test").string(),(root/"edge_validation_profile.json").string(),(root/"detector_parameters.json").string()},{},60);
  diagnostic_bins["current_support_test"]=sha(out/"current_support_test");
  require(fs::is_regular_file(root/"cpp/native_current_support_test.cpp"),"Current support Native regression missing");
  compile("native_current_support_test",true,"native_current_support_test");
  execute({(out/"native_current_support_test").string(),(root/"detector_parameters.json").string(),(root/"edge_validation_profile.json").string()},{},60);
  diagnostic_bins["native_current_support_test"]=sha(out/"native_current_support_test");
 }
 if(fs::is_regular_file(root/"cpp/sim_alignment_test.cpp")){
  compile("sim_alignment_test",false,"sim_alignment_test");
  execute({(out/"sim_alignment_test").string(),(root/"edge_validation_profile.json").string(),(root/"actor_contract_limits.json").string()},{},60);
  diagnostic_bins["sim_alignment_test"]=sha(out/"sim_alignment_test");
  compile("direct_policy_packet_test",false,"direct_policy_packet_test");
  execute({(out/"direct_policy_packet_test").string()},{},60);
  diagnostic_bins["direct_policy_packet_test"]=sha(out/"direct_policy_packet_test");
 }
 if(diagnostics=="true"){
  for(const auto& name:{"ground_reference_test","native_height_test","registered_scan_replay"}){compile(name,std::string(name)!="ground_reference_test",name);diagnostic_bins[name]=sha(out/name);}
  for(const auto& name:{"ground_reference_test","native_height_test"})execute({(out/name).string(),(root/"detector_parameters.json").string(),(root/"edge_validation_profile.json").string()},{},60);
  if(fs::is_regular_file(root/"cpp/registered_scan_capture.cpp")){
   compile("registered_scan_capture",false,"registered_scan_capture");
   diagnostic_bins["registered_scan_capture"]=sha(out/"registered_scan_capture");
  }
  if(fs::is_regular_file(root/"cpp/ground_anchor_test.cpp")){
   compile("ground_anchor_test",true,"ground_anchor_test");
   execute({(out/"ground_anchor_test").string(),(root/"detector_parameters.json").string(),(root/"edge_validation_profile.json").string()},{},60);
   diagnostic_bins["ground_anchor_test"]=sha(out/"ground_anchor_test");
  }
 }
 if(fs::is_regular_file(root/"cpp/point_memory_live_test.cpp")){
  compile("point_memory_live_test",false,"point_memory_live_test");execute({(out/"point_memory_live_test").string()},{},60);
  compile("native_point_memory_test",true,"native_point_memory_test");execute({(out/"native_point_memory_test").string(),(root/"detector_parameters.json").string(),(root/"edge_validation_profile.json").string(),(root/"actor_contract_limits.json").string()},{},60);
  diagnostic_bins["point_memory_live_test"]=sha(out/"point_memory_live_test");diagnostic_bins["native_point_memory_test"]=sha(out/"native_point_memory_test");
 }
 if(bundle){
  compile("observation_bundle_test",false,"observation_bundle_test");
  execute({(out/"observation_bundle_test").string()},{},60);
  diagnostic_bins["observation_bundle_test"]=sha(out/"observation_bundle_test");
  compile("verify_run",false,"gos6d_verify_run");
  compile("verify_run_test",false,"verify_run_test");
  execute({(out/"verify_run_test").string(),fs::absolute(out/"gos6d_verify_run").string()},{},60);
  diagnostic_bins["verify_run_test"]=sha(out/"verify_run_test");
 }
 for(auto&[path,h]:inputs.items())require(sha(path)==h.get<std::string>(),"Build input changed: "+path);
 verify_native_candidate(native);
 if(!bundle){fs::copy_file(root/"build/gos6d_verify_run",out/"gos6d_verify_run");}
 Json bins=reused;for(auto&n:names)bins[n]=sha(out/("gos6d_"+n));bins["verify_run"]=sha(out/"gos6d_verify_run");write(out/"build_receipt.json",Json({{"implementation","cpp"},{"build_kind",targets=="all"?"all":targets+"_only"},{"inputs",inputs},{"include_flags",includes},{"binaries",bins},{"reused_binaries",reused},{"diagnostic_binaries",diagnostic_bins},{"wire_schema",bundle?2:1},{"jobs",jobs},{"motor_commands",0}}).dump(2)+"\n");require(fs::is_symlink(root/"build"),"GOS build pointer must be a symlink");fs::create_directory_symlink(fs::absolute(out),root/"build.next");fs::rename(root/"build.next",root/"build");std::cout<<"GOS_NATIVE_BUILD=PASS\n";
}
struct Child{pid_t pid;std::string ticks;fs::path exe;};
inline Json child_record(const Child&c){return {{"pid",c.pid},{"start_ticks",c.ticks},{"exe",c.exe.string()}};}
inline bool child_matches(const Child&c){try{return start_ticks(c.pid)==c.ticks&&fs::canonical("/proc/"+std::to_string(c.pid)+"/exe")==c.exe;}catch(...){return false;}}
inline Child spawn(const Args&a,const fs::path&log,int input=-1,int output=-1){pid_t p=fork();require(p>=0,"fork supervisor child");if(p==0){setsid();struct rlimit as{4ULL*1024*1024*1024,4ULL*1024*1024*1024};setrlimit(RLIMIT_AS,&as);struct rlimit size{32ULL*1024*1024,32ULL*1024*1024};setrlimit(RLIMIT_FSIZE,&size);int fd=open(log.c_str(),O_WRONLY|O_CREAT|O_EXCL,0600);if(fd<0)_exit(125);dup2(fd,2);dup2(output<0?fd:output,1);if(input>=0)dup2(input,0);else{int null=open("/dev/null",O_RDONLY);dup2(null,0);}close(fd);std::vector<char*>v;for(auto&s:a)v.push_back(const_cast<char*>(s.c_str()));v.push_back(nullptr);execvp(v[0],v.data());perror(v[0]);_exit(127);}Child c{p,start_ticks(p),{}};auto deadline=mono()+3.;while(mono()<deadline){try{auto exe=fs::canonical("/proc/"+std::to_string(p)+"/exe");if(exe==fs::canonical(a[0])){c.exe=exe;return c;}}catch(...){}std::this_thread::sleep_for(std::chrono::milliseconds(5));}kill(-p,SIGKILL);waitpid(p,nullptr,0);throw std::runtime_error("Child failed to exec "+a[0]);}
inline void stop_children(const std::vector<Child>&children){for(auto&c:children)if(child_matches(c))kill(-c.pid,SIGINT);auto end=mono()+5;for(;;){bool live=false;for(auto&c:children)if(child_matches(c))live=true;if(!live||mono()>end)break;std::this_thread::sleep_for(std::chrono::milliseconds(20));}for(auto&c:children){if(child_matches(c))kill(-c.pid,SIGKILL);waitpid(c.pid,nullptr,0);}}
inline void gos_source_environment(const fs::path&stage){
 // Match the proven LIO source transport. Reader/sender select their own profiles.
 set("FASTRTPS_DEFAULT_PROFILES_FILE",(stage/"direct_udp.xml").string());
 set("GOS_FORMAL_POLICY_OUTPUT","1");
}
inline void gos_run(Options&o){
 fs::path root=fs::canonical(o.need("--runtime")),stage=fs::canonical(o.need("--stage")),out=o.need("--output");int seconds=std::stoi(o.get("--seconds","0"));auto expected_mac=o.need("--expected-mac");auto sender_dds=fs::canonical(o.get("--sender-dds-profile",(root/"sender_udp_only.xml").string()));const bool diagnostics=diagnostic_switch(o.get("--diagnostics","off")),acceptance=diagnostic_switch(o.get("--acceptance","off"));configure_gos_diagnostics(diagnostics,acceptance,seconds);o.finish();require(fs::is_regular_file(sender_dds),"Sender DDS profile must be a regular file");require(udp_only_profile(read(sender_dds))==read(sender_dds),"Sender must explicitly disable builtin transports");board_mac(expected_mac);require(seconds==0||(seconds>=20&&seconds<=120),"duration=0 or 20..120");require(!fs::exists(out),"Output already exists");require(available_memory()>2ULL*1024*1024*1024,"GOS RAM below existing 4-process measured budget");
 auto resources=root/"gos_resources.json";if(fs::exists(resources)){gos_resource_profile(resources);require(geteuid()==0,"Resource-enabled GOS deployment requires sudo");gos_validate_big_cpus(load(resources));}
 auto build=root/"build";for(auto&n:{"reader","sender","registration"})require(fs::is_regular_file(build/(std::string("gos6d_")+n)),"Missing binary "+std::string(n));for(auto&p:{root/"policy_profile.json",stage/"direct_udp.xml",stage/"transport_udp.xml",stage/"lio_release/gos_lio.yaml"})require(fs::is_regular_file(p),"Missing config "+p.string());
 fs::create_directories(out.parent_path());fs::create_directory(out);fs::path lock_path=stage/".m20_gos_native.lock";int lock=open(lock_path.c_str(),O_CREAT|O_RDWR,0600);require(lock>=0&&flock(lock,LOCK_EX|LOCK_NB)==0,"GOS native supervisor already running");
 // All participants are identified below; there is no shell or Python runtime.
 ros_env({},root/"dependencies/staircase_msgs");gos_source_environment(stage);set("LD_LIBRARY_PATH",(stage/"lio_release/lib").string()+":"+env("LD_LIBRARY_PATH"));signals();
 int fds[2];require(pipe2(fds,O_CLOEXEC)==0,"packet pipe");std::vector<Child>children;Json records={{"extra_diagnostics",diagnostics},{"acceptance",acceptance},{"supervisor",getpid()},{"start_ticks",start_ticks(getpid())},{"exe",fs::canonical("/proc/self/exe").string()},{"implementation","cpp"},{"sender_dds_profile",sender_dds.string()},{"sender_dds_sha256",sha(sender_dds)},{"motor_commands",0}};
 try{
  auto start=[&](const std::string&name,const Args&a,int in=-1,int output=-1){auto c=spawn(a,out/(name+".log"),in,output);children.push_back(c);records[name]=child_record(c);write(out/"owned_processes.json",records.dump(2)+"\n");};
  start("sender",{(build/"gos6d_sender").string(),sender_dds.string(),std::to_string(seconds?seconds+10:0),(out/"sender.json").string(),(root/"policy_profile.json").string()},fds[0]);
  start("reader",{(build/"gos6d_reader").string(),(root/"detector_parameters.json").string(),(root/"edge_validation_profile.json").string(),(root/"actor_contract_limits.json").string(),(root/"policy_profile.json").string(),(stage/"direct_udp.xml").string(),std::to_string(seconds),(out/"reader.json").string()},-1,fds[1]);close(fds[0]);close(fds[1]);fds[0]=fds[1]=-1;
  start("registration",{(build/"gos6d_registration").string(),(root/"registration_runtime_profile.json").string(),(root/"policy_profile.json").string(),(root/"spatial_prefilter_profile.json").string(),(root/"registration_criteria.json").string(),(stage/"direct_udp.xml").string(),(stage/"direct_udp.xml").string(),std::to_string(seconds),out.string()});
  Args a={(stage/"lio_release/bin/super_lio_node").string(),"--ros-args","--params-file",(stage/"lio_release/gos_lio.yaml").string(),"-r","__node:=staircase_gos_lio"};for(auto&n:{"cloud_world","odom","imu/odom","robo/odom","path"}){a.push_back("-r");std::string s=n,dst=n;if(dst=="imu/odom")dst="imu_odom";if(dst=="robo/odom")dst="robo_odom";a.push_back("/lio/"+s+":=/staircase_gos_direct/lio/"+dst);}a.insert(a.end(),{"-r","/tf:=/staircase_gos_direct/lio/tf"});
  start("lio",a);
  if(fs::exists(resources)){gos_apply_resources(resources,out/"owned_processes.json",out/"resource_receipt.json");records["resource_profile_sha256"]=sha(resources);write(out/"owned_processes.json",records.dump(2)+"\n");}
  else{execute({"taskset","-apc","4,5",std::to_string(children.back().pid)});execute({"renice","-n","10","-p",std::to_string(children.back().pid)});}
  auto started=mono(),deadline=started+seconds+15;std::map<size_t,int>statuses;
  while(running){for(size_t i=0;i<children.size();++i){if(statuses.count(i))continue;int status=0;auto r=waitpid(children[i].pid,&status,WNOHANG);if(r==children[i].pid){require(seconds&&i<3&&mono()-started>=seconds-3&&WIFEXITED(status)&&WEXITSTATUS(status)==0,"Owned "+std::to_string(i)+" exited early or failed");statuses[i]=status;}}if(statuses.count(0)&&statuses.count(1)&&statuses.count(2))break;require(!seconds||mono()<deadline,"GOS finite deadline exceeded");std::this_thread::sleep_for(std::chrono::milliseconds(50));}
  if(running&&seconds&&acceptance)execute({(build/"gos6d_verify_run").string(),out.string()});
  stop_children(children);records["stopped"]=true;write(out/"owned_processes.json",records.dump(2)+"\n");
 }catch(...){if(fds[0]>=0)close(fds[0]);if(fds[1]>=0)close(fds[1]);stop_children(children);throw;}
 close(lock);
}
inline void owned_stop(Options&o){auto record=fs::canonical(o.need("--record"));o.finish();auto j=load(record);pid_t pid=j.at("supervisor");Child c{pid,j.at("start_ticks"),j.at("exe")};require(c.exe.filename()=="m20_deploy","Record is not a native deployment supervisor");if(child_matches(c)){require(kill(pid,SIGINT)==0,"stop failed");std::cout<<"STOP_REQUESTED pid="<<pid<<"\n";}else std::cout<<"STOP_NO_LIVE_MATCH\n";}
}
