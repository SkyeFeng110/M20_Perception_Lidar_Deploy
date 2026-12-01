#include "gos_resources.hpp"
using namespace m20deploy;
int main(int argc,char** argv){fs::path dir;try{
 require(argc==2,"Profile argument");char name[]="/tmp/m20_resources_test.XXXXXX";dir=mkdtemp(name);auto good=gos_resource_profile(argv[1]);unsigned checks=1;
 auto rejects=[&](Json j){write(dir/"profile.json",j.dump());bool rejected=false;try{gos_resource_profile(dir/"profile.json");}catch(...){rejected=true;}require(rejected,"Unsafe profile accepted");++checks;};
 auto bad=good;bad["quiet_units"].push_back("ssh.service");rejects(bad);
 bad=good;bad["quiet_units"].push_back("rsdriver-network.service");rejects(bad);
 bad=good;bad["roles"]["sender"]["cpus"]={4,4};rejects(bad);
 bad=good;bad["roles"]["sender"]["cpus"]={-1};rejects(bad);
 bad=good;bad["roles"]["registration"]["nice"]=-20;rejects(bad);
 bad=good;bad["roles"].erase("lio");rejects(bad);
 Json self={{"pid",getpid()},{"start_ticks",start_ticks(getpid())},{"exe",fs::canonical("/proc/self/exe").string()}};
 require(gos_owned_matches(self),"Live process identity probe failed");++checks;self["start_ticks"]="0";require(!gos_owned_matches(self),"Reused PID accepted");++checks;
 self["start_ticks"]=start_ticks(getpid());self["exe"]="/wrong/executable";require(!gos_owned_matches(self),"Wrong executable accepted");++checks;
 fs::remove_all(dir);std::cout<<"GOS_RESOURCE_TEST=PASS checks="<<checks<<" no_service_or_scheduler_changes=true\n";return 0;
 }catch(const std::exception& e){if(!dir.empty())fs::remove_all(dir);std::cerr<<e.what()<<'\n';return 1;}}
