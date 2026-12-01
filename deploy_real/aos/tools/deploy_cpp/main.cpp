#include "gos.hpp"
#include "package.hpp"
using namespace m20deploy;
int main(int argc,char**argv){try{
 if(argc<2||std::string(argv[1])=="--help"){std::cout<<"m20_deploy <stage|deploy|verify|aos-alignment-prepare|aos-build|aos-preflight|aos-run|aos-watch|gos-build|gos-native-build|gos-native-bundle-build|gos-udp-profile|gos-run|stop|check-session> [--option value ...]\nNative C++ deployment; physical run requires board-local tmux and interactive SDK_READY / AOS_RUN.\n";return argc<2?2:0;}
 std::string mode=argv[1];Options o(argc,argv);
 if(mode=="aos-alignment-prepare")aos_alignment_prepare(o);else if(mode=="gos-prepare")gos_prepare(o);else if(mode=="gos-build")gos_build(o);else if(mode=="gos-native-build")gos_native_build(o);else if(mode=="gos-native-bundle-build")gos_native_bundle_build(o);else if(mode=="gos-udp-profile")gos_udp_profile(o);else if(mode=="gos-run")gos_run(o);else if(mode=="stop")owned_stop(o);else if(mode=="aos-build")aos_build(o);else if(mode=="aos-watch")aos_watch(o);else if(mode=="aos-preflight"||mode=="aos-run")aos_control(o,mode=="aos-run");else if(mode=="stage"||mode=="deploy")package_command(o,mode=="deploy");else if(mode=="verify"){auto ws=fs::canonical(o.need("--release"));o.finish();gos_manifest(ws);verify_sums(ws);std::cout<<"RELEASE_VERIFY=PASS\n";}else if(mode=="check-session"){o.finish();require(durable_session(),"Not inside board-local tmux");std::cout<<"AOS_DURABLE_SESSION=PASS scope=no_joint_commands\n";}else throw std::runtime_error("Unknown command: "+mode);
 return 0;
 }catch(const std::exception&e){std::cerr<<"M20_DEPLOY=FAIL "<<e.what()<<'\n';return 1;}}
