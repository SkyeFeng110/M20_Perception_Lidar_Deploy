#pragma once
#include "json.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <cerrno>
#include <dlfcn.h>
#include <iomanip>
#include <spawn.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <unistd.h>
extern char **environ;
namespace m20deploy {
namespace fs=std::filesystem;
using Json=nlohmann::json;
using Args=std::vector<std::string>;
using Clock=std::chrono::steady_clock;
inline volatile std::sig_atomic_t running=1;
inline void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
inline std::string read(const fs::path&p){std::ifstream f(p);require(bool(f),"Cannot read "+p.string());return {std::istreambuf_iterator<char>(f),{}};}
inline std::string trim(std::string s){auto a=s.find_first_not_of(" \r\n\t"),b=s.find_last_not_of(" \r\n\t");return a==s.npos?"":s.substr(a,b-a+1);}
inline void write(const fs::path&p,const std::string&s){std::ofstream f(p);f<<s;require(bool(f),"Cannot write "+p.string());}
inline Json load(const fs::path&p){return Json::parse(read(p));}
inline std::string env(const char*k,const std::string&v=""){auto p=getenv(k);return p?p:v;}
inline void set(const std::string&k,const std::string&v){require(setenv(k.c_str(),v.c_str(),1)==0,"setenv "+k);}
inline double mono(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
inline double wall(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
inline void build_tool_placement(){
 cpu_set_t wanted,actual;CPU_ZERO(&wanted);for(int cpu=4;cpu<=7;++cpu)CPU_SET(cpu,&wanted);
 require(sched_setaffinity(0,sizeof(wanted),&wanted)==0,"Cannot place build on CPU 4-7");
 require(setpriority(PRIO_PROCESS,0,-10)==0,"Cannot set build nice=-10 (sudo required)");
 require(sched_getaffinity(0,sizeof(actual),&actual)==0&&CPU_EQUAL(&wanted,&actual),"Build CPU placement readback mismatch");
 require(getpriority(PRIO_PROCESS,0)==-10,"Build nice readback mismatch");
 std::cout<<"BUILD_CPU=4,5,6,7 nice=-10\n";
}
inline std::string quote(const std::string&s){std::string o="'";for(char c:s)o+=c=='\''?"'\\''":std::string(1,c);return o+"'";}
inline std::string command(const Args&a){std::string s;for(auto&v:a){if(!s.empty())s+=' ';s+=quote(v);}return s;}
inline Args words(const std::string&s){Args out;std::string w;char q=0;bool esc=false,active=false;for(char c:s){if(esc){w+=c;esc=false;active=true;}else if(c=='\\'&&q!='\''){esc=true;active=true;}else if(q){if(c==q)q=0;else w+=c;}else if(c=='\''||c=='"'){q=c;active=true;}else if(isspace(static_cast<unsigned char>(c))){if(active){out.push_back(w);w.clear();active=false;}}else{w+=c;active=true;}}require(!q&&!esc,"Unbalanced command flags");if(active)out.push_back(w);return out;}
struct Result{int code;std::string output;};
inline Result run(const Args&a,const fs::path&cwd={},int timeout_s=0,bool capture=false){
 require(!a.empty(),"empty command");int p[2]={-1,-1};if(capture)require(pipe(p)==0,"pipe failed");
 posix_spawn_file_actions_t actions;posix_spawn_file_actions_init(&actions);if(!cwd.empty())require(posix_spawn_file_actions_addchdir_np(&actions,cwd.c_str())==0,"spawn cwd failed");if(capture){posix_spawn_file_actions_addclose(&actions,p[0]);posix_spawn_file_actions_adddup2(&actions,p[1],1);posix_spawn_file_actions_adddup2(&actions,p[1],2);posix_spawn_file_actions_addclose(&actions,p[1]);}
 posix_spawnattr_t attr;posix_spawnattr_init(&attr);posix_spawnattr_setflags(&attr,POSIX_SPAWN_SETPGROUP);posix_spawnattr_setpgroup(&attr,0);std::vector<char*>v;for(auto&s:a)v.push_back(const_cast<char*>(s.c_str()));v.push_back(nullptr);pid_t pid=-1;int spawn_result=posix_spawnp(&pid,v[0],&actions,&attr,v.data(),environ);posix_spawn_file_actions_destroy(&actions);posix_spawnattr_destroy(&attr);if(spawn_result){if(capture){close(p[0]);close(p[1]);}throw std::runtime_error("Cannot execute "+a[0]+": "+strerror(spawn_result));}
 if(capture){close(p[1]);fcntl(p[0],F_SETFL,O_NONBLOCK);}auto start=Clock::now();int status=0;bool done=false,killed=false;std::string output;
 while(!done){if(capture){char b[8192];ssize_t n;while((n=::read(p[0],b,sizeof(b)))>0){require(output.size()+size_t(n)<=16*1024*1024,"command output quota exceeded");output.append(b,n);}}pid_t r=waitpid(pid,&status,WNOHANG);require(r>=0||errno==EINTR,"waitpid failed");done=r==pid;if(!done&&timeout_s&&std::chrono::duration<double>(Clock::now()-start).count()>timeout_s){kill(-pid,SIGKILL);killed=true;waitpid(pid,&status,0);done=true;}if(!done)std::this_thread::sleep_for(std::chrono::milliseconds(5));}
 if(capture){char b[8192];ssize_t n;while((n=::read(p[0],b,sizeof(b)))>0){require(output.size()+size_t(n)<=16*1024*1024,"command output quota exceeded");output.append(b,n);}close(p[0]);}
 return {killed?124:WIFEXITED(status)?WEXITSTATUS(status):128+WTERMSIG(status),output};
}
inline std::string checked(const Args&a,const fs::path&cwd={},int timeout=0){auto r=run(a,cwd,timeout,true);require(r.code==0,command(a)+" failed ("+std::to_string(r.code)+"): "+r.output);return r.output;}
// SSH diagnostics may precede sha256sum because subprocess output joins both
// streams. Accept exactly one complete record for the requested file.
inline bool sha256_record_matches(const std::string&output,const std::string&path,const std::string&expected){
 std::istringstream lines(output);std::string line;size_t matches=0;bool equal=false;
 while(std::getline(lines,line)){
  if(!line.empty()&&line.back()=='\r')line.pop_back();
  if(line.size()<66||line.substr(64,2)!="  "||line.substr(66)!=path)continue;
  if(!std::all_of(line.begin(),line.begin()+64,[](unsigned char c){return isxdigit(c);}))continue;
  ++matches;equal=line.substr(0,64)==expected;
 }
 return matches==1&&equal;
}
inline void execute(const Args&a,const fs::path&cwd={},int timeout=0){auto r=run(a,cwd,timeout);require(r.code==0,command(a)+" failed ("+std::to_string(r.code)+")");}
inline std::string sha(const fs::path&p){
 using Sha=unsigned char*(*)(const unsigned char*,size_t,unsigned char*);static Sha digest=[](){void* lib=dlopen("libcrypto.so.3",RTLD_NOW|RTLD_LOCAL);if(!lib)lib=dlopen("libcrypto.so.1.1",RTLD_NOW|RTLD_LOCAL);require(lib,"OpenSSL runtime unavailable");auto fn=reinterpret_cast<Sha>(dlsym(lib,"SHA256"));require(fn,"SHA256 unavailable");return fn;}();
 require(fs::file_size(p)<=512ULL*1024*1024,"SHA file quota exceeded: "+p.string());auto bytes=read(p);unsigned char hash[32];require(digest(reinterpret_cast<const unsigned char*>(bytes.data()),bytes.size(),hash),"SHA256 failed");std::ostringstream result;for(auto c:hash)result<<std::hex<<std::setw(2)<<std::setfill('0')<<int(c);return result.str();
}
inline bool beneath(const fs::path&p,const fs::path&root){auto a=fs::weakly_canonical(p),b=fs::weakly_canonical(root);auto i=a.begin();for(auto j=b.begin();j!=b.end();++j,++i)if(i==a.end()||*i!=*j)return false;return true;}
inline void verify_sums(const fs::path&root){std::istringstream f(read(root/"RELEASE_SHA256SUMS"));std::string line;size_t count=0;std::set<std::string>seen;while(std::getline(f,line)){require(line.size()>66&&line.substr(64,2)=="  ","Invalid checksum manifest");fs::path rel=line.substr(66);require(!rel.is_absolute()&&beneath(root/rel,root)&&seen.insert(rel.string()).second,"Unsafe/duplicate checksum path");require(sha(root/rel)==line.substr(0,64),"Checksum mismatch: "+rel.string());++count;}require(count>0,"Empty checksum manifest");}
inline std::string start_ticks(pid_t pid){auto s=read("/proc/"+std::to_string(pid)+"/stat");std::istringstream f(s.substr(s.rfind(')')+2));std::string w;for(int i=3;i<=22;++i){require(bool(f>>w),"invalid proc stat");if(i==22)return w;}throw std::runtime_error("invalid pid");}
inline void signals(){running=1;std::signal(SIGINT,[](int){running=0;});std::signal(SIGTERM,[](int){running=0;});}
inline void ros_env(const fs::path&ws={},const fs::path&msgs={}){
 Args prefixes;if(!ws.empty())for(auto&p:{ws/"install/m20_sdk_deploy",ws/"install/drdds"})if(fs::is_directory(p))prefixes.push_back(p.string());for(auto&p:{msgs,fs::path("/opt/robot"),fs::path("/opt/ros/foxy")})if(!p.empty()&&fs::is_directory(p))prefixes.push_back(p.string());
 std::string paths,libs,python;for(auto&p:prefixes){if(!paths.empty())paths+=':';paths+=p;for(auto&sub:{"lib","lib/aarch64-linux-gnu","lib/x86_64-linux-gnu"})if(fs::is_directory(fs::path(p)/sub)){if(!libs.empty())libs+=':';libs+=(fs::path(p)/sub).string();}if(fs::is_directory(fs::path(p)/"lib"))for(auto&f:fs::directory_iterator(fs::path(p)/"lib"))if(f.is_directory()&&f.path().filename().string().rfind("python",0)==0)for(auto&n:{"site-packages","dist-packages"})if(fs::is_directory(f.path()/n)){if(!python.empty())python+=':';python+=(f.path()/n).string();}}
 set("PYTHONPATH",python+(env("PYTHONPATH").empty()?"":":"+env("PYTHONPATH")));
 set("AMENT_PREFIX_PATH",paths);set("CMAKE_PREFIX_PATH",paths);set("LD_LIBRARY_PATH",libs+(env("LD_LIBRARY_PATH").empty()?"":":"+env("LD_LIBRARY_PATH")));set("ROS_DISTRO","foxy");set("ROS_VERSION","2");set("ROS_PYTHON_VERSION","3");set("ROS_LOCALHOST_ONLY","0");set("ROS_DOMAIN_ID","0");set("OPENBLAS_NUM_THREADS","1");set("OMP_NUM_THREADS","1");
}
inline uint64_t available_memory(){std::istringstream f(read("/proc/meminfo"));std::string k,unit;uint64_t n;while(f>>k>>n>>unit)if(k=="MemAvailable:")return n*1024;throw std::runtime_error("MemAvailable unavailable");}
inline void budget(const fs::path&out,int jobs){require(jobs>=1&&jobs<=2,"jobs must be 1 or 2");auto mem=available_memory();auto space=fs::space(out);std::cout<<"RESOURCE available_bytes="<<mem<<" disk_bytes="<<space.available<<" jobs="<<jobs<<" compiler_cap_bytes=4294967296 each; existing measured ARM build limit\n";require(mem>uint64_t(jobs)*4*1024*1024*1024ULL+1024*1024*1024ULL,"Insufficient RAM for bounded compile");require(space.available>512*1024*1024ULL,"Insufficient disk space");}
inline bool valid_name(const std::string&s){return !s.empty()&&s.size()<=100&&isalnum(static_cast<unsigned char>(s[0]))&&std::all_of(s.begin(),s.end(),[](unsigned char c){return isalnum(c)||c=='_'||c=='-'||c=='.';});}
inline void board_mac(const std::string&expected){require(expected.size()==17&&std::all_of(expected.begin(),expected.end(),[](unsigned char c){return isxdigit(c)||c==':';}),"Explicit expected board MAC required");bool matched=false;for(auto&f:fs::directory_iterator("/sys/class/net")){auto mac=trim(read(f.path()/"address"));std::cout<<"BOARD_INTERFACE="<<f.path().filename()<<" MAC="<<mac<<'\n';if(mac==expected)matched=true;}require(matched,"Board MAC mismatch; refusing target operation");}
struct Options{std::map<std::string,std::string>v;std::set<std::string>used;Options(int argc,char**argv){for(int i=2;i<argc;++i){std::string k=argv[i];require(k.rfind("--",0)==0&&i+1<argc,"Options require --name value pairs");require(v.emplace(k,argv[++i]).second,"Duplicate option: "+k);}}std::string get(const std::string&k,const std::string&def=""){used.insert(k);auto i=v.find(k);return i==v.end()?def:i->second;}std::string need(const std::string&k){auto s=get(k);require(!s.empty(),"Required "+k);return s;}void finish(){for(auto&[k,val]:v)require(used.count(k),"Unknown option: "+k);}};
}
