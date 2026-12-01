#include "gos_resources.hpp"
int main(int argc,char** argv){try{m20deploy::require(argc>1&&std::string(argv[1])=="apply","Usage: m20_gos_resources apply --profile FILE --record FILE --output FILE --expected-mac MAC");m20deploy::Options o(argc,argv);m20deploy::gos_resources_command(o);return 0;}catch(const std::exception& e){std::cerr<<"GOS_RESOURCES=FAIL "<<e.what()<<'\n';return 1;}}
