// Narrow native entry for preparing/building a reader candidate without
// rebuilding or replacing the running supervisor, sender or registration.
#include "gos.hpp"
int main(int argc,char**argv){try{
    m20deploy::require(argc>=2,"gos-prepare|gos-build|gos-native-build|gos-native-bundle-build [options]");
    m20deploy::Options options(argc,argv);
    if(std::string(argv[1])=="gos-prepare")m20deploy::gos_prepare(options);
    else if(std::string(argv[1])=="gos-build")m20deploy::gos_build(options);
    else if(std::string(argv[1])=="gos-native-build")m20deploy::gos_native_build(options);
    else if(std::string(argv[1])=="gos-native-bundle-build")m20deploy::gos_native_bundle_build(options);
    else throw std::runtime_error("gos-prepare|gos-build|gos-native-build|gos-native-bundle-build [options]");
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
