// Writes the two Bahrain body maps used by apex/body.cpp. CPU only, one file, no packages, no arguments.
//   cd bahrain/apex && g++ -O3 -std=c++17 ../analysis/bh_body_bake.cpp -o bh_body_bake && ./bh_body_bake
// Always bakes fresh, so an older map in assets is replaced. body() itself never writes maps.
#include "../apex/scene.cpp"
#include "../apex/body.cpp"
int main(){
    using namespace vehicle;
    if(!std::ifstream("body.cpp")||!std::ifstream("scene.h")){std::fprintf(stderr,"run this from bahrain/apex\n");return 2;}
    bakeTub();bakeCover();if(!present(AIRMAP))bakeAirbox();
    for(const char* f:{TUBMAP,COVERMAP}){
        std::ifstream i(f,std::ios::binary|std::ios::ate);const long long want=(long long)TEX*TEX*3+std::snprintf(nullptr,0,"P6\n%d %d\n255\n",TEX,TEX),got=i?(long long)i.tellg():-1;
        if(got!=want){std::fprintf(stderr,"%s: %lld bytes, expected %lld\n",f,got,want);return 1;}
        std::printf("%s %lld bytes\n",f,got);
    }
    return 0;
}
