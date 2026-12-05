#include "airlink.hpp"
#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
int main(int argc,char** argv){
    if(argc!=2){std::cerr<<"usage: tx_fixture DIR\n";return 2;}
    std::filesystem::path dir(argv[1]);
    std::filesystem::create_directories(dir);
    std::mt19937_64 rng(43982351);
    std::ofstream manifest(dir/"packets.tsv");
    std::ofstream raw(dir/"baseband.cf32",std::ios::binary);
    if(!manifest||!raw){std::cerr<<"cannot write fixture\n";return 1;}
    auto write=[&](air::IQ a){for(const float x:{float(a.real()),float(a.imag())}){
        auto bits=std::bit_cast<uint32_t>(x);
        for(int b=0;b<4;++b)raw.put(char(uint8_t(bits>>(8*b))));
    }};
    uint64_t start=0;
    auto pad=[&](size_t count){for(size_t i=0;i<count;++i)write({});start+=count;};
    pad(137);
    manifest<<"seq\tstart\tlength\texpected_hex\n";
    for(unsigned i=0;i<16;++i){
        air::Bytes b(14+(i*31)%89);
        for(auto& v:b)v=uint8_t(rng());
        const auto seq=uint16_t(700+i);
        auto wave=air::transmit({seq,true,b});
        manifest<<std::dec<<seq<<'\t'<<start<<'\t'<<wave.size()<<'\t'<<std::hex<<std::setfill('0');
        for(auto v:b)manifest<<std::setw(2)<<unsigned(v);
        manifest<<'\n';
        for(auto a:wave)write(a);
        start+=wave.size();
        pad(93+(i*13)%79);
    }
    pad(512);
    raw.flush();manifest.flush();
    return raw&&manifest?0:1;
}
