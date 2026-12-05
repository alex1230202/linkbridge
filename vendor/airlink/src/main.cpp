#include "airlink.hpp"
#include <algorithm>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string_view>

using namespace air;
namespace {
using Clock=std::chrono::steady_clock;
constexpr std::array<Path,3> paths={{Path{0,{.85,.15}},Path{4,{.36,-.26}},Path{9,{-.19,.16}}}};
constexpr std::array<Path,1> flat={{Path{0,{1.,0.}}}};
double msec(Clock::duration d){return std::chrono::duration<double,std::milli>(d).count();}
unsigned num(std::string_view s,unsigned low,unsigned high){
    unsigned n=0;auto [ptr,err]=std::from_chars(s.data(),s.data()+s.size(),n);
    if(err!=std::errc{}||ptr!=s.data()+s.size()||n<low||n>high)throw std::invalid_argument("invalid numeric argument");
    return n;
}
Bytes hexin(std::string_view s){
    if(s.size()%2 || s.size()>2*max_payload)throw std::invalid_argument("HEX needs 0 to 1024 complete bytes");
    Bytes out;for(size_t i=0;i<s.size();i+=2){unsigned b;auto [p,e]=std::from_chars(s.data()+i,s.data()+i+2,b,16);if(e!=std::errc{}||p!=s.data()+i+2)throw std::invalid_argument("bad HEX");out.push_back(uint8_t(b));}
    return out;
}
std::string hexout(std::span<const uint8_t> b){std::string s;const char* h="0123456789abcdef";for(auto x:b){s+=h[x>>4];s+=h[x&15];}return s;}
std::ofstream output(const char* filename,std::ios::openmode mode=std::ios::out){
    std::ofstream o(filename,mode);if(!o)throw std::runtime_error("cannot open output");return o;
}
void check(const std::ostream& o){if(!o)throw std::runtime_error("write failed");}
IQ read8(const std::array<unsigned char,8>& a){
    float f[2];for(size_t j=0;j<2;++j){uint32_t v=0;for(size_t i=0;i<4;++i)v|=uint32_t(a[4*j+i])<<(8*i);f[j]=std::bit_cast<float>(v);}return IQ(f[0],f[1]);
}
void write_iq(std::ostream& o,std::span<const IQ> x){
    for(const auto& a:x)for(float y:{float(a.real()),float(a.imag())}){
        uint32_t v=std::bit_cast<uint32_t>(y);
        for(unsigned i=0;i<4;++i)o.put(char(uint8_t(v>>(i*8))));
    }
    check(o);
}
void event(std::ostream& o,const Frame& f,bool detail){
    o<<std::setprecision(9)<<"{\"start\":"<<f.start<<",\"seq\":"<<f.packet.seq<<",\"crc_ok\":"<<(f.crc_ok?"true":"false")
    <<",\"coded\":"<<(f.packet.coded?"true":"false")<<",\"cfo_bins\":"<<f.cfo_bins<<",\"cfo_alias\":"<<f.cfo_alias<<",\"sync\":"<<f.sync
    <<",\"evm_rms\":"<<f.evm<<",\"noise_var\":"<<f.noise<<",\"length\":"<<f.packet.payload.size();
    if(f.clock_ppm)o<<",\"clock_ppm\":"<<*f.clock_ppm<<",\"clock_shift_samples\":"<<*f.clock_shift;
    if(f.clock_fit_ppm)o<<",\"clock_fit_ppm\":"<<*f.clock_fit_ppm;
    if(f.refined_clock)o<<",\"clock_refined\":true,\"clock_search\":\""<<(f.local_retry?"local":"full")<<"\"";
    if(f.crc_ok)o<<",\"payload_hex\":\""<<hexout(f.packet.payload)<<"\"";
    if(detail){
        o<<",\"channel_abs\":[";for(size_t i=0;i<64;++i)o<<(i?",":"")<<f.channel[i];
        o<<"],\"constellation\":[";
        for(size_t i=0;i<f.constellation.size();++i)o<<(i?",":"")<<'['<<f.constellation[i].real()<<','<<f.constellation[i].imag()<<']';
        o<<']';
    }
    o<<"}\n";
}
void feed(Receiver& r,std::span<const IQ> x,size_t c){while(!x.empty()){auto n=std::min(c,x.size());r.push(x.first(n));x=x.subspan(n);}r.finish();}
void printstats(const Stats& s){
    std::cerr<<"samples="<<s.samples<<" candidates="<<s.candidates<<" training_reject="<<s.training_reject<<" header_reject="<<s.header_reject<<" header_valid="<<s.header_valid<<" crc_reject="<<s.crc_reject<<" truncated="<<s.truncated<<" accepted="<<s.accepted<<" clock_retries="<<s.clock_retries<<" clock_recovered="<<s.clock_recovered<<" retry_local="<<s.retry_local<<" retry_full="<<s.retry_full<<" payload_decodes="<<s.payload_decodes<<" peak_buffer_samples="<<s.peak_buffer<<'\n';
}
void decode_file(const char* pathname,size_t chunk,bool detail, bool wide,bool clock,bool refine,bool baseline){
    std::ifstream in(pathname,std::ios::binary);if(!in)throw std::runtime_error("cannot open IQ file");
    const auto filesize=std::filesystem::file_size(pathname);
    if(filesize%8)throw std::runtime_error("CF32 must contain complete 8-byte complex pairs");
    std::vector<unsigned char> raw(chunk*8);std::vector<IQ> v;v.reserve(chunk);
    Receiver r([&](Frame&& f){event(std::cout,f,detail);},{Equalizer::mmse,true,true,wide,clock,refine,!baseline,baseline});
    while(in.read(reinterpret_cast<char*>(raw.data()),std::streamsize(raw.size()))||in.gcount()){
        auto n=size_t(in.gcount());if(n%8)throw std::runtime_error("fragment at end of CF32 input");
        v.clear();
        for(size_t i=0;i<n;i+=8){std::array<unsigned char,8>a{};std::copy_n(raw.begin()+i,8,a.begin());v.push_back(read8(a));}
        r.push(v);
    }
    if(in.bad())throw std::runtime_error("CF32 read failed");
    r.finish();check(std::cout);printstats(r.stats());
}
struct Scenario {
    Packet packet;
    std::vector<IQ> samples;
    size_t start;
    double cfo, phase;
};
Scenario scenario(unsigned i,bool coded,double snr,std::span<const Path> channel,std::optional<double> override_cfo={}){
    std::mt19937_64 rng(847221ull+37ull*i);Scenario s;
    s.packet={uint16_t(i),coded,Bytes(96)};
    for(auto& b:s.packet.payload)b=uint8_t(rng()&255);
    s.start=93+rng()%177;s.cfo=(double(rng()%1601)-800)/1000.0;s.phase=(double(rng()%6284)-3142)/1000.0;
    if(override_cfo)s.cfo=*override_cfo;
    auto tx=transmit(s.packet);
    s.samples.resize(s.start+tx.size()+91);
    std::copy(tx.begin(),tx.end(),s.samples.begin()+s.start);
    s.samples=propagate(s.samples,channel,s.cfo,snr,78267913ull+i,s.phase);
    return s;
}
void demo(const char* iqpath,const char* jsonpath){
    const auto s=scenario(55,true,21,paths);
    {auto raw=output(iqpath,std::ios::binary);write_iq(raw,s.samples);}
    auto json=output(jsonpath);bool ok=false;
    Receiver r([&](Frame&& f){event(json,f,true);ok|=f.crc_ok&&f.packet.payload==s.packet.payload;});
    feed(r,s.samples,73);printstats(r.stats());check(json);
    if(!ok)throw std::runtime_error("demo byte comparison failed");
}
void bench(const char* file,unsigned trials){
    auto o=output(file);
    o<<"snr_db,mode,frames,accepted,fer,payload_rows,payload_bits,bit_errors,conditional_ber,mean_evm,cfo_mae_bins,timing_mae_samples,mean_ms,p95_ms,msps,peak_buffer\n";
    constexpr std::array modes={"uncoded","coded","zf","no_cfo","ideal_csi"};
    for(double snr:{2.,5.,8.,11.,14.,17.,20.,23.})for(size_t mode=0;mode<modes.size();++mode){
        unsigned accepted=0,seen=0;uint64_t errors=0,nbits=0,samples=0;double evm=0,cfo=0,timing=0,elapsed=0;size_t peak=0;
        std::vector<double> times;times.reserve(trials);
        for(unsigned i=0;i<trials;++i){
            auto s=scenario(i,mode!=0,snr,paths);
            std::optional<Frame> f;
            auto begin=Clock::now();
            if(mode==4){
                f=oracle(std::span(s.samples).subspan(s.start),s.packet.payload.size(),s.packet.coded,paths,s.cfo,snr,
                    s.phase+2*std::numbers::pi*s.cfo*double(s.start)/64);
            }else{
                Receiver r([&](Frame&& x){if(x.packet.seq==s.packet.seq&&x.packet.payload.size()==s.packet.payload.size()&&(!f||x.crc_ok))f=std::move(x);},
                    {mode==2?Equalizer::zf:Equalizer::mmse,mode!=3,true});
                feed(r,s.samples,197);peak=std::max(peak,r.stats().peak_buffer);
            }
            const auto dt=msec(Clock::now()-begin);times.push_back(dt);elapsed+=dt;samples+=s.samples.size();
            if(f){
                ++seen;
                accepted+=unsigned(f->crc_ok&&f->packet.payload==s.packet.payload);
                evm+=f->evm;cfo+=std::abs(f->cfo_bins-s.cfo);timing+=std::abs(double(f->start)-double(s.start));
                nbits+=s.packet.payload.size()*8;
                for(size_t j=0;j<f->packet.payload.size();++j)errors+=std::popcount(unsigned(f->packet.payload[j]^s.packet.payload[j]));
            }
        }
        std::sort(times.begin(),times.end());
        o<<std::setprecision(9)<<snr<<','<<modes[mode]<<','<<trials<<','<<accepted<<','<<double(trials-accepted)/trials<<','<<seen<<','<<nbits<<','<<errors<<',';
        if(nbits)o<<double(errors)/double(nbits);
        o<<',';if(seen)o<<evm/seen;
        o<<',';if(seen&&mode!=4)o<<cfo/seen;
        o<<',';if(seen&&mode!=4)o<<timing/seen;
        o<<','<<elapsed/trials<<','<<times[(95*trials+99)/100-1]<<','<<(mode==4?0:double(samples)/(1000*elapsed))<<','<<peak<<'\n';
    }
    check(o);
}
void bench_cfo(const char* file,unsigned trials){
    auto out=output(file);
    out<<"snr_db,cfo_bins,mode,frames,accepted,mean_cfo_abs_error,p95_ms\n";
    constexpr std::array<double,17> offsets={-5.4,-4.8,-4.,-3.2,-2.8,-2.,-1.2,-.8,0,.8,1.2,2.,2.8,3.2,4.,4.8,5.4};
    struct Result {unsigned passed{};double error{};std::vector<double> times;};
    for(double snr:{10.,18.})for(double offset:offsets){
        std::array<Result,2> result;
        for(unsigned i=0;i<trials;++i){
            const auto s=scenario(i,true,snr,paths,offset);
            for(unsigned j=0;j<2;++j){
                const unsigned m=(j+i)%2;auto& r=result[m];
                const auto begin=Clock::now();
                std::optional<double> estimate;
                Receiver rx([&](Frame&& f){
                    if(!estimate&&f.crc_ok&&f.packet.seq==s.packet.seq&&f.packet.payload==s.packet.payload)estimate=f.cfo_bins;
                },{Equalizer::mmse,true,true,m==1});
                feed(rx,s.samples,197);
                r.times.push_back(msec(Clock::now()-begin));
                if(estimate){++r.passed;r.error+=std::abs(*estimate-offset);}
            }
        }
        for(unsigned m=0;m<2;++m){
            auto& r=result[m];std::sort(r.times.begin(),r.times.end());
            out<<std::setprecision(9)<<snr<<','<<offset<<','<<(m?"wide":"narrow")<<','<<trials<<','<<r.passed<<',';
            if(r.passed)out<<r.error/r.passed;
            out<<','<<r.times[(95*trials+99)/100-1]<<'\n';
        }
    }
    check(out);
}
void bench_clock(const char* file,unsigned trials){
    auto out=output(file);
    out<<"snr_db,clock_ppm,mode,frames,accepted,mean_ppm_abs_error,p95_ms\n";
    constexpr std::array<int,13> offsets={-4000,-2000,-1000,-400,-100,-50,0,50,100,400,1000,2000,4000};
    struct Result {unsigned passed{},estimates{};double error{};std::vector<double> latency;};
    for(double snr:{14.,22.})for(int ppm:offsets){
        std::array<Result,2> result;
        for(unsigned i=0;i<trials;++i){
            std::mt19937_64 rng(62001u+i);
            Packet p{uint16_t(i),true,Bytes(1024)};
            for(auto& b:p.payload)b=uint8_t(rng());
            const double w=(double(rng()%6601)-3300)/1000;
            std::vector<IQ> padded(110+rng()%130);
            auto tx=transmit(p);padded.insert(padded.end(),tx.begin(),tx.end());padded.resize(padded.size()+128);
            auto multipath=propagate(padded,paths,0,std::numeric_limits<double>::infinity(),20);
            const auto samples=propagate(sample_clock(multipath,ppm),flat,w,snr,6891u+i,.82);
            for(unsigned j=0;j<2;++j){
                const unsigned m=(j+i)%2;auto& r=result[m];
                const auto begin=Clock::now();
                bool correct=false;std::optional<double> ppm_estimate;
                Receiver rx([&](Frame&& f){
                    if(f.crc_ok&&f.packet.seq==p.seq&&f.packet.payload==p.payload){correct=true;ppm_estimate=f.clock_ppm;}
                },{Equalizer::mmse,true,true,true,m==1,false});
                feed(rx,samples,197);r.latency.push_back(msec(Clock::now()-begin));
                if(correct)++r.passed;
                if(correct&&ppm_estimate){++r.estimates;r.error+=std::abs(*ppm_estimate-ppm);}
            }
        }
        for(unsigned m=0;m<2;++m){
            auto& r=result[m];std::sort(r.latency.begin(),r.latency.end());
            out<<std::setprecision(9)<<snr<<','<<ppm<<','<<(m?"tracked":"fixed")<<','<<trials<<','<<r.passed<<',';
            if(r.estimates)out<<r.error/r.estimates;
            out<<','<<r.latency[(95*trials+99)/100-1]<<'\n';
        }
    }
    check(out);
}
struct DiagCase{Packet packet;std::vector<IQ> noisy;size_t nominal_size;};
DiagCase diag_case(unsigned i,int ppm,double snr){
    std::mt19937_64 rng(62001u+i);
    Packet p{uint16_t(i),true,Bytes(1024)};
    for(auto& b:p.payload)b=uint8_t(rng());
    const double w=(double(rng()%6601)-3300)/1000;
    std::vector<IQ> padded(110+rng()%130);
    const auto tx=transmit(p);
    padded.insert(padded.end(),tx.begin(),tx.end());padded.resize(padded.size()+128);
    auto multipath=propagate(padded,paths,0,std::numeric_limits<double>::infinity(),20);
    return {std::move(p),propagate(sample_clock(multipath,ppm),flat,w,snr,6891u+i,.82),padded.size()};
}
std::vector<IQ> diag_oracle_clock(const DiagCase& d,int ppm){
    // Analysis-only reference: exact imposed rate, 24-tap Lanczos.
    // No receiver mode, and no use of the payload or exact frame start.
    auto sinc=[](double u){return std::abs(u)<1e-12?1.:std::sin(std::numbers::pi*u)/(std::numbers::pi*u);};
    std::vector<IQ> y(d.nominal_size);
    for(size_t n=0;n<y.size();++n){
        const double t=double(n)/(1+ppm*1e-6);const int j=int(t);
        for(int k=std::max(0,j-11);k<std::min(int(d.noisy.size()),j+13);++k){
            const double u=t-k;y[n]+=d.noisy[k]*(sinc(u)*sinc(u/12));
        }
    }
    return y;
}
void diagnose(const char* file,unsigned trials){
    auto o=output(file);
    o<<"cohort,snr_db,clock_ppm,trial,mode,outcome,candidates,training_reject,header_reject,header_valid,truncated,payload_bit_errors,clock_final_ppm,clock_fit_ppm,retry,recovered,decode_ms\n";
    const std::array scenarios={std::pair{14.,100},std::pair{14.,-100},std::pair{14.,0},std::pair{14.,1000},std::pair{18.,100},std::pair{22.,100}};
    constexpr std::array modes={"fixed","local_v12","refined_v13","known_rate"};
    for(auto [snr,ppm]:scenarios)for(unsigned cohort=0;cohort<2;++cohort)for(unsigned i=0;i<trials;++i){
        const auto d=diag_case(i+cohort*900,ppm,snr);
        const auto oracle_capture=diag_oracle_clock(d,ppm);
        for(unsigned j=0;j<4;++j){
            const unsigned mode=(j+i)%4; // Rotate run order, share identical raw IQ.
            std::optional<Frame> best;
            const auto begin=Clock::now();
            Receiver rx([&](Frame&& f){
                if(f.packet.seq==d.packet.seq&&f.packet.payload.size()==d.packet.payload.size()&&(!best||f.crc_ok))best=std::move(f);
            },{Equalizer::mmse,true,true, true,mode==1||mode==2,mode==2,false,true});
            feed(rx,mode==3?std::span(oracle_capture):std::span(d.noisy),197);
            const auto ms=msec(Clock::now()-begin);const auto s=rx.stats();
            std::string_view result=!s.candidates?"not_detected":!s.header_valid?
                (s.header_reject?"header_failed":"training_failed"):(!best?(s.truncated?"truncated":"unmatched_header"):"payload_crc_failed");
            std::optional<unsigned> bit_errors;
            if(best){
                bit_errors=0;
                for(size_t b=0;b<d.packet.payload.size();++b)*bit_errors+=std::popcount(unsigned(best->packet.payload[b]^d.packet.payload[b]));
                if(best->crc_ok)result=*bit_errors?"wrong_payload_crc_pass":"accepted";
            }
            o<<(cohort?"holdout":"original")<<','<<snr<<','<<ppm<<','<<i<<','<<modes[mode]<<','<<result<<','
             <<s.candidates<<','<<s.training_reject<<','<<s.header_reject<<','<<s.header_valid<<','<<s.truncated<<',';
            if(bit_errors)o<<*bit_errors;
            o<<',';if(best&&best->clock_ppm)o<<*best->clock_ppm;
            o<<',';if(best&&best->clock_fit_ppm)o<<*best->clock_fit_ppm;
            o<<','<<s.clock_retries<<','<<s.clock_recovered<<','<<ms<<'\n';
        }
    }
    check(o);
}
void diagnosis_sample(const char* iqpath,const char* expected){
    const auto d=diag_case(0,100,14.);
    auto raw=output(iqpath,std::ios::binary);write_iq(raw,d.noisy);
    auto gold=output(expected);
    gold<<"{\"seq\":"<<d.packet.seq<<",\"snr_db\":14,\"clock_ppm\":100,\"payload_hex\":\""<<hexout(d.packet.payload)<<"\"}\n";
    check(gold);
}
void bench_retry(const char* file,unsigned trials){
    auto o=output(file);
    o<<"cohort,snr_db,clock_ppm,trial,mode,accepted,payload_decodes,clock_retries,local_hits,full_searches,peak_buffer,ms\n";
    constexpr std::array modes={"v13_reference","fast_trellis_only","v14_local_retry"};
    constexpr std::array cases={std::pair{14.,100},std::pair{14.,-100},std::pair{14.,0},std::pair{14.,1000},std::pair{22.,100}};
    for(auto [snr,ppm]:cases)for(unsigned cohort=0;cohort<2;++cohort)for(unsigned i=0;i<trials;++i){
        const auto d=diag_case(i+cohort*900,ppm,snr);
        for(unsigned j=0;j<modes.size();++j){
            const unsigned m=(i+j)%modes.size();
            unsigned accepted=0;
            const auto begin=Clock::now();
            Receiver rx([&](Frame&& f){if(f.crc_ok&&f.packet.seq==d.packet.seq&&f.packet.payload==d.packet.payload)++accepted;},
                        {Equalizer::mmse,true,true,true,true,true,m==2,m==0});
            feed(rx,d.noisy,197);
            const auto ms=msec(Clock::now()-begin);const auto s=rx.stats();
            o<<(cohort?"holdout":"original")<<','<<snr<<','<<ppm<<','<<i<<','<<modes[m]<<','<<accepted<<','
             <<s.payload_decodes<<','<<s.clock_retries<<','<<s.retry_local<<','<<s.retry_full<<','<<s.peak_buffer<<','<<ms<<'\n';
        }
    }
    check(o);
}
void soak(const char* file,unsigned groups){
    auto o=output(file);
    std::vector<IQ> x(2237);
    std::vector<Packet> expected;
    for(unsigned i=0;i<groups;++i){
        auto stir=propagate(std::vector<IQ>(53+(i*113)%289),{},0,14,1044+i);
        x.insert(x.end(),stir.begin(),stir.end());
        const auto kind=i%3;
        auto bad=transmit({uint16_t(20000+i),kind!=0,Bytes(kind==0?47:1024,0xd1)});
        if(kind==0){std::fill(bad.begin()+400,bad.end(),IQ{});}
        if(kind==1){bad.resize(779);} 
        if(kind==2){bad.resize(539);std::fill(bad.begin()+240,bad.begin()+400,IQ{});}
        x.insert(x.end(),bad.begin(),bad.end());
        const auto d=diag_case(i,i%2?100:-100,14.);
        x.insert(x.end(),d.noisy.begin(),d.noisy.end());
        expected.push_back(d.packet);
    }
    // An incomplete final candidate also exercises end-of-stream cleanup.
    auto cut=transmit({63000,true,Bytes(1024,7)});cut.resize(901);
    x.insert(x.end(),cut.begin(),cut.end());
    o<<"chunk,samples,good_packets_expected,good_packets_exact,unexpected_accepted,reported_bad_crc,truncated,local_hits,full_searches,peak_buffer,ms\n";
    bool ok=true;
    for(size_t chunk:{1,197,4093}){
        std::vector<uint16_t> seen;size_t bad=0,extra=0;
        Receiver rx([&](Frame&& f){
            if(!f.crc_ok){++bad;return;}
            const auto n=unsigned(f.packet.seq);
            if(n<expected.size()&&f.packet.payload==expected[n].payload)seen.push_back(uint16_t(n));
            else ++extra;
        },{Equalizer::mmse,true,true,true,true,true,true,false});
        const auto begin=Clock::now();
        feed(rx,x,chunk);
        const auto ms=msec(Clock::now()-begin);const auto s=rx.stats();
        bool ordered=seen.size()==groups;
        for(size_t n=0;n<seen.size();++n)ordered&=seen[n]==n;
        ok&=ordered&&!extra&&s.peak_buffer<=32768&&s.truncated>0&&bad>0;
        o<<chunk<<','<<x.size()<<','<<groups<<','<<seen.size()<<','<<extra<<','<<bad<<','<<s.truncated<<','<<s.retry_local<<','<<s.retry_full<<','<<s.peak_buffer<<','<<ms<<'\n';
    }
    check(o);if(!ok)throw std::runtime_error("soak expected sequence, buffer or failure checks failed");
}
void usage(){
    std::cout<<"AirLink v1.4.0 | packet OFDM PHY\n"
    <<"  airlink encode PAYLOAD_HEX CAPTURE.cf32 [coded|uncoded]\n"
    <<"  airlink decode CAPTURE.cf32 [CHUNK_SAMPLES] [--detail] [--narrow] [--track-clock|--clock-local|--clock-v13]\n"
    <<"  airlink demo CAPTURE.cf32 FRAMES.jsonl\n"
    <<"  airlink bench SWEEP.csv [FRAMES_PER_POINT]\n"
    <<"  airlink bench-cfo CFO.csv [FRAMES_PER_POINT]\n"
    <<"  airlink bench-clock CLOCK.csv [FRAMES_PER_POINT]\n"
    <<"  airlink diagnose TRACE.csv [FRAMES_PER_POINT]\n"
    <<"  airlink diagnosis-sample WITNESS.cf32 EXPECTED.json\n"
    <<"  airlink bench-retry RETRY.csv [FRAMES_PER_POINT]\n"
    <<"  airlink soak STREAM.csv [GROUPS]\n";
}
}
int main(int argc,char** argv){
    try{
        if(argc==1||std::string_view(argv[1])=="--help"){usage();return 0;}
        const std::string_view cmd=argv[1];
        if(cmd=="encode"&&(argc==4||argc==5)){
            std::string_view mode=argc==5?argv[4]:"coded";if(mode!="coded"&&mode!="uncoded")throw std::invalid_argument("expected coded|uncoded");
            auto iq=transmit({1,mode=="coded",hexin(argv[2])});auto out=output(argv[3],std::ios::binary);write_iq(out,iq);
        }else if(cmd=="decode"&&(argc>=3&&argc<=7)){
            size_t c=4096;bool detail=false,wide=true,clock=false,refine=true,baseline=false,chunk_given=false;
            for(int i=3;i<argc;++i){if(std::string_view(argv[i])=="--detail")detail=true;else if(std::string_view(argv[i])=="--narrow")wide=false;else if(std::string_view(argv[i])=="--track-clock")clock=true;else if(std::string_view(argv[i])=="--clock-local"){clock=true;refine=false;}else if(std::string_view(argv[i])=="--clock-v13"){clock=true;baseline=true;refine=true;}else{if(chunk_given)throw std::invalid_argument("repeated chunk size");c=num(argv[i],1,65536);chunk_given=true;}}
            decode_file(argv[2],c,detail,wide,clock,refine,baseline);
        }else if(cmd=="demo"&&argc==4){
            if(std::filesystem::absolute(argv[2]).lexically_normal()==std::filesystem::absolute(argv[3]).lexically_normal())throw std::invalid_argument("use different output paths");
            demo(argv[2],argv[3]);
        }else if(cmd=="bench"&&(argc==3||argc==4)){
            bench(argv[2],argc==4?num(argv[3],1,2000):100);
        }else if(cmd=="bench-cfo"&&(argc==3||argc==4)){
            bench_cfo(argv[2],argc==4?num(argv[3],1,2000):60);
        }else if(cmd=="bench-clock"&&(argc==3||argc==4)){
            bench_clock(argv[2],argc==4?num(argv[3],1,2000):40);
        }else if(cmd=="diagnose"&&(argc==3||argc==4)){
            diagnose(argv[2],argc==4?num(argv[3],1,95):40);
        }else if(cmd=="diagnosis-sample"&&argc==4){
            if(std::filesystem::absolute(argv[2]).lexically_normal()==std::filesystem::absolute(argv[3]).lexically_normal())throw std::invalid_argument("use different output paths");
            diagnosis_sample(argv[2],argv[3]);
        }else if(cmd=="bench-retry"&&(argc==3||argc==4)){
            bench_retry(argv[2],argc==4?num(argv[3],1,200):40);
        }else if(cmd=="soak"&&(argc==3||argc==4)){
            soak(argv[2],argc==4?num(argv[3],3,240):120);
        }else{usage();return 2;}
    }catch(const std::exception& e){std::cerr<<"airlink: "<<e.what()<<'\n';return 1;}
}
