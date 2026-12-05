#include "airlink.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <utility>

namespace air {
namespace {
constexpr double pi=std::numbers::pi, q=std::numbers::sqrt2/2;
constexpr std::array<int,4> pilots={-21,-7,7,21};
int bin(int k){return (k+64)%64;}
const auto active=[] { std::array<int,52> out{}; size_t i=0; for(int k=-26;k<=26;++k) if(k) out[i++]=k; return out; }();
bool pilot(int k){return std::find(pilots.begin(),pilots.end(),k)!=pilots.end();}
double sign(int k,size_t n){return ((unsigned(k+32)*0x9e3779b9u+unsigned(n)*0x85ebca6bu)>>31)?-1:1;}
std::array<IQ,64> training(bool short_symbol) {
    std::array<IQ,64> s{}; uint32_t p=0x1db7e5a3u;
    for(int k:active){p^=p<<13;p^=p>>17;p^=p<<5;if(!short_symbol || k%2==0) s[bin(k)]=(p&1)?1.0:-1.0;}
    return s;
}
const auto long_f=training(false), long_t=transform(long_f,true), short_f=training(true);
void append(std::vector<IQ>& out,const std::array<IQ,64>& f){
    auto x=transform(f,true); out.insert(out.end(),x.end()-cp,x.end()); out.insert(out.end(),x.begin(),x.end());
}
void le(Bytes& a,uint32_t x,size_t n){ for(size_t i=0;i<n;++i) a.push_back(uint8_t(x>>(8*i))); }
uint32_t readle(const Bytes& a,size_t start,size_t n){uint32_t x=0;for(size_t i=0;i<n;++i)x|=uint32_t(a.at(start+i))<<(8*i);return x;}
Bytes bits(const Bytes& a){Bytes v;v.reserve(a.size()*8);for(auto b:a)for(int k=7;k>=0;--k)v.push_back((b>>k)&1);return v;}
Bytes unbits(std::span<const uint8_t> b){Bytes out(b.size()/8);for(size_t i=0;i<out.size()*8;++i)out[i/8]=uint8_t((out[i/8]<<1)|b[i]);return out;}
uint8_t parity(unsigned x){return uint8_t(std::popcount(x)&1);}
// Four-node Lagrange interpolator, offsets -1,0,1,2.
IQ cubic(IQ a,IQ b,IQ c,IQ d,double t){
    return a*(-t*(t-1)*(t-2)/6)+b*((t+1)*(t-1)*(t-2)/2)
          +c*(-(t+1)*t*(t-2)/2)+d*((t+1)*t*(t-1)/6);
}
// Eight-tap, 512-phase Lanczos receive interpolator. The simulator
// intentionally uses a different kernel.
const auto& clock_kernel(double t){
    static const auto bank=[] {
        std::array<std::array<double,8>,513> b{};
        auto sinc=[](double x){return std::abs(x)<1e-12?1.:std::sin(pi*x)/(pi*x);};
        for(size_t n=0;n<b.size();++n){
            double sum=0;
            for(size_t i=0;i<8;++i){
                const double d=double(n)/512-(double(i)-3);
                b[n][i]=std::abs(d)<4?sinc(d)*sinc(d/4):0;
                sum+=b[n][i];
            }
            for(auto& w:b[n])w/=sum;
        }
        return b;
    }();
    return bank[size_t(std::llround(512*t))];
}
constexpr size_t per_symbol=96;
size_t symbols(size_t n){return (n+per_symbol-1)/per_symbol;}
size_t payload_bits(size_t n,bool coded){return coded?2*((n+4)*8+6):(n+4)*8;}
void modulate(std::vector<IQ>& out,const Bytes& data){
    const auto count=symbols(data.size());size_t i=0;
    for(size_t n=0;n<count;++n){
        std::array<IQ,64> f{};
        for(auto k:active) {
            if(pilot(k)){f[bin(k)]=sign(k,n);continue;}
            double a=i<data.size() && data[i]?-q:q; ++i;
            double b=i<data.size() && data[i]?-q:q; ++i;
            f[bin(k)]={a,b};
        }
        append(out,f);
    }
}
Bytes viterbi_run(std::span<const double>,bool);
Bytes decode(std::span<const double> ll,size_t n,bool coded,bool reference=false){
    if(coded)return unbits(viterbi_run(ll.first(payload_bits(n,true)),reference));
    Bytes b(payload_bits(n,false));std::transform(ll.begin(),ll.begin()+b.size(),b.begin(),[](double x){return x<0;});
    return unbits(b);
}
}
std::array<IQ,64> transform(std::array<IQ,64> a,bool inverse){
    for(size_t i=1,j=0;i<64;++i){size_t bit=32;for(;j&bit;bit>>=1)j^=bit;j^=bit;if(i<j)std::swap(a[i],a[j]);}
    for(size_t n=2;n<=64;n*=2){auto wn=std::polar(1.0,(inverse?2:-2)*pi/double(n));for(size_t i=0;i<64;i+=n){IQ w=1;for(size_t j=0;j<n/2;++j){auto u=a[i+j],v=w*a[i+j+n/2];a[i+j]=u+v;a[i+j+n/2]=u-v;w*=wn;}}}
    for(auto& x:a)x/=8.0;
    return a;
}
uint32_t crc32(std::span<const uint8_t> a){
    uint32_t x=0xffffffffu;for(auto b:a){x^=b;for(int j=0;j<8;++j)x=(x>>1)^((x&1)?0xedb88320u:0u);}
    return x^0xffffffffu;
}
Bytes convolution(std::span<const uint8_t> b){
    Bytes out;out.reserve(2*(b.size()+6));unsigned s=0;
    for(size_t i=0;i<b.size()+6;++i){s=((s<<1)|(i<b.size()?b[i]&1:0))&127;out.push_back(parity(s&0171));out.push_back(parity(s&0133));}
    return out;
}
namespace {
Bytes viterbi_run(std::span<const double> m,bool reference){
    if(m.size()%2 || m.size()<12)throw std::invalid_argument("invalid soft stream");
    std::array<double,64> score{},next{};
    score.fill(-std::numeric_limits<double>::infinity());score[0]=0;
    std::vector<std::array<uint8_t,64>> trace(m.size()/2);
    static constexpr auto signs=[] {
        std::array<std::array<bool,2>,32> a{};
        for(unsigned p=0;p<32;++p)a[p]={bool(std::popcount((2*p)&0171u)&1),bool(std::popcount((2*p)&0133u)&1)};
        return a;
    }();
    for(size_t i=0;i<trace.size();++i){
        if(reference)for(unsigned n=0;n<64;++n){
            auto branch=[&](unsigned r){return score[r>>1]+(parity(r&0171)?-m[2*i]:m[2*i])+(parity(r&0133)?-m[2*i+1]:m[2*i+1]);};
            const double a=branch(n),b=branch(n|64);
            trace[i][n]=uint8_t((n>>1)|(b>a?32:0));next[n]=std::max(a,b);
        }else{
            const double m0=m[2*i],m1=m[2*i+1];
            for(unsigned p=0;p<32;++p){
                const double x=signs[p][0]?-m0:m0,y=signs[p][1]?-m1:m1;
                const double low=score[p],high=score[p+32];
                const double a=(low+x)+y,b=(high-x)-y,c=(low-x)-y,d=(high+x)+y;
                trace[i][2*p]=uint8_t(p|(b>a?32:0));next[2*p]=std::max(a,b);
                trace[i][2*p+1]=uint8_t(p|(d>c?32:0));next[2*p+1]=std::max(c,d);
            }
        }
        score=next;
    }
    Bytes b(trace.size());unsigned s=0;
    for(size_t i=trace.size();i-->0;){b[i]=s&1;s=trace[i][s];}
    b.resize(b.size()-6);return b;
}
}
Bytes viterbi(std::span<const double> m){return viterbi_run(m,false);}
std::vector<IQ> transmit(const Packet& p){
    if(p.payload.size()>max_payload)throw std::invalid_argument("payload > 1024 bytes");
    Bytes head;le(head,uint32_t(p.payload.size())|(p.coded?0x8000u:0u),2);le(head,p.seq,2);le(head,crc32(head),2);
    Bytes body=p.payload;le(body,crc32(p.payload),4);
    std::vector<IQ> out;out.reserve(symbol*(5+symbols(payload_bits(p.payload.size(),p.coded))));
    append(out,short_f);append(out,long_f);append(out,long_f);
    modulate(out,convolution(bits(head)));
    auto v=bits(body);modulate(out,p.coded?convolution(v):v);
    return out;
}
std::vector<IQ> sample_clock(std::span<const IQ> x,double ppm){
    if(!std::isfinite(ppm)||std::abs(ppm)>10000)throw std::invalid_argument("clock mismatch must be within 10000 ppm");
    const double ratio=1+ppm*1e-6;
    std::vector<IQ> y(size_t(std::ceil(double(x.size())/ratio)));
    const auto z=[&](int64_t i){return i>=0&&size_t(i)<x.size()?x[size_t(i)]:IQ{};};
    for(size_t i=0;i<y.size();++i){
        const double t=i*ratio;const auto n=int64_t(std::floor(t));
        y[i]=cubic(z(n-1),z(n),z(n+1),z(n+2),t-double(n));
    }
    return y;
}
std::vector<IQ> propagate(std::span<const IQ> x,std::span<const Path> paths,double cfo,double snr,uint64_t seed,double phase){
    if(!std::isfinite(cfo)||!std::isfinite(phase)||std::isnan(snr))throw std::invalid_argument("invalid channel");
    for(const auto& p:paths)if(p.delay>65536 || !std::isfinite(p.gain.real()) || !std::isfinite(p.gain.imag()))throw std::invalid_argument("invalid path");
    std::vector<IQ> y(x.size());
    for(const auto& p:paths)for(size_t n=p.delay;n<y.size();++n)y[n]+=x[n-p.delay]*p.gain;
    std::mt19937_64 rng(seed);std::normal_distribution<double> gauss;
    // Noise is referenced to unit complex-sample power, excluding any inserted gaps.
    double sd=std::sqrt(0.5*std::pow(10.0,-snr/10));
    if(!std::isfinite(sd))throw std::invalid_argument("noise level out of range");
    IQ ph=std::polar(1.0,phase),step=std::polar(1.0,2*pi*cfo/64);
    for(auto& a:y){double re=gauss(rng),im=gauss(rng);a=a*ph+sd*IQ{re,im};ph*=step;}
    return y;
}
Receiver::Receiver(Sink sink,Options options):sink_(std::move(sink)),opts_(options){if(!sink_)throw std::invalid_argument("receiver needs a sink");}
std::array<IQ,64> Receiver::spectrum(uint64_t first,double w,uint64_t origin) const {
    std::array<IQ,64> a{};IQ ph=std::polar(1.0,-w*double(first-origin)),step=std::polar(1.0,-w);
    for(size_t i=0;i<64;++i){a[i]=sample(first+i)*ph;ph*=step;}
    return transform(a);
}
std::optional<Receiver::Candidate> Receiver::train(uint64_t anchor,double w,bool& training_match) const {
    double best=0;uint64_t peak=0;int alias=0;
    // Short-lag phase is modulo two bins. Search five aliases against the
    // known long symbol. The second copy must corroborate the first one.
    // Index input once per candidate, reusing the modulo-CFO rotation.
    if(opts_.wide_cfo){
        constexpr size_t begin=48,last=144, count=last-begin+80+64;
        std::array<IQ,count> base{};
        std::array<double,count+1> e{};
        auto step=std::polar(1.,-w);
        IQ ph=1;
        for(size_t i=0;i<count;++i){base[i]=sample(anchor+begin+i)*ph;ph*=step;e[i+1]=e[i]+std::norm(base[i]);}
        static const auto bank=[]{
            std::array<std::array<IQ,64>,5> b{};
            for(int m=-2;m<=2;++m)for(size_t i=0;i<64;++i)b[m+2][i]=std::conj(long_t[i])*std::polar(1.,-2*pi*double(2*m)*double(i)/64);
            return b;
        }();
        for(int m=-2;m<=2;++m)for(size_t n=0;n<=last-begin;++n){
            IQ a{},b{};
            const auto& ref=bank[m+2];
            for(size_t i=0;i<64;++i)a+=base[n+i]*ref[i];
            const double ar=std::norm(a)/(52*(e[n+64]-e[n]+1e-20));
            if(ar<=best || ar<.24)continue;
            for(size_t i=0;i<64;++i)b+=base[n+80+i]*ref[i];
            const double br=std::norm(b)/(52*(e[n+144]-e[n+80]+1e-20));
            const double merit=std::min(ar,br);
            if(merit>best){best=merit;peak=anchor+begin+n;alias=m;}
        }
        w+=2*pi*double(2*alias)/64;
    }else{
        const auto step=std::polar(1.0,-w);
        for(uint64_t n=anchor+48;n<=anchor+144;++n){
            IQ p{},ph=1;double e=0;
            for(size_t i=0;i<64;++i){auto s=sample(n+i);p+=s*ph*std::conj(long_t[i]);e+=std::norm(s);ph*=step;}
            const double metric=std::norm(p)/(52*(e+1e-20));
            if(metric>best){best=metric;peak=n;}
        }
    }
    if(best<0.24)return std::nullopt;
    training_match=true;
    return complete_training(peak,w,alias,best);
}
std::optional<Receiver::Candidate> Receiver::complete_training(uint64_t peak,double w,int alias,double merit) const {
    if(peak<4 || peak+300>stats_.samples)return std::nullopt;
    Candidate c;c.first=peak-4;c.sync=merit;c.alias=alias;
    IQ refine{};
    for(size_t i=0;i<64;++i)refine+=std::conj(sample(c.first+i))*sample(c.first+i+80);
    const double delta=std::remainder(std::arg(refine)-w*80,2*pi)/80;
    c.cfo=w+std::clamp(delta,-pi/80,pi/80);
    const double use=opts_.correct_cfo?c.cfo:0;
    const auto a=spectrum(c.first,use,c.first),b=spectrum(c.first+80,use,c.first);
    for(size_t k=0;k<64;++k)if(std::norm(long_f[k])>0){c.h[k]=0.5*(a[k]+b[k])/long_f[k];c.noise+=std::norm(a[k]-b[k]);}
    c.noise=std::max(1e-8,c.noise/104);
    const auto header=[&](Tracker* tracker)->bool{
        const auto m=soft(c,c.first+160,2,nullptr,tracker);
        if(!m)return false;
        const auto h=unbits(viterbi_run(std::span(*m).first(108),opts_.reference_trellis));
        const unsigned encoded=readle(h,0,2);
        if((crc32(std::span(h).first(4))&0xffffu)!=readle(h,4,2) || (encoded&0x7fffu)>max_payload)return false;
        c.length=encoded&0x7fffu;c.packet.seq=uint16_t(readle(h,2,2));c.packet.coded=bool(encoded&0x8000);
        return true;
    };
    if(opts_.track_clock){
        if(!header(&c.tracker)){
            c.tracker={};
            if(!header(nullptr))return std::nullopt;
        }
    }else if(!header(nullptr))return std::nullopt;
    return c;
}
void Receiver::Tracker::observe(double target){
    const double x=double(seen++);
    if(x<8)return; // Ignore loop acquisition at packet start.
    ++used;sx+=x;sy+=target;sxx+=x*x;sxy+=x*target;
}
std::optional<double> Receiver::Tracker::fitted_step() const{
    if(used<18)return std::nullopt;
    const double n=double(used), slope=(n*sxy-sx*sy)/(n*sxx-sx*sx);
    if(!std::isfinite(slope)||std::abs(slope)>.48)return std::nullopt;
    return 1+slope/symbol;
}
std::optional<Frame> Receiver::retry_clock(const Candidate& c,const Tracker& state,size_t data_symbols){
    const auto step=state.fitted_step();
    if(!step || std::abs(*step-1)<10e-6)return std::nullopt;
    const uint64_t start=c.first>92?c.first-92:0;
    const uint64_t oldest=stats_.samples>capacity?stats_.samples-capacity:0;
    const uint64_t origin=std::max(oldest,start>32?start-32:0);
    if(origin>start)return std::nullopt;
    const size_t nominal=(data_symbols+5)*symbol+size_t(start-origin)+30;
    const uint64_t tail=stats_.samples;
    std::vector<IQ> corrected;corrected.reserve(nominal);
    for(size_t i=0;i<nominal;++i){
        const double t=double(i)*(*step);
        const auto j=int64_t(std::floor(t)), n=int64_t(origin)+j;
        if(n>=int64_t(tail))break;
        const auto& weights=clock_kernel(t-double(j));
        IQ sum{};
        for(int k=0;k<8;++k){
            const auto u=n+k-3;
            if(u>=int64_t(oldest)&&u<int64_t(tail))sum+=sample(uint64_t(u))*weights[k];
        }
        corrected.push_back(sum);
    }
    std::optional<Frame> result;
    Options simple=opts_;simple.track_clock=false;simple.refine_clock=false;
    const auto same_header=[&](const Packet& p,size_t length){
        return p.seq==c.packet.seq&&length==c.length&&p.coded==c.packet.coded;
    };
    const auto finish=[&](Frame&& f){
        f.start=origin+uint64_t(std::llround(double(f.start)*(*step)));
        f.cfo_bins/=*step;
        f.clock_ppm=(1/(*step)-1)*1e6;
        f.clock_fit_ppm=f.clock_ppm;
        f.clock_shift=(double(f.start)-double(origin)+double((data_symbols+5)*symbol))*(*step-1);
        f.refined_clock=true;
        result=std::move(f);
    };
    Receiver replay([&](Frame&& f){if(!result&&f.crc_ok&&same_header(f.packet,f.packet.payload.size()))finish(std::move(f));},simple);
    if(opts_.fast_retry){
        const double peak_raw=double(c.first+4-origin);
        const auto center=std::llround(peak_raw/(*step));
        const auto lo=std::max<int64_t>(4,center-6);
        const auto hi=std::min<int64_t>(int64_t(corrected.size())-300,center+6);
        const double w=c.cfo*(*step);
        double best=0;uint64_t peak=0;
        const auto step_phase=std::polar(1.,-w);
        for(int64_t n=lo;n<=hi;++n){
            IQ a{},b{},ph=1;double ea=0,eb=0;
            for(size_t k=0;k<fft_len;++k){
                const auto ref=std::conj(long_t[k])*ph;
                const auto x=corrected[size_t(n)+k],y=corrected[size_t(n)+symbol+k];
                a+=x*ref;b+=y*ref;ea+=std::norm(x);eb+=std::norm(y);ph*=step_phase;
            }
            const double merit=std::min(std::norm(a)/(52*(ea+1e-20)),std::norm(b)/(52*(eb+1e-20)));
            if(merit>best){best=merit;peak=uint64_t(n);}
        }
        if(best>=.24){
            std::copy(corrected.begin(),corrected.end(),replay.ring_.begin());
            replay.stats_.samples=corrected.size();
            if(auto q=replay.complete_training(peak,w,c.alias,best);q&&same_header(q->packet,q->length)){
                Frame f=replay.frame_info(*q);
                if(replay.decode_payload(*q,f,nullptr)&&f.crc_ok){
                    ++stats_.retry_local;stats_.payload_decodes+=replay.stats_.payload_decodes;
                    f.local_retry=true;finish(std::move(f));return result;
                }
            }
            stats_.payload_decodes+=replay.stats_.payload_decodes;
            replay.stats_={};
        }
    }
    ++stats_.retry_full;
    replay.push(corrected);replay.finish();
    stats_.payload_decodes+=replay.stats_.payload_decodes;
    return result;
}
Frame Receiver::frame_info(const Candidate& c) const{
    Frame f;f.start=c.first>=92?c.first-92:0;f.packet=c.packet;f.cfo_alias=c.alias;f.cfo_bins=c.cfo*64/(2*pi);f.sync=c.sync;f.noise=c.noise;
    for(size_t k=0;k<64;++k)f.channel[k]=std::abs(c.h[k]);
    return f;
}
bool Receiver::decode_payload(const Candidate& c,Frame& f,Tracker* state){
    const auto count=symbols(payload_bits(c.length,c.packet.coded));
    auto m=soft(c,c.first+320,count,&f,state);
    if(!m)return false;
    ++stats_.payload_decodes;
    const auto body=decode(*m,c.length,c.packet.coded,opts_.reference_trellis);
    f.packet.payload.assign(body.begin(),body.begin()+c.length);
    f.crc_ok=crc32(f.packet.payload)==readle(body,c.length,4);
    return true;
}
std::optional<std::vector<double>> Receiver::soft(const Candidate& c,uint64_t first,size_t n,Frame* f,Tracker* track) const {
    std::vector<double> out;out.reserve(n*per_symbol);double errors=0;size_t points=0;
    const double w=opts_.correct_cfo?c.cfo:0;
    for(size_t i=0;i<n;++i){
        const uint64_t start=first+i*symbol;
        std::array<IQ,64> a{};
        if(track){
            // Integrate in the local symbol coordinate, to avoid loss of
            // fractional precision at large absolute stream positions.
            const int64_t j0=int64_t(std::floor(track->shift))-3;
            const int64_t j1=int64_t(std::floor(track->shift+63*(1+track->velocity/symbol)))+4;
            if(int64_t(start)+j0<0 || uint64_t(int64_t(start)+j1)>=stats_.samples)return std::nullopt;
            std::array<IQ,72> local{};
            const auto step=std::polar(1.,-w);
            IQ ph=std::polar(1.,-w*(double(start-c.first)+double(j0)));
            for(int64_t j=j0;j<=j1;++j){local[size_t(j-j0)]=sample(uint64_t(int64_t(start)+j))*ph;ph*=step;}
            std::array<IQ,64> x{};
            for(size_t k=0;k<64;++k){
                const double t=track->shift+double(k)*(1+track->velocity/symbol);
                const auto base=int64_t(std::floor(t));const auto pos=size_t(base-3-j0);
                const auto& weights=clock_kernel(t-double(base));
                for(size_t j=0;j<weights.size();++j)x[k]+=local[pos+j]*weights[j];
            }
            a=transform(x);
        }else{
            if(start+64>stats_.samples)return std::nullopt;
            a=spectrum(start,w,c.first);
        }
        std::array<IQ,4> p{};
        for(size_t j=0;j<p.size();++j){
            const int k=pilots[j];const auto h=opts_.eq==Equalizer::off?IQ(1):c.h[bin(k)];
            p[j]=a[bin(k)]*std::conj(h)*sign(k,i);
        }
        double timing=0;
        if(track){
            // Adjacent pilots first resolve the slope branch. Longer
            // baselines improve the slope precision after unwrapping.
            IQ adjacent{};for(size_t j=1;j<p.size();++j)adjacent+=p[j]*std::conj(p[j-1]);
            const double coarse=std::arg(adjacent)/14;
            double score=0,weight=0;
            for(size_t a0=0;a0<p.size();++a0)for(size_t b=a0+1;b<p.size();++b){
                const auto z=p[b]*std::conj(p[a0]);const double d=pilots[b]-pilots[a0];
                const double norm=std::abs(z);
                score+=norm*d*std::remainder(std::arg(z)-d*coarse,2*pi);weight+=norm*d*d;
            }
            timing=std::clamp((coarse+score/(weight+1e-30))*64/(2*pi),-.9,.9);
            track->observe(track->shift-timing);
            track->velocity=std::clamp(track->velocity-.024*timing,-.42,.42);
            track->shift+=track->velocity-.31*timing;
        }
        IQ cross{};
        for(size_t j=0;j<p.size();++j)cross+=p[j]*std::polar(1.,-timing*2*pi*double(pilots[j])/64);
        const double common=opts_.pilots?std::arg(cross):0;
        const auto common_rot=std::polar(1.,-common);
        for(int k:active)if(!pilot(k)){
            const auto h=opts_.eq==Equalizer::off?IQ(1):c.h[bin(k)];
            const double power=std::max(1e-12,std::norm(h));
            const auto rotation=track?std::polar(1.,-common-timing*2*pi*double(k)/64):common_rot;
            const auto matched=a[bin(k)]*rotation*std::conj(h);
            const auto equalized=matched/(power+(opts_.eq==Equalizer::mmse?c.noise:0));
            out.push_back(matched.real());out.push_back(matched.imag());
            if(f){const IQ ref{matched.real()<0?-q:q,matched.imag()<0?-q:q};errors+=std::norm(equalized-ref);++points;if(f->constellation.size()<384)f->constellation.push_back(equalized);}
        }
    }
    if(f){
        f->evm=points?std::sqrt(errors/double(points)):0;
        if(track){f->clock_ppm=(1/(1+track->velocity/symbol)-1)*1e6;f->clock_shift=track->shift;if(auto step=track->fitted_step())f->clock_fit_ppm=(1/(*step)-1)*1e6;}
    }
    return out;
}
void Receiver::process(bool eof){
    const uint64_t tail=stats_.samples;
    for(;;){
        if(pending_){
            const Candidate& c=*pending_;
            const size_t count=symbols(payload_bits(c.length,c.packet.coded));
            const uint64_t next=c.first+320+symbol*count;
            const size_t guard=opts_.track_clock?(3*(count+2)/4+6):0;
            if(!eof && tail+16<next+guard)return;
            Frame f=frame_info(c),fixed=f;
            auto track=c.tracker;
            bool decoded=decode_payload(c,f,opts_.track_clock?&track:nullptr),retried=false;
            const auto may_retry=[&]{return opts_.track_clock&&opts_.refine_clock&&f.clock_fit_ppm&&!f.crc_ok&&std::abs(*f.clock_fit_ppm)>=10;};
            const auto retry=[&]{
                retried=true;
                ++stats_.clock_retries;
                if(auto replay=retry_clock(c,track,count)){
                    f=std::move(*replay);track.shift=f.clock_shift.value_or(track.shift);
                    ++stats_.clock_recovered;decoded=true;
                }
            };
            // If the fitted movement exceeds half a sample, a fixed window
            // is unlikely to pass. Try the localized replay first; retain
            // both the full-search and fixed-window CRC fallback paths.
            if(opts_.fast_retry&&decoded&&may_retry()&&std::abs(*f.clock_fit_ppm)*1e-6*double((count+5)*symbol)>.5)retry();
            if(opts_.track_clock&&(!decoded||!f.crc_ok)){
                if(decode_payload(c,fixed,nullptr) && (fixed.crc_ok||!decoded)){
                    f=std::move(fixed);track={};decoded=true;
                }
            }
            if(!decoded){
                if(!eof)return;
                ++stats_.truncated;scan_=c.first+100;pending_.reset();continue;
            }
            if(!retried&&may_retry())retry();
            // At success restart just before the estimated frame boundary.
            const uint64_t boundary=uint64_t(int64_t(next)+std::llround(track.shift));
            scan_=f.crc_ok?boundary-28:c.first+100;
            if(f.crc_ok)++stats_.accepted;else ++stats_.crc_reject;
            pending_.reset();sink_(std::move(f));continue;
        }
        if(tail<scan_+64)return;
        // O(1) update on consecutive windows; periodically reset floating-point drift.
        if(scan_!=metric_at_){
            if(metric_at_!=~uint64_t(0) && scan_==metric_at_+1 && scan_%1024 && tail-(scan_-1)<=capacity){
                const auto x=sample(scan_-1),y=sample(scan_+31),z=sample(scan_+63);
                corr_+=std::conj(y)*z-std::conj(x)*y;
                energy_a_+=std::norm(y)-std::norm(x);energy_b_+=std::norm(z)-std::norm(y);
            }else{
                corr_={};energy_a_=energy_b_=0;
                for(size_t i=0;i<32;++i){const auto x=sample(scan_+i),y=sample(scan_+i+32);corr_+=std::conj(x)*y;energy_a_+=std::norm(x);energy_b_+=std::norm(y);}
            }
            metric_at_=scan_;
        }
        const double e=(energy_a_+energy_b_)*0.5,den=e*e;
        if(e>1e-9 && std::norm(corr_)>0.52*den){
            if(tail<scan_+444+(opts_.track_clock?6:0)){if(!eof)return;++scan_;continue;}
            ++stats_.candidates;
            bool training_match=false;
            auto c=train(scan_,std::arg(corr_)/32,training_match);
            if(c){++stats_.header_valid;pending_=std::move(c);continue;}
            if(training_match)++stats_.header_reject;else ++stats_.training_reject;
        }
        ++scan_;
    }
}
void Receiver::push(std::span<const IQ> x){
    if(finished_)throw std::logic_error("receiver already finished");
    for(const auto& v:x)if(!std::isfinite(v.real())||!std::isfinite(v.imag())||std::abs(v)>1e9)throw std::invalid_argument("invalid IQ sample");
    while(!x.empty()){
        const size_t n=std::min<size_t>(256,x.size());
        for(auto v:x.first(n)){ring_[stats_.samples%capacity]=v;++stats_.samples;}
        stats_.peak_buffer=std::max(stats_.peak_buffer,size_t(stats_.samples-scan_));process(false);x=x.subspan(n);
    }
}
void Receiver::finish(){if(!finished_){process(true);finished_=true;}}
Frame oracle(std::span<const IQ> x,size_t length,bool coded,std::span<const Path> paths,double cfo,double snr,double phase){
    if(length>max_payload)throw std::invalid_argument("oracle payload length");
    const size_t n=symbols(payload_bits(length,coded)), count=(5+n)*symbol;
    if(x.size()<count)throw std::invalid_argument("oracle input incomplete");
    Receiver r([](Frame&&){});
    std::copy_n(x.begin(),count,r.ring_.begin());
    Receiver::Candidate c;c.first=96;c.cfo=cfo*2*pi/64;c.noise=std::pow(10.,-snr/10);
    Frame f;f.packet.coded=coded;f.cfo_bins=cfo;f.noise=c.noise;
    for(size_t k=0;k<64;++k){
        for(const auto& p:paths)c.h[k]+=p.gain*std::polar(1.,-2*pi*double(k)*double(p.delay)/64);
        c.h[k]*=std::polar(1.,phase+96*c.cfo);
        f.channel[k]=std::abs(c.h[k]);
    }
    r.stats_.samples=count;
    auto m=r.soft(c,416,n,&f);
    const auto b=decode(*m,length,coded);f.packet.payload.assign(b.begin(),b.begin()+length);
    f.crc_ok=crc32(f.packet.payload)==readle(b,length,4);
    return f;
}
}
