#pragma once
#include <array>
#include <complex>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace air {
using IQ = std::complex<double>;
using Bytes = std::vector<uint8_t>;
inline constexpr size_t fft_len=64, cp=16, symbol=80, max_payload=1024;
enum class Equalizer { zf, mmse, off };
struct Options { Equalizer eq=Equalizer::mmse; bool correct_cfo=true, pilots=true, wide_cfo=true, track_clock=false, refine_clock=true, fast_retry=true, reference_trellis=false; };
struct Packet { uint16_t seq{}; bool coded=true; Bytes payload; };
struct Frame {
    uint64_t start{};
    Packet packet;
    bool crc_ok{};
    int cfo_alias{}; // Offset from the modulo-2 estimate, in pairs of subcarriers.
    std::optional<double> clock_ppm, clock_shift, clock_fit_ppm;
    bool refined_clock=false, local_retry=false;
    double cfo_bins{}, sync{}, evm{}, noise{};
    std::array<double,64> channel{};
    std::vector<IQ> constellation;
};
struct Stats { uint64_t samples{}, candidates{}, training_reject{}, header_reject{}, header_valid{}, crc_reject{}, truncated{}, accepted{}, clock_retries{}, clock_recovered{}, retry_local{}, retry_full{}, payload_decodes{}; size_t peak_buffer{}; };
struct Path { size_t delay; IQ gain; };
std::vector<IQ> transmit(const Packet&);
std::vector<IQ> sample_clock(std::span<const IQ>, double ppm);
std::vector<IQ> propagate(std::span<const IQ>, std::span<const Path>, double cfo_bins,
                          double snr_db, uint64_t seed, double phase=0.0);
Frame oracle(std::span<const IQ> aligned, size_t length, bool coded, std::span<const Path>, double cfo_bins, double snr_db, double phase);
uint32_t crc32(std::span<const uint8_t>);
std::vector<uint8_t> convolution(std::span<const uint8_t>);
std::vector<uint8_t> viterbi(std::span<const double>);
std::array<IQ,64> transform(std::array<IQ,64>, bool inverse=false);
class Receiver {
public:
    using Sink=std::function<void(Frame&&)>;
    explicit Receiver(Sink, Options={});
    void push(std::span<const IQ>);
    void finish();
    const Stats& stats() const noexcept { return stats_; }
private:
    friend Frame oracle(std::span<const IQ>, size_t, bool, std::span<const Path>, double, double, double);
    static constexpr size_t capacity=32768;
    struct Tracker {
        double shift{}, velocity{}, sx{}, sy{}, sxx{}, sxy{};
        size_t seen{}, used{};
        void observe(double target);
        std::optional<double> fitted_step() const;
    };
    struct Candidate { uint64_t first{}; int alias{}; double cfo{}, sync{}, noise{}; size_t length{}; Tracker tracker; Packet packet; std::array<IQ,64> h{}; };
    std::vector<IQ> ring_=std::vector<IQ>(capacity);
    Sink sink_;
    Options opts_;
    Stats stats_;
    uint64_t scan_{}, metric_at_=~uint64_t(0);
    IQ corr_{};
    double energy_a_{}, energy_b_{};
    std::optional<Candidate> pending_;
    bool finished_{};
    IQ sample(uint64_t n) const { return ring_[n%capacity]; }
    void process(bool eof);
    std::optional<Candidate> train(uint64_t, double, bool& training_match) const;
    std::optional<Candidate> complete_training(uint64_t peak,double w,int alias,double sync) const;
    std::optional<Frame> retry_clock(const Candidate&,const Tracker&,size_t);
    Frame frame_info(const Candidate&) const;
    bool decode_payload(const Candidate&,Frame&,Tracker*);
    std::array<IQ,64> spectrum(uint64_t first, double w, uint64_t origin) const;
    std::optional<std::vector<double>> soft(const Candidate&, uint64_t first, size_t nsym, Frame*, Tracker* = nullptr) const;
};
}
