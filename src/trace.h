#pragma once
// Canonical little-endian trace representation (docs/trace-format.md v6).
#include <common_lib.h>
#include <array>
#include <cstdio>
#include <functional>
#include <memory>
#include <stdexcept>
#include <geometry_msgs/Pose.h>

namespace trace {
constexpr uint32_t NONE = 0xffffffffu;
struct WriteError : std::runtime_error { using std::runtime_error::runtime_error; };
struct RangeError : std::runtime_error {
    uint8_t reason;
    explicit RangeError(uint8_t r) : std::runtime_error("trace outside supported range"), reason(r) {}
};
uint64_t xxhash64(const uint8_t* data, size_t size);
struct Bytes {
    std::vector<uint8_t> data;
    void u8(uint8_t v);
    void u32(uint32_t v);
    void u64(uint64_t v);
    void f32(float v);
    void f64(double v);
    void string(const std::string& v);
    void STATE(const state_output& s);
    template<class M> void COV(const M& m) {
        if(m.rows()!=30 || m.cols()!=30) throw std::invalid_argument("COV shape");
        for(int r=0;r<30;++r) for(int c=0;c<30;++c) f64(m(r,c));
    }
    template<class M> void HX(const M& m) {
        if(m.cols()!=12 || uint64_t(m.rows())>=NONE) throw std::invalid_argument("HX shape");
        u32(m.rows()); for(Eigen::Index r=0;r<m.rows();++r) for(int c=0;c<12;++c) f64(m(r,c));
    }
    template<class M> void Z(const M& m) {
        if(m.cols()!=1 || uint64_t(m.rows())>=NONE) throw std::invalid_argument("Z shape");
        u32(m.rows()); for(Eigen::Index r=0;r<m.rows();++r) f64(m(r));
    }
    void PL(const PointType& p);
    void PW(const PointType& p);
    void NEAR(const std::vector<uint32_t>& pids);
    void CELL(const std::array<int32_t,3>& key, uint32_t count);
    void H(uint64_t v) { u64(v); }
    void PQ(const PointType& p);
    void B(bool v) { u8(v ? 1 : 0); }
    template<class V> void V3(const V& v) { for(int i=0;i<3;++i) f64(v[i]); }
};
uint64_t hash_state(const state_output& s);
template<class M> uint64_t hash_cov(const M& m) { Bytes b; b.COV(m); return xxhash64(b.data.data(),b.data.size()); }
uint64_t hash_points(const PointVector& points, bool world);
uint64_t hash_near(const std::vector<std::vector<uint32_t>>& lists);
uint32_t rec_from_seq(uint32_t seq);
Bytes payload_s1a(uint32_t rec,uint8_t type,uint8_t result,const sensor_msgs::Imu* imu=nullptr);
Bytes payload_s2a(uint32_t rec,const PointCloudXYZI& points,const std::vector<uint32_t>& indices);
struct SyncPayload {
    uint32_t lidar_rec=NONE,trigger_rec=NONE;
    double begin=0,end=0;
    bool need_init=false,first=false;
    double gravity_norm=0; V3D gravity=V3D::Zero();
    uint32_t added=0,added_first=NONE,last=NONE,next=NONE,front=NONE,count=0;
};
Bytes payload_s1b(const SyncPayload& s);
Bytes payload_s2b_in(const PointCloudXYZI& points);
Bytes payload_s2b_out(const PointCloudXYZI& points,const std::vector<int>& times,const std::vector<uint32_t>& assignment);
Bytes payload_s3a_in(bool first,int32_t N,const V3D& acc,const V3D& gyr,const MeasureGroup& meas);
Bytes payload_s3a_out(const V3D& acc,const V3D& gyr,bool first,int32_t N,bool need_init);
bool state_nonfinite(const state_output& s);
template<class M> Bytes payload_s3b_in(const V3D& acc,double gravity,const state_output& s,const M& cov) {
    Bytes b;b.V3(acc);b.f64(gravity);b.STATE(s);b.H(hash_cov(cov));return b;
}
template<class M> Bytes payload_s3b_out(uint8_t branch,const state_output& s,const M& cov,bool full) {
    bool cov_bad=false;
    for(int r=0;r<30;++r) for(int c=0;c<30;++c) if(!std::isfinite(cov(r,c))) cov_bad=true;
    Bytes b;
    if(full) {b.u8(branch);b.STATE(s);b.COV(cov);}
    b.B(state_nonfinite(s));b.B(cov_bad);return b;
}
// Shared prediction/update tails. Full records serialize canonical values;
// divergence records retain only the two nonfinite flags.
template<class M> void append_state_cov(Bytes& b,const state_output& s,const M& cov,bool full,bool covariance) {
    if(full) {b.STATE(s);b.H(hash_state(s));b.H(hash_cov(cov));if(covariance)b.COV(cov);}
    bool bad=false;
    for(int r=0;r<30;++r) for(int c=0;c<30;++c) if(!std::isfinite(cov(r,c)))bad=true;
    b.B(state_nonfinite(s));b.B(bad);
}
template<class M> Bytes payload_prediction_out(double dt,double last,const state_output& s,const M& cov,bool full,bool covariance) {
    Bytes b;if(full){b.f64(dt);b.f64(last);}append_state_cov(b,s,cov,full,covariance);return b;
}
using EvictedCells=std::vector<std::pair<Eigen::Vector3i,uint32_t>>;
Bytes payload_s9(const state_output& s,double time,uint32_t sec,uint32_t nsec,const geometry_msgs::Pose& pose);
Bytes payload_s8_in(bool called,const PointVector& points,const std::vector<PointVector>& actual_near,
                    const std::vector<std::vector<uint32_t>>& pids,const std::vector<Bytes>& near_values);
Bytes payload_s8_out(const std::vector<uint32_t>& indices,uint32_t first_pid,const EvictedCells& evicted,uint64_t summary);
Bytes payload_s3c_in(const state_output& s,const PointCloudXYZI& points,uint32_t accumulated);
Bytes payload_s3c_out(const PointCloudXYZI& points,bool created,uint32_t first_pid,uint32_t inserted,
                      const EvictedCells& evicted,uint64_t summary);
template<class Map> Bytes map_summary_bytes(const Map& map) {
    Bytes b;
    map.visit_cells_lru([&](const auto& key,const auto& node) {
        b.CELL({{key[0],key[1],key[2]}},node.Size());
        for(auto pid:node.pids()) b.u32(pid);
    });
    return b;
}
template<class Map> uint64_t hash_map(const Map& map) {
    const auto b=map_summary_bytes(map);return xxhash64(b.data.data(),b.data.size());
}
// Observation-only outputs, populated only while full S7 tracing is active.
struct S7Point {
    PointType query{};
    std::vector<uint32_t> near;
    std::vector<double> distances;
    bool has_next=false,has_outside=false,fitted=false,plane=false,accepted=false;
    double next_distance=0,outside_distance=0;
    std::array<float,4> pabcd{{0,0,0,0}};
    float residual=0,pd2=0;
};
struct S7Observation { std::vector<S7Point> points; uint32_t effective=0; };
void append_s7_point(Bytes& b,const S7Point& p);
uint8_t s7_failure(const std::vector<S7Point>& points);
class S7Thinning {
public:
    S7Thinning(uint32_t interval=64,uint32_t first=100):interval_(interval),first_(first) {}
    bool select(uint32_t s7,bool first,bool last,bool valid,uint8_t branch,uint8_t failure);
private:
    uint32_t interval_,first_;
    std::array<uint64_t,5> counts_{{0,0,0,0,0}};
};
struct Header {
    uint8_t mode=0, writer=0;
    bool dirty=false;
    std::string commit, build="V0", compiler, image, threads, cpu, config_sha256, input_sha256;
    uint32_t interval=64, first=100;
    void validate() const;
    Bytes bytes() const;
};
class Writer {
public:
    using Observer = std::function<void(uint8_t stage, uint8_t kind, uint32_t frame,
                                        uint32_t group, const Bytes& payload)>;
    Writer(const std::string& path, const Header& header);
    Writer(const Header& header, Observer observer);
    ~Writer(); // no throwing or implicit terminal record on an unfinished run
    Writer(const Writer&)=delete;
    Writer& operator=(const Writer&)=delete;
    bool full() const { return full_; }
    uint32_t last_frame() const { return frame_ ? frame_-1 : NONE; }
    void set_last_rec(uint32_t rec) { last_rec_=rec; }
    uint32_t last_rec() const { return last_rec_; }
    uint32_t next_frame();
    uint32_t next_s7();
    S7Thinning& s7_thinning() { return thinning_; }
    void check_identifier(uint32_t value); // rec; NONE is never a valid input id
    void check_pid_insertion(uint32_t next_pid, uint64_t count); // before AddPoints
    uint32_t record(uint8_t stage,uint8_t kind,uint32_t frame,uint32_t grp,const Bytes& payload,bool emit=true);
    void finish(uint8_t reason=0);
    [[noreturn]] void stop(uint8_t reason);
    void set_counters_for_test(uint32_t frame,uint32_t call,uint32_t s7);
private:
    S7Thinning thinning_;
    FILE* file_=nullptr;
    Observer observer_;
    bool full_=true;
    uint32_t last_rec_=NONE;
    uint32_t frame_=0,call_=0,s7_=0,count_=0;
    uint32_t next(uint32_t& value);
    void write(const Bytes& bytes);
    void flush();
};
} // namespace trace
extern std::unique_ptr<trace::Writer> g_trace;
