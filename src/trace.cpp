#include "trace.h"
#include <cstring>
#include <limits>

std::unique_ptr<trace::Writer> g_trace;
namespace trace {
Bytes payload_s9(const state_output& s,double time,uint32_t sec,uint32_t nsec,const geometry_msgs::Pose& pose) {
    Bytes b;b.H(hash_state(s));b.f64(time);b.u32(sec);b.u32(nsec);
    b.f64(pose.position.x);b.f64(pose.position.y);b.f64(pose.position.z);
    b.f64(pose.orientation.x);b.f64(pose.orientation.y);b.f64(pose.orientation.z);b.f64(pose.orientation.w);
    // Eigen's Shoemake branch, including its strict comparisons and tie order.
    const M3D r=s.rot;uint8_t branch=0;
    if(!(r.trace()>0)) {int i=0;if(r(1,1)>r(0,0))i=1;if(r(2,2)>r(i,i))i=2;branch=i+1;}
    b.u8(branch);return b;
}
Bytes payload_s8_in(bool called,const PointVector& points,const std::vector<PointVector>& actual_near,
                    const std::vector<std::vector<uint32_t>>& pids,const std::vector<Bytes>& near_values) {
    Bytes b;b.B(called);
    if(called){
        if(actual_near.size()!=points.size() || pids.size()!=points.size() || near_values.size()!=points.size())
            throw std::runtime_error("S8 neighbor identity size mismatch");
        for(size_t i=0;i<actual_near.size();++i) {
            Bytes values;for(const auto& p:actual_near[i])values.PW(p);
            if(pids[i].size()!=actual_near[i].size() || values.data!=near_values[i].data)
                throw std::runtime_error("S8 neighbor identity values mismatch");
        }
        b.u32(points.size());b.H(hash_points(points,true));b.H(hash_near(pids));
    }
    return b;
}
Bytes payload_s8_out(const std::vector<uint32_t>& indices,uint32_t first_pid,const EvictedCells& evicted,uint64_t summary) {
    Bytes b;b.u32(indices.size());for(auto i:indices)b.u32(i);b.u32(first_pid);
    b.u32(evicted.size());for(const auto& c:evicted)b.CELL({{c.first[0],c.first[1],c.first[2]}},c.second);
    b.H(summary);return b;
}
namespace {
constexpr uint64_t P1=11400714785074694791ULL, P2=14029467366897019727ULL,
    P3=1609587929392839161ULL, P4=9650029242287828579ULL, P5=2870177450012600261ULL;
uint64_t rot(uint64_t x,int n) { return (x<<n)|(x>>(64-n)); }
uint64_t load(const uint8_t* p,int n) { uint64_t x=0; for(int i=0;i<n;++i) x|=uint64_t(p[i])<<(i*8); return x; }
uint64_t round(uint64_t acc,uint64_t v) { return rot(acc+v*P2,31)*P1; }
uint64_t merge(uint64_t acc,uint64_t v) { return (acc^round(0,v))*P1+P4; }
bool hex(const std::string& s,size_t n) { return s.size()==n && s.find_first_not_of("0123456789abcdef")==std::string::npos; }
// Strict UTF-8, including rejection of overlong encodings and surrogate scalars.
bool text(const std::string& s) {
    if(s.size()>std::numeric_limits<uint32_t>::max() || (!s.empty() && s.back()=='\n')) return false;
    size_t i=0;
    while(i<s.size()) {
        uint8_t c=s[i++]; if(c<128) continue;
        uint32_t v; int n; uint32_t low;
        if(c>=0xc2 && c<=0xdf) {v=c&31;n=1;low=0x80;}
        else if(c>=0xe0 && c<=0xef) {v=c&15;n=2;low=0x800;}
        else if(c>=0xf0 && c<=0xf4) {v=c&7;n=3;low=0x10000;}
        else return false;
        if(s.size()-i<size_t(n)) return false;
        while(n--) { uint8_t d=s[i++]; if((d&0xc0)!=0x80) return false; v=(v<<6)|(d&63); }
        if(v<low || v>0x10ffff || (v>=0xd800 && v<=0xdfff)) return false;
    }
    return true;
}
void sha(Bytes& b,const std::string& s) { for(size_t i=0;i<s.size();i+=2) b.u8(std::stoul(s.substr(i,2),nullptr,16)); }
}
uint64_t xxhash64(const uint8_t* p,size_t size) {
    // Offsets avoid pointer arithmetic on the null data() of an empty vector.
    size_t i=0; uint64_t h;
    if(size>=32) {
        uint64_t a=P1+P2,b=P2,c=0,d=uint64_t(0)-P1;
        do {a=round(a,load(p+i,8));b=round(b,load(p+i+8,8));c=round(c,load(p+i+16,8));d=round(d,load(p+i+24,8));i+=32;} while(size-i>=32);
        h=rot(a,1)+rot(b,7)+rot(c,12)+rot(d,18);
        h=merge(merge(merge(merge(h,a),b),c),d);
    } else h=P5;
    h+=size;
    while(size-i>=8) { h=rot(h^round(0,load(p+i,8)),27)*P1+P4; i+=8; }
    if(size-i>=4) { h=rot(h^(load(p+i,4)*P1),23)*P2+P3; i+=4; }
    while(i<size) { h=rot(h^(uint64_t(p[i++])*P5),11)*P1; }
    h^=h>>33; h*=P2; h^=h>>29; h*=P3; return h^(h>>32);
}
void Bytes::u8(uint8_t v) { data.push_back(v); }
void Bytes::u32(uint32_t v) { for(int i=0;i<4;++i) u8(v>>(i*8)); }
void Bytes::u64(uint64_t v) { for(int i=0;i<8;++i) u8(v>>(i*8)); }
void Bytes::f32(float v) { static_assert(sizeof(float)==4,"f32"); uint32_t x; std::memcpy(&x,&v,4);u32(x); }
void Bytes::f64(double v) { static_assert(sizeof(double)==8,"f64"); uint64_t x;std::memcpy(&x,&v,8);u64(x); }
void Bytes::string(const std::string& v) { if(v.size()>UINT32_MAX) throw std::invalid_argument("string too long"); u32(v.size());data.insert(data.end(),v.begin(),v.end()); }
void Bytes::STATE(const state_output& s) {
    V3(s.pos);
    auto matrix=[&](const auto& r) { for(int i=0;i<3;++i) for(int j=0;j<3;++j) f64(r(i,j)); };
    matrix(s.rot); matrix(s.offset_R_L_I);
    V3(s.offset_T_L_I);V3(s.vel);V3(s.omg);V3(s.acc);V3(s.gravity);V3(s.bg);V3(s.ba);
}
void Bytes::PQ(const PointType& p) { f32(p.x);f32(p.y);f32(p.z); }
void Bytes::PW(const PointType& p) { PQ(p);f32(p.intensity); }
void Bytes::PL(const PointType& p) { PW(p);f32(p.curvature); }
void Bytes::NEAR(const std::vector<uint32_t>& pids) { if(pids.size()>5) throw std::invalid_argument("NEAR count");u8(pids.size());for(auto p:pids)u32(p); }
void Bytes::CELL(const std::array<int32_t,3>& key,uint32_t count) { for(auto k:key) u32(static_cast<uint32_t>(k));u32(count); }
uint64_t hash_state(const state_output& s) { Bytes b;b.STATE(s);return xxhash64(b.data.data(),b.data.size()); }
uint64_t hash_points(const PointVector& points,bool world) { Bytes b;for(const auto& p:points) { if(world)b.PW(p);else b.PL(p); }return xxhash64(b.data.data(),b.data.size()); }
uint64_t hash_near(const std::vector<std::vector<uint32_t>>& lists) { Bytes b;for(const auto& p:lists)b.NEAR(p);return xxhash64(b.data.data(),b.data.size()); }
uint32_t rec_from_seq(uint32_t seq) { return seq ? seq-1 : NONE; }
Bytes payload_s1a(uint32_t rec,uint8_t type,uint8_t result,const sensor_msgs::Imu* imu) {
    Bytes b;b.u32(rec);b.u8(type);b.u8(result);
    if(type==0 && result==0) {
        if(!imu) throw std::invalid_argument("accepted IMU required");
        b.u32(imu->header.stamp.sec);b.u32(imu->header.stamp.nsec);
        b.f64(imu->angular_velocity.x);b.f64(imu->angular_velocity.y);b.f64(imu->angular_velocity.z);
        b.f64(imu->linear_acceleration.x);b.f64(imu->linear_acceleration.y);b.f64(imu->linear_acceleration.z);
    }
    return b;
}
Bytes payload_s2a(uint32_t rec,const PointCloudXYZI& points,const std::vector<uint32_t>& indices) {
    if(points.size()!=indices.size()) throw std::invalid_argument("S2a index count");
    Bytes b;b.u32(rec);b.u32(points.size());for(const auto& p:points)b.PL(p);for(auto i:indices)b.u32(i);return b;
}
Bytes payload_s1b(const SyncPayload& s) {
    Bytes b;b.u32(s.lidar_rec);b.u32(s.trigger_rec);b.f64(s.begin);b.f64(s.end);b.B(s.need_init);b.B(s.first);
    if(s.first) { b.f64(s.gravity_norm);b.V3(s.gravity); }
    b.u32(s.added);if(s.added)b.u32(s.added_first);
    b.u32(s.last);b.u32(s.next);b.u32(s.front);b.u32(s.count);return b;
}
Bytes payload_s2b_in(const PointCloudXYZI& points) {
    Bytes p;for(const auto& x:points)p.PL(x);
    Bytes b;b.u32(points.size());b.H(xxhash64(p.data.data(),p.data.size()));return b;
}
Bytes payload_s2b_out(const PointCloudXYZI& points,const std::vector<int>& times,const std::vector<uint32_t>& assignment) {
    Bytes b;b.u32(points.size());for(const auto& p:points)b.PL(p);
    b.u32(times.size());for(auto t:times)b.u32(t);for(auto a:assignment)b.u32(a);return b;
}
Bytes payload_s3a_in(bool first,int32_t N,const V3D& acc,const V3D& gyr,const MeasureGroup& meas) {
    Bytes b;b.B(first);b.u32(static_cast<uint32_t>(N));b.V3(acc);b.V3(gyr);b.u32(meas.imu.size());
    for(const auto& imu:meas.imu)b.u32(rec_from_seq(imu->header.seq));return b;
}
Bytes payload_s3a_out(const V3D& acc,const V3D& gyr,bool first,int32_t N,bool need_init) {
    Bytes b;b.V3(acc);b.V3(gyr);b.B(first);b.u32(static_cast<uint32_t>(N));b.B(need_init);return b;
}
bool state_nonfinite(const state_output& s) {
    auto bad=[](const auto& v) {for(int i=0;i<3;++i)if(!std::isfinite(v[i]))return true;return false;};
    if(bad(s.pos) || bad(s.offset_T_L_I) || bad(s.vel) || bad(s.omg) || bad(s.acc) ||
       bad(s.gravity) || bad(s.bg) || bad(s.ba))return true;
    for(int r=0;r<3;++r)for(int c=0;c<3;++c)
        if(!std::isfinite(s.rot(r,c)) || !std::isfinite(s.offset_R_L_I(r,c)))return true;
    return false;
}
Bytes payload_s3c_in(const state_output& s,const PointCloudXYZI& points,uint32_t accumulated) {
    Bytes b;b.STATE(s);b.u32(points.size());for(const auto& p:points)b.PL(p);b.u32(accumulated);return b;
}
Bytes payload_s3c_out(const PointCloudXYZI& points,bool created,uint32_t first_pid,uint32_t inserted,
                      const EvictedCells& evicted,uint64_t summary) {
    Bytes b;for(const auto& p:points)b.PW(p);b.B(created);
    if(created) {
        b.u32(first_pid);b.u32(inserted);b.u32(evicted.size());
        for(const auto& cell:evicted)b.CELL({{cell.first[0],cell.first[1],cell.first[2]}},cell.second);
        b.H(summary);
    }
    return b;
}
void Header::validate() const {
    if(mode>1 || writer>1 || !hex(commit,40) || build!=(writer==0?"V0":"release") ||
       image.substr(0,7)!="sha256:" || !hex(image.substr(7),64) || !hex(config_sha256,64) || !hex(input_sha256,64) ||
       (interval!=64 && interval!=1) || first!=100)
        throw std::invalid_argument("invalid trace header field");
    for(const auto& s:{commit,build,compiler,image,threads,cpu}) if(!text(s)) throw std::invalid_argument("invalid trace UTF-8 string");
}
Bytes Header::bytes() const {
    validate(); Bytes b; const uint8_t magic[]={'P','L','T','R','A','C','E',0};b.data.insert(b.data.end(),magic,magic+8);b.u32(6);
    b.u8(mode);b.u8(writer);b.string(commit);b.B(dirty);b.string(build);b.string(compiler);b.string(image);b.string(threads);b.string(cpu);
    sha(b,config_sha256);sha(b,input_sha256);b.u32(interval);b.u32(first);return b;
}
Writer::Writer(const std::string& path,const Header& h):thinning_(h.interval,h.first) {
    full_=h.mode==0; Bytes b=h.bytes(); file_=std::fopen(path.c_str(),"wb"); if(!file_)throw WriteError("cannot open trace: "+path);
    try {write(b);flush();} catch(...) {std::fclose(file_);file_=nullptr;throw;}
}
Writer::Writer(const Header& h, Observer observer)
    : thinning_(h.interval,h.first), observer_(std::move(observer)), full_(h.mode==0) {
    h.validate();
    if (!observer_) throw std::invalid_argument("trace observer is empty");
}
Writer::~Writer() { if(file_)std::fclose(file_); }
void Writer::write(const Bytes& b) {
    if(!file_ || (!b.data.empty() && std::fwrite(b.data.data(),1,b.data.size(),file_)!=b.data.size()) || std::ferror(file_)) throw WriteError("trace write failed");
}
void Writer::flush() { if(!file_ || std::fflush(file_)!=0) throw WriteError("trace flush failed"); }
uint32_t Writer::next(uint32_t& v) { if(v==NONE)stop(2);return v++; }
uint32_t Writer::next_frame() {return next(frame_);}
uint32_t Writer::next_s7() {return next(s7_);}
void Writer::check_identifier(uint32_t v) {if(v==NONE)stop(2);}
void Writer::check_pid_insertion(uint32_t next_pid,uint64_t count) {
    // Subtract first so a size_t-sized count cannot overflow the sum.
    if(count>uint64_t(NONE)-next_pid) stop(2);
}
uint32_t Writer::record(uint8_t stage,uint8_t kind,uint32_t frame,uint32_t grp,const Bytes& p,bool emit) {
    if(!file_ && !observer_) throw WriteError("trace is closed");
    uint32_t c=next(call_);
    if(emit) {
        if(p.data.size()>UINT32_MAX)throw std::length_error("trace payload too large");
        if(observer_) observer_(stage,kind,frame,grp,p);
        else {
            Bytes b;b.u8(stage);b.u8(kind);b.u32(c);b.u32(frame);b.u32(grp);b.u32(p.data.size());write(b);write(p);
        }
        ++count_;
    }
    return c;
}
void Writer::finish(uint8_t reason) {
    if(call_==NONE && reason!=2)stop(2);
    if(observer_) {
        observer_=nullptr;
        return;
    }
    Bytes b;b.u8(255);b.u8(3);b.u32(call_);b.u32(NONE);b.u32(NONE);b.u32(5);b.u8(reason);b.u32(count_);
    write(b);flush();FILE* f=file_;file_=nullptr;if(std::fclose(f)!=0)throw WriteError("trace close failed");
}
[[noreturn]] void Writer::stop(uint8_t reason) {finish(reason);throw RangeError(reason);}
void Writer::set_counters_for_test(uint32_t frame,uint32_t call,uint32_t s7) {frame_=frame;call_=call;s7_=s7;}
} // namespace trace

namespace trace {
void append_s7_point(Bytes& b,const S7Point& p) {
    b.PQ(p.query);b.NEAR(p.near);for(double d:p.distances)b.f64(d);
    b.B(p.has_next);if(p.has_next)b.f64(p.next_distance);
    b.B(p.has_outside);if(p.has_outside)b.f64(p.outside_distance);
    b.B(p.fitted);
    if(p.fitted){b.B(p.plane);for(float v:p.pabcd)b.f32(v);b.f32(p.residual);if(p.plane)b.f32(p.pd2);}
    b.B(p.accepted);
}
uint8_t s7_failure(const std::vector<S7Point>& points) {
    bool fitted=false;
    for(const auto& p:points){if(p.plane)return 3;fitted=fitted || p.fitted;}
    return fitted?2:1;
}
bool S7Thinning::select(uint32_t s7,bool first,bool last,bool valid,uint8_t branch,uint8_t failure) {
    const auto category=valid?branch:failure+1;
    const bool rare=counts_.at(category)++<first_;
    return first || last || s7%interval_==0 || rare;
}
}
