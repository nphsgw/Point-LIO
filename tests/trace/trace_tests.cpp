#include "trace.h"
#include "point_order.h"
#include "ivox/ivox3d.h"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <csignal>
#include <sys/resource.h>
using namespace trace;
namespace {
std::string dir() { const char* p = std::getenv("TRACE_TEST_DIR"); if (!p) throw std::runtime_error("TRACE_TEST_DIR required"); return p; }
Header header() {
    Header h; h.commit = std::string(40, 'a'); h.compiler = "g++ test";
    h.image = "sha256:" + std::string(64, 'b'); h.threads = "1"; h.cpu = "test CPU";
    h.config_sha256 = std::string(64, 'c'); h.input_sha256 = std::string(64, 'd'); return h;
}
std::vector<uint8_t> read(const std::string& p) {
    std::ifstream f(p, std::ios::binary); return {std::istreambuf_iterator<char>(f), {}};
}
void terminal(const std::string& p, uint8_t reason, uint32_t call, uint32_t count=0) {
    auto b = read(p); ASSERT_GE(b.size(), 23u); size_t o = b.size()-23;
    EXPECT_EQ(b[o],255); EXPECT_EQ(b[o+1],3);
    auto u = [&](size_t n) { uint32_t x=0; for(int i=0;i<4;++i) x |= uint32_t(b[o+n+i])<<(8*i); return x; };
    EXPECT_EQ(u(2),call); EXPECT_EQ(u(6),NONE); EXPECT_EQ(u(10),NONE);
    EXPECT_EQ(u(14),5u); EXPECT_EQ(b[o+18],reason); EXPECT_EQ(u(19),count);
}
}
// Reference: https://github.com/Cyan4973/xxHash/blob/v0.8.2/tests/sanity_test_vectors.h
// tag v0.8.2, commit bbb27a5efb85b92a0486cf361a8635715a53f6ba,
// lines 8357,8359,8367,8391,8421,8485,8483,8557. Seed 0; lengths 0,1,5,17,32,64,63,100.
// Buffer: cli/xsum_sanity_check.c lines 46-56 (XSUM_fillTestBuffer).
TEST(Hash, ReferenceVectors) {
    uint64_t gen=2654435761U; std::vector<uint8_t> b(100);
    for(auto& c:b) { c=gen>>56; gen*=11400714785074694797ULL; }
    const size_t lengths[]={0,1,5,17,32,64,63,100};
    const uint64_t expected[]={0xEF46DB3751D8E999ULL,0xE934A84ADB052768ULL,0x9B046FB1397F09A5ULL,
        0x0D39A2D051A30C2CULL,0x18B216492BB44B70ULL,0xEF558F8ACAC2B5CDULL,0xA9EFBE0FA0F3F4E7ULL,0x4BFE019CD91D9EA4ULL};
    for(size_t i=0;i<8;++i) {
        EXPECT_EQ(xxhash64(b.data(),lengths[i]),expected[i]);
        if(lengths[i]) { b[0]^=1; EXPECT_NE(xxhash64(b.data(),lengths[i]),expected[i]); b[0]^=1; }
    }
}
TEST(Canonical, Fixture) {
    Bytes b; state_output s;
    int n=1; auto vec=[&](auto& v) { for(int i=0;i<3;++i) v[i]=n++; };
    vec(s.pos); s.rot=SO3(Eigen::Quaterniond(0.5,0.5,0.5,0.5).toRotationMatrix());
    s.offset_R_L_I=SO3(Eigen::Quaterniond(0.5,-0.5,0.5,0.5).toRotationMatrix());
    vec(s.offset_T_L_I); vec(s.vel); vec(s.omg); vec(s.acc); vec(s.gravity); vec(s.bg); vec(s.ba);
    b.STATE(s); Eigen::Matrix<double,30,30> c;
    for(int r=0;r<30;++r) for(int k=0;k<30;++k) c(r,k)=100*r+k+0.25;
    b.COV(c); Eigen::MatrixXd hx(2,12); for(int r=0;r<2;++r) for(int k=0;k<12;++k) hx(r,k)=100*r+k+0.5;
    b.HX(hx); Eigen::VectorXd z(2); z<<-2.25,3.5; b.Z(z);
    PointType p; p.x=1; p.y=2; p.z=3; p.intensity=4; p.curvature=5;
    b.PL(p); b.PW(p); b.NEAR({9,2,7}); b.CELL({{-1,2,-3}},4); b.H(0x0123456789abcdefULL);
    b.PQ(p); b.B(true); Eigen::Vector3d v(6,7,8); b.V3(v);
    std::ofstream f(dir()+"/canonical.bin",std::ios::binary); f.write(reinterpret_cast<const char*>(b.data.data()),b.data.size()); ASSERT_TRUE(f.good());
    Bytes a; a.STATE(s); EXPECT_EQ(hash_state(s),xxhash64(a.data.data(),a.data.size()));
    a.data.clear(); a.COV(c); EXPECT_EQ(hash_cov(c),xxhash64(a.data.data(),a.data.size()));
    PointVector pts{p,p}; a.data.clear(); a.PL(p); a.PL(p); EXPECT_EQ(hash_points(pts,false),xxhash64(a.data.data(),a.data.size()));
    a.data.clear(); a.PW(p); a.PW(p); EXPECT_EQ(hash_points(pts,true),xxhash64(a.data.data(),a.data.size()));
    a.data.clear(); a.NEAR({9,2}); a.NEAR({}); EXPECT_EQ(hash_near({{9,2},{}}),xxhash64(a.data.data(),a.data.size()));
}
TEST(Writer, EndsAndSkippedCalls) {
    Writer w(dir()+"/valid.bin",header());
    Bytes p; p.u32(123); EXPECT_EQ(w.record(5,3,NONE,NONE,p),0u);
    EXPECT_EQ(w.record(6,2,3,4,p),1u); w.finish();
    terminal(dir()+"/valid.bin",0,2,2);
    auto b=read(dir()+"/valid.bin"); const size_t start=header().bytes().data.size();
    ASSERT_EQ(b.size(),start+22+22+23);
    EXPECT_EQ(b[start],5); EXPECT_EQ(b[start+1],3); EXPECT_EQ(b[start+14],4); EXPECT_EQ(b[start+18],123);
    EXPECT_EQ(b[start+22],6); EXPECT_EQ(b[start+23],2); EXPECT_EQ(b[start+24],1);
    EXPECT_EQ(b[start+28],3); EXPECT_EQ(b[start+32],4);
    auto divergence=header(); divergence.mode=1;
    Writer skipped(dir()+"/valid-divergence.bin",divergence);
    EXPECT_EQ(skipped.record(1,3,NONE,NONE,{},false),0u);
    EXPECT_EQ(skipped.record(6,2,3,4,Bytes{{0,1}}),1u); skipped.finish();
    terminal(dir()+"/valid-divergence.bin",0,2,1);
    Writer stopped(dir()+"/reason1.bin",header()); EXPECT_THROW(stopped.stop(1),RangeError);
    terminal(dir()+"/reason1.bin",1,0);
}
TEST(Writer, Overflow) {
    for(int which=0;which<3;++which) {
        std::string p=dir()+"/overflow"+std::to_string(which)+".bin";
        auto h=header(); if(which==1) h.mode=1; // Artificial call seed lacks preceding records.
        Writer w(p,h); w.set_counters_for_test(which==0?NONE-1:0,which==1?NONE-1:0,which==2?NONE-1:0);
        auto next=[&]() { return which==0?w.next_frame():which==1?w.record(1,3,NONE,NONE,{},false):w.next_s7(); };
        EXPECT_EQ(next(),NONE-1); EXPECT_THROW(next(),RangeError); terminal(p,2,which==1?NONE:0);
    }
    Writer w(dir()+"/rec.bin",header());
    EXPECT_NO_THROW(w.check_identifier(NONE-1)); EXPECT_THROW(w.check_identifier(NONE),RangeError);
    terminal(dir()+"/rec.bin",2,0);
}
TEST(Writer, PidInsertionPreflight) {
    using Vox=faster_lio::IVox<3,faster_lio::IVoxNodeType::DEFAULT,PointType>;
    int index=0;
    struct Case { uint32_t start, count; bool reject; };
    const Case cases[]={{NONE-2,1,false},{NONE-2,2,false},{NONE-2,3,true},
                        {NONE-1,1,false},{NONE-1,2,true},{NONE,1,true}};
    for (const auto& test : cases) {
        const auto start=test.start, count=test.count;
        const bool reject=test.reject;
        Vox vox{Vox::Options{}}; vox.set_next_pid_for_test(start);
        const auto path=dir()+"/pid"+std::to_string(index++)+".bin"; Writer w(path,header());
        if(reject) {
            EXPECT_THROW(w.check_pid_insertion(vox.next_pid(),count),RangeError);
            EXPECT_EQ(vox.next_pid(),start); terminal(path,2,0);
        } else {
            EXPECT_NO_THROW(w.check_pid_insertion(vox.next_pid(),count));
            PointType point{}; vox.AddPoints(Vox::PointVector(count,point));
            EXPECT_EQ(vox.next_pid(),uint64_t(start)+count);
            if(vox.next_pid()==NONE) {
                EXPECT_THROW(w.check_pid_insertion(vox.next_pid(),1),RangeError); terminal(path,2,0);
            } else w.finish();
        }
    }
}
TEST(Writer, WriteFailure) {
    EXPECT_THROW(Writer(dir()+"/missing/out",header()),WriteError);
    EXPECT_THROW(Writer("/dev/full",header()),WriteError);
    Writer w(dir()+"/close.bin",header()); w.finish(); EXPECT_THROW(w.record(1,3,NONE,NONE,{}),WriteError);
}

TEST(Writer, PartialWriteHasNoTerminal) {
    const auto path=dir()+"/partial.bin";
    struct rlimit saved; ASSERT_EQ(getrlimit(RLIMIT_FSIZE,&saved),0);
    auto old_signal=std::signal(SIGXFSZ,SIG_IGN);
    {
        Writer w(path,header());
        struct rlimit limit=saved; limit.rlim_cur=header().bytes().data.size()+18;
        ASSERT_EQ(setrlimit(RLIMIT_FSIZE,&limit),0);
        Bytes p; p.data.resize(1024*1024,42);
        EXPECT_THROW(w.record(1,3,NONE,NONE,p),WriteError);
        EXPECT_EQ(setrlimit(RLIMIT_FSIZE,&saved),0);
    }
    std::signal(SIGXFSZ,old_signal);
    auto b=read(path); ASSERT_GE(b.size(),header().bytes().data.size());
    EXPECT_EQ(b.size(),header().bytes().data.size()+18);
    EXPECT_EQ(b[header().bytes().data.size()],1);
}

TEST(Writer, LargePidInsertionCounts) {
    struct Case { uint32_t start; uint64_t count; };
    const Case cases[]={{0,uint64_t(1)<<32},{0,(uint64_t(1)<<32)+1},{1,UINT64_MAX}};
    int index=0;
    for(const auto& test:cases) {
        const auto path=dir()+"/pid-large"+std::to_string(index++)+".bin";
        Writer w(path,header());
        EXPECT_THROW(w.check_pid_insertion(test.start,test.count),RangeError);
        // Each rejected insertion must finish the trace before throwing.
        terminal(path,2,0);
    }
}
TEST(Writer, NormalFinishAtNoneBecomesOverflow) {
    auto h=header(); h.mode=1; // Artificial call seed represents skipped full calls.
    const auto path=dir()+"/finish-none.bin";
    Writer w(path,h); w.set_counters_for_test(0,NONE,0);
    try { w.finish(0); FAIL()<<"expected RangeError"; }
    catch(const RangeError& e) { EXPECT_EQ(e.reason,2); }
    terminal(path,2,NONE);
}

TEST(PointOrder, AssignmentAndPermutation) {
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    const float xs[]={2.1f,0.1f,2.2f,0.2f,4.1f,0.0f};
    const float ts[]={1,3,1,3,0,7};
    for(int i=0;i<6;++i) { PointType p{}; p.x=xs[i];p.y=0;p.z=0;p.curvature=ts[i]; cloud->push_back(p); }
    cloud->points[5].x=std::numeric_limits<float>::quiet_NaN();cloud->is_dense=false;
    StableVoxelGrid<PointType> grid;grid.setLeafSize(1,1,1);grid.setMinimumPointsNumberPerVoxel(2);
    std::vector<uint32_t> assignment; grid.set_assignment_output(&assignment);grid.setInputCloud(cloud);
    PointCloudXYZI out;grid.filter(out);
    EXPECT_EQ(assignment,(std::vector<uint32_t>{1,0,1,0,NONE,NONE}));
    auto legacy=out;sort_by_time(legacy);
    std::vector<uint32_t> permutation;sort_by_time(out,&permutation);
    EXPECT_EQ(permutation,(std::vector<uint32_t>{1,0}));
    ASSERT_EQ(out.size(),legacy.size());
    EXPECT_EQ(std::memcmp(out.points.data(),legacy.points.data(),out.size()*sizeof(PointType)),0);
    PointCloudXYZI equal;for(int i=0;i<4;++i) {PointType p{};p.x=i;p.curvature=1;equal.push_back(p);}
    sort_by_time(equal,&permutation);EXPECT_EQ(permutation,(std::vector<uint32_t>{0,1,2,3}));
    cloud->clear();for(int i=0;i<2;++i) {PointType p{};p.x=i*100000;p.y=i*100000;p.z=i*100000;cloud->push_back(p);}
    grid.setInputCloud(cloud);grid.filter(out);EXPECT_EQ(assignment,(std::vector<uint32_t>{0,1}));
}

TEST(Stages, PayloadFixture) {
    Writer w(dir()+"/stages.bin",header());
    auto emit=[&](uint8_t s,uint8_t k,uint32_t f,const Bytes& b){ w.record(s,k,f,NONE,b); };
    sensor_msgs::Imu imu;imu.header.seq=1;imu.header.stamp=ros::Time(12,34);
    imu.angular_velocity.x=1;imu.angular_velocity.y=2;imu.angular_velocity.z=3;
    imu.linear_acceleration.x=4;imu.linear_acceleration.y=5;imu.linear_acceleration.z=6;
    emit(1,3,NONE,payload_s1a(0,0,0,&imu));emit(1,3,NONE,payload_s1a(1,0,1));
    PointCloudXYZI c; PointType p{};p.x=1;p.y=2;p.z=3;p.intensity=4;p.curvature=5;c.push_back(p);
    emit(3,2,NONE,payload_s2a(2,c,{17}));emit(1,3,NONE,payload_s1a(2,1,0));
    emit(3,2,NONE,payload_s2a(3,PointCloudXYZI(),{}));emit(1,3,NONE,payload_s1a(3,1,2));
    SyncPayload s;s.lidar_rec=2;s.trigger_rec=3;s.begin=1.25;s.end=2.5;s.need_init=true;s.first=true;
    s.gravity_norm=9.75;s.gravity=V3D(7,8,9);s.added=2;s.added_first=3;s.last=4;s.next=5;s.front=6;s.count=7;
    emit(2,3,0,payload_s1b(s));emit(4,1,0,payload_s2b_in(c));emit(4,2,0,payload_s2b_out(c,{1},{0}));
    s.first=false;s.added=0;emit(2,3,1,payload_s1b(s));emit(4,1,1,payload_s2b_in(PointCloudXYZI()));
    emit(4,2,1,payload_s2b_out(PointCloudXYZI(),{1},{}));w.finish();
}

TEST(PointOrder, NonSelfInverseAssignmentRemap) {
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    // Voxel order is x=0,2,4. Sorted times select old indices [1,2,0],
    // whose inverse is [2,0,1]. Include two points in each voxel.
    for (int i=0;i<6;++i) {
        PointType p{};
        p.x=2*(i%3)+0.1f*(i/3);p.y=0;p.z=0;
        const float times[]={3,1,2};p.curvature=times[i%3];
        cloud->push_back(p);
    }
    StableVoxelGrid<PointType> grid;grid.setLeafSize(1,1,1);
    std::vector<uint32_t> assignment;
    grid.set_assignment_output(&assignment);grid.setInputCloud(cloud);
    PointCloudXYZI out;grid.filter(out);
    ASSERT_EQ(out.size(),3u);
    ASSERT_EQ(assignment,(std::vector<uint32_t>{0,1,2,0,1,2}));
    sort_by_time_and_remap(out,assignment);
    EXPECT_EQ(assignment,(std::vector<uint32_t>{2,0,1,2,0,1}));
    EXPECT_EQ(out[0].curvature,1);EXPECT_EQ(out[1].curvature,2);EXPECT_EQ(out[2].curvature,3);
}

TEST(PointOrder, OverflowPassThroughAssignmentRemap) {
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    const float times[]={3,1,2};
    for(int i=0;i<3;++i) {
        PointType p{};p.x=p.y=p.z=i*100000;p.curvature=times[i];cloud->push_back(p);
    }
    StableVoxelGrid<PointType> grid;grid.setLeafSize(1,1,1);
    std::vector<uint32_t> assignment;grid.set_assignment_output(&assignment);grid.setInputCloud(cloud);
    PointCloudXYZI out;grid.filter(out);
    ASSERT_EQ(assignment,(std::vector<uint32_t>{0,1,2}));
    ASSERT_EQ(out.size(),3u);
    sort_by_time_and_remap(out,assignment);
    EXPECT_EQ(assignment,(std::vector<uint32_t>{2,0,1}));
    EXPECT_EQ(out[0].x,100000);EXPECT_EQ(out[1].x,200000);EXPECT_EQ(out[2].x,0);
}
