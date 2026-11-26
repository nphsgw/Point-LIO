#include "trace.h"
#include "point_order.h"
#include "ivox/ivox3d.h"
#include "IMU_Processing.h"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <csignal>
#include <sys/resource.h>
using namespace trace;
TEST(Stages, OutputAndMapPayloads) {
    state_output s;s.rot=M3D::Identity();s.pos=V3D(1,2,3);
    geometry_msgs::Pose pose;pose.position.x=1;pose.position.y=2;pose.position.z=3;
    pose.orientation.w=1;
    auto b=payload_s9(s,12.25,12,250000000,pose);
    EXPECT_EQ(b.data.size(),81u);
    Bytes expected;expected.H(hash_state(s));expected.f64(12.25);expected.u32(12);expected.u32(250000000);
    for(double x:{1.,2.,3.,0.,0.,0.,1.})expected.f64(x);
    expected.u8(0);EXPECT_EQ(b.data,expected.data);
    for(int axis=0;axis<3;++axis) {
        M3D r=-M3D::Identity();r(axis,axis)=1;s.rot=r;
        EXPECT_EQ(payload_s9(s,0,0,0,pose).data.back(),axis+1);
    }
    M3D r;r<<0,0,1,1,0,0,0,1,0;s.rot=r; // trace==0, equal diagonal maxima
    EXPECT_EQ(payload_s9(s,0,0,0,pose).data.back(),1);
    r<<-1,0,0,0,0,1,0,1,0;s.rot=r; // tie between diagonal 1 and 2
    EXPECT_EQ(payload_s9(s,0,0,0,pose).data.back(),2);
    EXPECT_EQ(payload_s8_in(false,{},{},{},{}).data,std::vector<uint8_t>({0}));
    PointVector points(5);for(auto& p:points)p=PointType{};
    const std::vector<std::vector<uint32_t>> ids={{1,2},{},{3},{4},{}};
    std::vector<PointVector> actual(5);std::vector<Bytes> values(5);
    for(size_t i=0;i<5;++i)for(auto id:ids[i]) {
        PointType p{};p.x=id;p.y=2*id;p.z=3*id;p.intensity=id+1;
        actual[i].push_back(p);values[i].PW(p);
    }
    auto in=payload_s8_in(true,points,actual,ids,values);
    expected.data.clear();expected.B(true);expected.u32(5);expected.H(hash_points(points,true));
    expected.H(hash_near({{1,2},{},{3},{4},{}}));EXPECT_EQ(in.data,expected.data);
    auto broken=actual;broken[0][0].x+=1;
    EXPECT_THROW(payload_s8_in(true,points,broken,ids,values),std::runtime_error);
    broken=actual;std::swap(broken[0][0],broken[0][1]);
    EXPECT_THROW(payload_s8_in(true,points,broken,ids,values),std::runtime_error);
    broken=actual;broken[1].push_back(PointType{});
    EXPECT_THROW(payload_s8_in(true,points,broken,ids,values),std::runtime_error);
    broken.pop_back();EXPECT_THROW(payload_s8_in(true,points,broken,ids,values),std::runtime_error);
    EvictedCells cells={{{-1,2,-3},7}};
    auto out=payload_s8_out({0,2,4},31,cells,29);
    expected.data.clear();for(uint32_t x:{3,0,2,4,31,1})expected.u32(x);
    expected.CELL({{-1,2,-3}},7);expected.H(29);EXPECT_EQ(out.data,expected.data);
}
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
    // Stage 8..12 validation makes the old arbitrary stage 8/9 payloads invalid
    // for reasons unrelated to call numbering; use valid S1a records instead.
    // valid-divergence.bin uses grp=NONE for S3b, as carried over from step 4
    // (trace-b.md); the grp!=NONE negative is test_divergence_s3b_identifiers_and_order.
    Writer w(dir()+"/valid.bin",header());
    Bytes p=payload_s1a(0,0,1); EXPECT_EQ(w.record(1,3,NONE,NONE,p),0u);
    p=payload_s1a(1,0,1); EXPECT_EQ(w.record(1,3,NONE,NONE,p),1u); w.finish();
    terminal(dir()+"/valid.bin",0,2,2);
    auto b=read(dir()+"/valid.bin"); const size_t start=header().bytes().data.size();
    ASSERT_EQ(b.size(),start+24+24+23);
    EXPECT_EQ(b[start],1); EXPECT_EQ(b[start+1],3); EXPECT_EQ(b[start+14],6); EXPECT_EQ(b[start+18],0);
    EXPECT_EQ(b[start+24],1); EXPECT_EQ(b[start+25],3); EXPECT_EQ(b[start+26],1);
    auto divergence=header(); divergence.mode=1;
    Writer skipped(dir()+"/valid-divergence.bin",divergence);
    EXPECT_EQ(skipped.record(1,3,NONE,NONE,{},false),0u);
    EXPECT_EQ(skipped.record(6,2,3,NONE,Bytes{{0,1}}),1u); skipped.finish();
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
    MeasureGroup meas;for(uint32_t seq:{1u,2u}) {sensor_msgs::Imu::Ptr i(new sensor_msgs::Imu());i->header.seq=seq;meas.imu.push_back(i);}
    emit(2,3,0,payload_s1b(s));
    emit(5,1,0,payload_s3a_in(true,1,V3D::Zero(),V3D::Zero(),meas));
    emit(5,2,0,payload_s3a_out(V3D(1,2,3),V3D(4,5,6),false,3,true));
    emit(4,1,0,payload_s2b_in(c));emit(4,2,0,payload_s2b_out(c,{1},{0}));
    emit(3,2,NONE,payload_s2a(4,c,{19}));emit(1,3,NONE,payload_s1a(4,1,0));
    s.first=false;s.added=0;s.lidar_rec=4;s.trigger_rec=4;emit(2,3,1,payload_s1b(s));
    emit(5,1,1,payload_s3a_in(false,3,V3D(1,2,3),V3D(4,5,6),meas));
    emit(5,2,1,payload_s3a_out(V3D(2,3,4),V3D(5,6,7),false,5,true));
    emit(4,1,1,payload_s2b_in(PointCloudXYZI()));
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

TEST(Initialization, BranchOutputPreservesRotation) {
    ImuProcess imu; imu.gravity_=V3D(0,0,-9.81);
    const V3D inputs[]={V3D(0,0,-9.81),V3D(0,0,9.81),V3D(1,2,-9)};
    for(uint8_t i=0;i<3;++i) {
        V3D v=inputs[i]; M3D a,b; uint8_t branch=255;
        imu.Set_init(v,a,&branch); imu.Set_init(v,b,nullptr);
        EXPECT_EQ(branch,i); EXPECT_EQ(std::memcmp(a.data(),b.data(),9*sizeof(double)),0);
    }
}

TEST(Initialization, MapSummaryAndEvictions) {
    using Vox=faster_lio::IVox<3,faster_lio::IVoxNodeType::DEFAULT,PointType>;
    Vox::Options options; options.resolution_=1;options.capacity_=3;
    Vox a(options),b(options);std::vector<std::pair<Vox::KeyType,uint32_t>> evicted;
    Vox::PointVector points;
    // Capacity 3 retains 2 cells. Touch x=0 before inserting x=2, then x=3.
    for(float x:{0.1f,1.1f,0.2f,2.1f,3.1f}) {PointType p{};p.x=x;points.push_back(p);}
    a.AddPoints(points,&evicted);b.AddPoints(points);
    ASSERT_EQ(evicted.size(),2u);
    EXPECT_EQ(evicted[0].first,Vox::KeyType(1,0,0));EXPECT_EQ(evicted[0].second,1u);
    EXPECT_EQ(evicted[1].first,Vox::KeyType(0,0,0));EXPECT_EQ(evicted[1].second,2u);
    Bytes expected;expected.CELL({{3,0,0}},1);expected.u32(4);expected.CELL({{2,0,0}},1);expected.u32(3);
    EXPECT_EQ(map_summary_bytes(a).data,expected.data);
    EXPECT_EQ(hash_map(a),xxhash64(expected.data.data(),expected.data.size()));
    EXPECT_EQ(map_summary_bytes(a).data,map_summary_bytes(b).data);
    // 容量2ではセルを1つだけ保持し、新規セルごとに直前のセルを退避する。
    options.capacity_=2;Vox small(options);evicted.clear();small.AddPoints(points,&evicted);
    ASSERT_EQ(evicted.size(),4u);
    const int keys[]={0,1,0,2};
    for(size_t i=0;i<4;++i) {EXPECT_EQ(evicted[i].first,Vox::KeyType(keys[i],0,0));EXPECT_EQ(evicted[i].second,1u);}
    Bytes one;one.CELL({{3,0,0}},1);one.u32(4);EXPECT_EQ(map_summary_bytes(small).data,one.data);
    std::ofstream f(dir()+"/map-summary.raw",std::ios::binary);
    f.write(reinterpret_cast<const char*>(expected.data.data()),expected.data.size());ASSERT_TRUE(f.good());
}

TEST(Initialization, PayloadFixturesAndNonfinite) {
    state_output s; s.pos=V3D(1,2,3);
    s.rot=SO3(Eigen::Quaterniond(0.5,0.5,0.5,0.5).toRotationMatrix());
    s.offset_R_L_I=SO3(Eigen::Quaterniond(0.5,-0.5,0.5,0.5).toRotationMatrix());
    int v=4;auto vec=[&](auto& x){for(int i=0;i<3;++i)x[i]=v++;};
    vec(s.offset_T_L_I);vec(s.vel);vec(s.omg);vec(s.acc);vec(s.gravity);vec(s.bg);vec(s.ba);
    Eigen::Matrix<double,30,30> cov;
    for(int r=0;r<30;++r)for(int c=0;c<30;++c)cov(r,c)=100*r+c+0.25;
    PointCloudXYZI points;PointType p{};p.x=1;p.y=2;p.z=3;p.intensity=4;p.curvature=5;points.push_back(p);
    MeasureGroup meas; sensor_msgs::Imu::Ptr imu(new sensor_msgs::Imu());imu->header.seq=10;meas.imu.push_back(imu);
    using Key=Eigen::Vector3i;
    std::vector<std::pair<Key,uint32_t>> evicted{{Key(-1,2,-3),4}};
    std::vector<Bytes> payloads{
        payload_s3a_in(true,1,V3D(0,0,0),V3D(0,0,0),meas),
        payload_s3a_out(V3D(1,2,3),V3D(4,5,6),false,102,false),
        payload_s3b_in(V3D(1,2,3),9.75,s,cov),payload_s3b_out(2,s,cov,true),
        payload_s3c_in(s,points,17),payload_s3c_out(points,false,0,0,evicted,42),
        payload_s3c_out(points,true,0,18,evicted,42)};
    std::ofstream f(dir()+"/initialization.raw",std::ios::binary);
    for(const auto& payload:payloads) {Bytes b;b.u32(payload.data.size());b.data.insert(b.data.end(),payload.data.begin(),payload.data.end());f.write(reinterpret_cast<const char*>(b.data.data()),b.data.size());}
    ASSERT_TRUE(f.good());
    EXPECT_EQ(payload_s3b_out(2,s,cov,false).data,(std::vector<uint8_t>{0,0}));
    s.ba[2]=std::numeric_limits<double>::quiet_NaN();cov(29,28)=std::numeric_limits<double>::infinity();
    EXPECT_EQ(payload_s3b_out(2,s,cov,false).data,(std::vector<uint8_t>{1,1}));
    auto full=payload_s3b_out(2,s,cov,true);EXPECT_EQ(full.data[full.data.size()-2],1);EXPECT_EQ(full.data.back(),1);
}

TEST(Initialization, NonfiniteEveryComponent) {
    state_output state;
    Eigen::Matrix<double,30,30> cov=Eigen::Matrix<double,30,30>::Identity();
    std::vector<double*> components;
    auto vec=[&](auto& v){for(int i=0;i<3;++i)components.push_back(&v[i]);};
    auto matrix=[&](auto& m){for(int r=0;r<3;++r)for(int c=0;c<3;++c)components.push_back(&m(r,c));};
    vec(state.pos);matrix(state.rot);matrix(state.offset_R_L_I);vec(state.offset_T_L_I);
    vec(state.vel);vec(state.omg);vec(state.acc);vec(state.gravity);vec(state.bg);vec(state.ba);
    ASSERT_EQ(components.size(),42u);
    EXPECT_FALSE(state_nonfinite(state));
    const double bad_values[]={std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()};
    size_t state_checked=0,cov_checked=0;
    for(double bad:bad_values) {
        for(size_t i=0;i<components.size();++i) {
            SCOPED_TRACE(i);
            SCOPED_TRACE(std::isnan(bad)?"NaN":"Inf");
            const double saved=*components[i];*components[i]=bad;
            EXPECT_TRUE(state_nonfinite(state));
            EXPECT_EQ(payload_s3b_out(0,state,cov,false).data,(std::vector<uint8_t>{1,0}));
            const auto full=payload_s3b_out(0,state,cov,true);
            EXPECT_EQ(full.data[full.data.size()-2],1);EXPECT_EQ(full.data.back(),0);
            *components[i]=saved;++state_checked;
        }
        for(const auto& rc:std::vector<std::pair<int,int>>{{0,0},{0,29},{17,11},{29,29}}) {
            SCOPED_TRACE(rc.first);
            SCOPED_TRACE(rc.second);
            const double saved=cov(rc.first,rc.second);cov(rc.first,rc.second)=bad;
            EXPECT_FALSE(state_nonfinite(state));
            EXPECT_EQ(payload_s3b_out(0,state,cov,false).data,(std::vector<uint8_t>{0,1}));
            const auto full=payload_s3b_out(0,state,cov,true);
            EXPECT_EQ(full.data[full.data.size()-2],0);EXPECT_EQ(full.data.back(),1);
            cov(rc.first,rc.second)=saved;++cov_checked;
        }
    }
    EXPECT_EQ(state_checked,84u);EXPECT_EQ(cov_checked,8u);
    EXPECT_EQ(payload_s3b_out(0,state,cov,false).data,(std::vector<uint8_t>{0,0}));
}

TEST(GroupPayload, StateCovarianceAndDivergence) {
    state_output s; Eigen::Matrix<double,30,30> cov=Eigen::Matrix<double,30,30>::Identity();
    auto full=payload_prediction_out(0.25,4.0,s,cov,true,false);
    EXPECT_EQ(full.data.size(),370u);
    auto divergence=payload_prediction_out(0.25,4.0,s,cov,false,false);
    EXPECT_EQ(divergence.data,(std::vector<uint8_t>{0,0}));
    s.ba[2]=std::numeric_limits<double>::infinity();cov(29,28)=std::numeric_limits<double>::quiet_NaN();
    divergence=payload_prediction_out(0.25,4.0,s,cov,false,true);
    EXPECT_EQ(divergence.data,(std::vector<uint8_t>{1,1}));
    full=payload_prediction_out(0.25,4.0,s,cov,true,true);
    EXPECT_EQ(full.data.size(),7570u);EXPECT_EQ(full.data[full.data.size()-2],1);EXPECT_EQ(full.data.back(),1);
}

TEST(GroupPayload, ImuOutputsComeFromObservation) {
    using Filter=esekfom::esekf<state_output,30,input_ikfom>;
    auto observation=[](state_output&,esekfom::dyn_share_modified<double>& d) {
        for(int i=0;i<6;++i){d.satu_check[i]=(i%2==1);d.z_IMU[i]=i+0.25;d.R_IMU[i]=2.0;}
    };
    Filter plain,recorded;
    plain.init_dyn_share_modified_3h(nullptr,nullptr,nullptr,observation);
    recorded.init_dyn_share_modified_3h(nullptr,nullptr,nullptr,observation);
    bool saturation[6];Eigen::Matrix<double,6,1> z;
    plain.update_iterated_dyn_share_IMU();recorded.update_iterated_dyn_share_IMU(saturation,&z);
    for(int i=0;i<6;++i){EXPECT_EQ(saturation[i],i%2==1);EXPECT_EQ(z[i],i+0.25);}
    Bytes a,b;a.STATE(plain.x_);b.STATE(recorded.x_);EXPECT_EQ(a.data,b.data);
    a.data.clear();b.data.clear();a.COV(plain.get_P());b.COV(recorded.get_P());EXPECT_EQ(a.data,b.data);
}

TEST(Writer, HeaderFrameAndGroupOffsets) {
    const std::string path=dir()+"/header-offsets.raw";
    Writer w(path,header());
    w.record(9,2,0x12345678u,0x9abcdef0u,{});w.finish();
    auto bytes=read(path);const auto start=header().bytes().data.size();
    ASSERT_GE(bytes.size(),start+18);
    const std::vector<uint8_t> expected={0x78,0x56,0x34,0x12,0xf0,0xde,0xbc,0x9a};
    EXPECT_EQ((std::vector<uint8_t>(bytes.begin()+start+6,bytes.begin()+start+14)),expected);
}

TEST(S7, FailurePriorityAndThinning) {
    trace::S7Point short_point, failed_plane, rejected;
    failed_plane.fitted=true;failed_plane.near={1,2,3,4,5};
    rejected=failed_plane;rejected.plane=true;
    EXPECT_EQ(trace::s7_failure({short_point,short_point}),1);
    EXPECT_EQ(trace::s7_failure({failed_plane,short_point}),2);
    EXPECT_EQ(trace::s7_failure({rejected,short_point}),3);
    EXPECT_EQ(trace::s7_failure({rejected,failed_plane}),3);
    auto h=header();trace::S7Thinning thin(h.interval,h.first);
    for(uint32_t i=0;i<140;++i) EXPECT_EQ(thin.select(i,false,false,true,0,0),i<100 || i%64==0);
    EXPECT_TRUE(thin.select(140,true,false,true,0,0));
    EXPECT_TRUE(thin.select(141,false,true,true,0,0));
    for(int failure=1;failure<=3;++failure) {
        for(uint32_t i=0;i<110;++i) {
            uint32_t seq=142+110*(failure-1)+i;
            EXPECT_EQ(thin.select(seq,false,false,false,2,failure),i<100 || seq%64==0);
        }
    }
    trace::S7Thinning all(1,100);
    for(uint32_t i=0;i<140;++i) EXPECT_TRUE(all.select(i,false,false,true,0,0));
}

TEST(S7, OutputsDoNotChangeUpdate) {
    using Filter=esekfom::esekf<state_output,30,input_ikfom>;
    for(int n:{0,1,29,30,31}) {
        static int rows;rows=n;
        auto observation=[](state_output&,Eigen::Matrix3d,Eigen::Matrix3d,esekfom::dyn_share_modified<double>& d) {
            d.valid=rows!=0;if(!d.valid)return;
            d.h_x=Eigen::MatrixXd::Zero(rows,12);d.z=Eigen::VectorXd::Constant(rows,0.125);d.M_Noise=2;
            for(int i=0;i<rows;++i)d.h_x(i,i%12)=0.25;
        };
        Filter plain,recorded;plain.init_dyn_share_modified_3h(nullptr,nullptr,observation,nullptr);
        recorded.init_dyn_share_modified_3h(nullptr,nullptr,observation,nullptr);
        uint8_t branch=99;Eigen::MatrixXd z,hx;
        EXPECT_EQ(plain.update_iterated_dyn_share_modified(),recorded.update_iterated_dyn_share_modified(&branch,&z,&hx));
        EXPECT_EQ(branch,n==0?2:n<30?0:1);EXPECT_EQ(z.rows(),n);EXPECT_EQ(hx.rows(),n);EXPECT_EQ(hx.cols(),12);
        for(int r=0;r<n;++r){EXPECT_EQ(z(r,0),0.125);for(int c=0;c<12;++c)EXPECT_EQ(hx(r,c),c==r%12?0.25:0.0);}
        Bytes a,b;a.STATE(plain.x_);b.STATE(recorded.x_);EXPECT_EQ(a.data,b.data);
        a.data.clear();b.data.clear();a.COV(plain.get_P());b.COV(recorded.get_P());EXPECT_EQ(a.data,b.data);
    }
}

#include "s7_model_cases.inc"
