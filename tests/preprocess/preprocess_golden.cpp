// 前処理(S2a・S2b・S3a・S3b)の L2 部品ゴールデン出力の生成と照合(形式: PLPREG01 v1)。
// 使い方: preprocess_golden write <ディレクトリ>
//         preprocess_golden check <ディレクトリ>
// 注意: golden/preprocess/ への write は人の承認と専用コミットで行う。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>

#include "Estimator.h"
#include "mapping_core.h"
#include "point_order.h"
#include "trace.h"

namespace {

struct Bytes {
    std::vector<uint8_t> data;
    void u8(uint8_t v) { data.push_back(v); }
    void u16(uint16_t v) { append(&v, sizeof(v)); }
    void u32(uint32_t v) { append(&v, sizeof(v)); }
    void i32(int32_t v) { append(&v, sizeof(v)); }
    void f32(float v) { append(&v, sizeof(v)); }
    void f64(double v) { append(&v, sizeof(v)); }
    void append(const void *p, size_t n)
    {
        const auto *b = static_cast<const uint8_t *>(p);
        data.insert(data.end(), b, b + n);
    }
    void pt5(const PointType &p)
    {
        f32(p.x); f32(p.y); f32(p.z); f32(p.intensity); f32(p.curvature);
    }
    void v3d(const Eigen::Vector3d &v) { f64(v(0)); f64(v(1)); f64(v(2)); }
    void m3d_rm(const Eigen::Matrix3d &m)
    {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) f64(m(r, c));
    }
};

struct Reader {
    const std::vector<uint8_t> &buf;
    size_t off = 0;
    template <class T> T read()
    {
        if (off + sizeof(T) > buf.size()) throw std::runtime_error("truncated golden input");
        T v;
        std::memcpy(&v, buf.data() + off, sizeof(T));
        off += sizeof(T);
        return v;
    }
    uint8_t u8() { return read<uint8_t>(); }
    uint16_t u16() { return read<uint16_t>(); }
    uint32_t u32() { return read<uint32_t>(); }
    int32_t i32() { return read<int32_t>(); }
    float f32() { return read<float>(); }
    double f64() { return read<double>(); }
    Eigen::Vector3d v3d()
    {
        const double x = f64(), y = f64(), z = f64();
        return Eigen::Vector3d(x, y, z);
    }
};

struct Case {
    std::string name;
    uint32_t id;
    std::vector<std::vector<uint8_t>> inputs;
    std::function<std::vector<uint8_t>(const std::vector<uint8_t> &)> run;
};

std::mt19937_64 rng(20261222);

double ureal(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); }
float ufloat(float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); }
int uint_range(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); }

// --- S2a Avia ---

struct AviaPt {
    uint32_t offset_time;
    float x, y, z;
    uint8_t reflectivity, tag, line;
};

std::vector<uint8_t> encode_avia_in(int32_t n_scans, int32_t pfilt, double blind, double det_range,
                                    const std::vector<AviaPt> &pts)
{
    Bytes b;
    b.i32(n_scans);
    b.i32(pfilt);
    b.f64(blind);
    b.f64(det_range);
    b.u32(static_cast<uint32_t>(pts.size()));
    for (const auto &p : pts) {
        b.u32(p.offset_time); b.f32(p.x); b.f32(p.y); b.f32(p.z);
        b.u8(p.reflectivity); b.u8(p.tag); b.u8(p.line);
    }
    return b.data;
}

std::vector<uint8_t> run_s2a_avia(const std::vector<uint8_t> &in)
{
    Reader rd{in};
    const int32_t n_scans = rd.i32();
    const int32_t pfilt = rd.i32();
    const double blind = rd.f64();
    const double det_range = rd.f64();
    const uint32_t n_in = rd.u32();

    livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
    msg->point_num = n_in;
    msg->points.resize(n_in);
    for (uint32_t i = 0; i < n_in; ++i) {
        msg->points[i].offset_time = rd.u32();
        msg->points[i].x = rd.f32();
        msg->points[i].y = rd.f32();
        msg->points[i].z = rd.f32();
        msg->points[i].reflectivity = rd.u8();
        msg->points[i].tag = rd.u8();
        msg->points[i].line = rd.u8();
    }

    Preprocess pre;
    pre.set(false, AVIA, blind, pfilt);
    pre.N_SCANS = n_scans;
    pre.det_range = det_range;
    std::vector<uint32_t> indices;
    pre.source_indices = &indices;
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);

    Bytes b;
    b.u32(static_cast<uint32_t>(out->size()));
    for (const auto &p : out->points) b.pt5(p);
    for (uint32_t idx : indices) b.u32(idx);
    return b.data;
}

std::vector<std::vector<uint8_t>> make_avia_inputs()
{
    std::vector<std::vector<uint8_t>> out;
    // 0: i=0 捨て、line/tag/filter_num/blind/det_range/重複境界
    out.push_back(encode_avia_in(6, 2, 0.5, 1000.0, {
        {100000u, 2.0f, 0.0f, 0.0f, 10, 0x00, 0},
        {200000u, 3.0f, 0.0f, 0.0f, 20, 0x00, 0},
        {300000u, 4.0f, 0.0f, 0.0f, 30, 0x10, 5},
        {400000u, 5.0f, 0.0f, 0.0f, 40, 0x00, 6},
        {500000u, 6.0f, 0.0f, 0.0f, 50, 0x20, 1},
        {600000u, 7.0f, 0.0f, 0.0f, 60, 0x30, 1},
        {700000u, 0.49f, 0.0f, 0.0f, 70, 0x00, 2},
        {800000u, 0.5f, 0.0f, 0.0f, 80, 0x10, 2},
        {900000u, 1000.1f, 0.0f, 0.0f, 90, 0x00, 3},
        {1234567u, 1000.0f, 0.0f, 0.0f, 120, 0x00, 3},
    }));
    // 1: 重複 1e-7 境界(非ゼロ差)と、距離除外より前に pl_full[i-1] を書く副作用(BL-020)
    const float just_below_blind = std::nextafter(0.5f, 0.0f);
    out.push_back(encode_avia_in(6, 1, 0.5, 100.0, {
        {0u, 1.0f, 0.0f, 0.0f, 1, 0x00, 0},
        {1u, 2.0f, 0.0f, 0.0f, 2, 0x00, 0},
        {2u, 2.0f, 5e-8f, 0.0f, 3, 0x00, 0},
        {3u, 2.0f, 2e-7f, 0.0f, 4, 0x00, 0},
        {4u, 2.0f, 2e-7f, 0.0f, 5, 0x20, 0},
        {5u, 2.0f, 2e-7f, 0.0f, 6, 0x00, 0},
        {6u, just_below_blind, 0.0f, 0.0f, 7, 0x00, 0},
        {7u, 0.5f, 0.0f, 0.0f, 8, 0x00, 0},
        {8u, 1.5f, 0.0f, 0.0f, 9, 0x00, 0},
        {9u, 1.5f, 0.0f, 0.0f, 10, 0x00, 0},
    }));
    // 2: 空出力(全除外)
    out.push_back(encode_avia_in(6, 1, 0.5, 1000.0, {
        {10u, 1.0f, 0.0f, 0.0f, 1, 0x00, 0},
        {20u, 0.1f, 0.0f, 0.0f, 2, 0x00, 0},
        {30u, 5.0f, 0.0f, 0.0f, 3, 0x20, 1},
    }));
    // 3: 1点のみ(i=0 のみで必ず空)
    out.push_back(encode_avia_in(6, 1, 0.5, 1000.0, {
        {500000u, 5.0f, 1.0f, 2.0f, 99, 0x00, 0},
    }));
    // 4: 0点
    out.push_back(encode_avia_in(6, 1, 0.5, 1000.0, {}));
    // 5..31: 乱数 27 件(合計 32 件)
    for (int c = 0; c < 27; ++c) {
        const int n = uint_range(2, 48);
        const int pfilt = (c % 3 == 0) ? 1 : (c % 3 == 1 ? 2 : 3);
        const double blind = (c % 2 == 0) ? 0.5 : 1.5;
        std::vector<AviaPt> pts;
        pts.reserve(n);
        for (int i = 0; i < n; ++i) {
            const uint8_t tag_choices[] = {0x00, 0x10, 0x20, 0x30, 0x01, 0x13};
            pts.push_back(AviaPt{
                static_cast<uint32_t>(uint_range(0, 100000000)),
                ufloat(-15.0f, 15.0f), ufloat(-15.0f, 15.0f), ufloat(-5.0f, 5.0f),
                static_cast<uint8_t>(uint_range(0, 255)),
                tag_choices[uint_range(0, 5)],
                static_cast<uint8_t>(uint_range(0, 7)),
            });
        }
        out.push_back(encode_avia_in(6, pfilt, blind, 1000.0, pts));
    }
    return out;
}

// --- S2a Ouster ---

struct OusterPt {
    float x, y, z, intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t ambient;
    uint32_t range;
};

std::vector<uint8_t> encode_ouster_in(int32_t pfilt, int32_t time_unit, double blind, double det_range,
                                      const std::vector<OusterPt> &pts)
{
    Bytes b;
    b.i32(pfilt);
    b.i32(time_unit);
    b.f64(blind);
    b.f64(det_range);
    b.u32(static_cast<uint32_t>(pts.size()));
    for (const auto &p : pts) {
        b.f32(p.x); b.f32(p.y); b.f32(p.z); b.f32(p.intensity);
        b.u32(p.t); b.u16(p.reflectivity); b.u8(p.ring); b.u16(p.ambient); b.u32(p.range);
    }
    return b.data;
}

std::vector<uint8_t> run_s2a_ouster(const std::vector<uint8_t> &in)
{
    Reader rd{in};
    const int32_t pfilt = rd.i32();
    const int32_t time_unit = rd.i32();
    const double blind = rd.f64();
    const double det_range = rd.f64();
    const uint32_t n_in = rd.u32();

    pcl::PointCloud<ouster_ros::Point> raw;
    raw.points.resize(n_in);
    raw.width = n_in;
    raw.height = 1;
    raw.is_dense = false;
    for (uint32_t i = 0; i < n_in; ++i) {
        auto &p = raw.points[i];
        p.x = rd.f32(); p.y = rd.f32(); p.z = rd.f32(); p.intensity = rd.f32();
        p.t = rd.u32(); p.reflectivity = rd.u16(); p.ring = rd.u8(); p.ambient = rd.u16(); p.range = rd.u32();
    }
    sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
    pcl::toROSMsg(raw, *msg);

    Preprocess pre;
    pre.set(false, OUST64, blind, pfilt);
    pre.det_range = det_range;
    pre.time_unit = time_unit;
    std::vector<uint32_t> indices;
    pre.source_indices = &indices;
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);

    Bytes b;
    b.u32(static_cast<uint32_t>(out->size()));
    for (const auto &p : out->points) b.pt5(p);
    for (uint32_t idx : indices) b.u32(idx);
    return b.data;
}

std::vector<std::vector<uint8_t>> make_ouster_inputs()
{
    std::vector<std::vector<uint8_t>> out;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::vector<OusterPt> edge = {
        {5.0f, 0.0f, 0.0f, 10.0f, 1234567u, 1, 0, 2, 5000},
        {6.0f, 0.0f, 0.0f, 20.0f, 2000000u, 2, 1, 3, 6000},
        {3.99f, 0.0f, 0.0f, 30.0f, 3000000u, 3, 2, 4, 3990},
        {nan, 5.0f, 0.0f, 40.0f, 4000000u, 4, 3, 5, 5000},
        {4.0f, 0.0f, 0.0f, 50.0f, 5000000u, 5, 4, 6, 4000},
        {1000.1f, 0.0f, 0.0f, 60.0f, 6000000u, 6, 5, 7, 1000100},
        {5.0f, nan, 0.0f, 70.0f, 7000000u, 7, 6, 8, 5000},
        {5.0f, 0.0f, nan, 80.0f, 8000000u, 8, 7, 9, 5000},
        {1000.0f, 0.0f, 0.0f, 90.0f, 9000000u, 9, 8, 10, 1000000},
    };
    // 0..4: 4 種 time_unit + default(1.f)
    for (int unit : {int(SEC), int(MS), int(US), int(NS), 99}) out.push_back(encode_ouster_in(1, unit, 4.0, 1000.0, edge));
    // 5: point_filter_num=4 (正準設定)
    out.push_back(encode_ouster_in(4, NS, 4.0, 1000.0, edge));
    // 6: 空入力
    out.push_back(encode_ouster_in(4, NS, 4.0, 1000.0, {}));
    // 7: 全点除外
    out.push_back(encode_ouster_in(1, NS, 4.0, 1000.0, {
        {1.0f, 0.0f, 0.0f, 1.0f, 100u, 0, 0, 0, 1000},
        {nan, 1.0f, 1.0f, 2.0f, 200u, 0, 1, 0, 1000},
    }));
    // 8..32: 乱数 25 件(合計 33 件)
    const int units[] = {SEC, MS, US, NS};
    for (int c = 0; c < 25; ++c) {
        const int n = uint_range(4, 48);
        const int pfilt = (c % 2 == 0) ? 4 : 1;
        const int unit = units[c % 4];
        std::vector<OusterPt> pts;
        pts.reserve(n);
        for (int i = 0; i < n; ++i) {
            pts.push_back(OusterPt{
                ufloat(-30.0f, 30.0f), ufloat(-30.0f, 30.0f), ufloat(-10.0f, 10.0f),
                ufloat(0.0f, 255.0f), static_cast<uint32_t>(uint_range(0, 100000000)),
                static_cast<uint16_t>(uint_range(0, 1000)),
                static_cast<uint8_t>(uint_range(0, 127)),
                static_cast<uint16_t>(uint_range(0, 1000)),
                static_cast<uint32_t>(uint_range(0, 100000)),
            });
        }
        out.push_back(encode_ouster_in(pfilt, unit, 4.0, 1000.0, pts));
    }
    return out;
}

// --- S2b Downsample ---

struct Pt5 { float x, y, z, intensity, curvature; };

std::vector<uint8_t> encode_s2b_in(float leaf_size, uint8_t is_dense, const std::vector<Pt5> &pts)
{
    Bytes b;
    b.f32(leaf_size);
    b.u8(is_dense);
    b.u32(static_cast<uint32_t>(pts.size()));
    for (const auto &p : pts) { b.f32(p.x); b.f32(p.y); b.f32(p.z); b.f32(p.intensity); b.f32(p.curvature); }
    return b.data;
}

std::vector<uint8_t> run_s2b(const std::vector<uint8_t> &in)
{
    Reader rd{in};
    const float leaf = rd.f32();
    const uint8_t dense = rd.u8();
    const uint32_t n_in = rd.u32();
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    cloud->points.resize(n_in);
    cloud->width = n_in;
    cloud->height = 1;
    cloud->is_dense = (dense != 0);
    for (uint32_t i = 0; i < n_in; ++i) {
        auto &p = cloud->points[i];
        p.x = rd.f32(); p.y = rd.f32(); p.z = rd.f32(); p.intensity = rd.f32(); p.curvature = rd.f32();
        p.normal_x = 0.0f; p.normal_y = 0.0f; p.normal_z = 0.0f;
    }

    StableVoxelGrid<PointType> filter;
    filter.setLeafSize(leaf, leaf, leaf);
    filter.setInputCloud(cloud);
    std::vector<uint32_t> assignment;
    filter.set_assignment_output(&assignment);
    PointCloudXYZI::Ptr down(new PointCloudXYZI());
    filter.filter(*down);
    filter.set_assignment_output(nullptr);
    sort_by_time_and_remap(*down, assignment);
    const std::vector<int> time_seq = time_compressing<int>(down);

    Bytes b;
    b.u32(static_cast<uint32_t>(down->size()));
    for (const auto &p : down->points) b.pt5(p);
    b.u32(static_cast<uint32_t>(time_seq.size()));
    for (int g : time_seq) b.u32(static_cast<uint32_t>(g));
    for (uint32_t a : assignment) b.u32(a);
    return b.data;
}

std::vector<std::vector<uint8_t>> make_s2b_inputs()
{
    std::vector<std::vector<uint8_t>> out;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    // 0: 空入力(BL-015)
    out.push_back(encode_s2b_in(0.5f, 1, {}));
    // 1: 全非有限 is_dense=0(BL-029)
    out.push_back(encode_s2b_in(0.5f, 0, {{nan, nan, nan, 1.0f, 0.0f}, {inf, -inf, 1.0f, 2.0f, 1.0f}}));
    // 2: 全非有限 is_dense=1(BL-031)
    out.push_back(encode_s2b_in(0.5f, 1, {{nan, 1.0f, 2.0f, 1.0f, 0.0f}, {-inf, -inf, -inf, 2.0f, 1.0f}}));
    // 3: 非有限と有限の混在(is_dense=1)
    out.push_back(encode_s2b_in(0.5f, 1, {
        {nan, 0.0f, 0.0f, 1.0f, 0.0f},
        {1.1f, 2.2f, 3.3f, 10.0f, 5.0f},
        {1.2f, 2.3f, 3.4f, 20.0f, 5.0f},
        {inf, 0.0f, 0.0f, 2.0f, 6.0f},
    }));
    // 4: 桁差ボクセル重心(BL-007: 加算順で f32 和が変わる)
    out.push_back(encode_s2b_in(1.0f, 1, {
        {0.1f, 0.1f, 0.1f, 1.0e7f, 1.0f},
        {0.2f, 0.1f, 0.1f, 1.0f, 1.0f},
        {0.3f, 0.1f, 0.1f, 1.0f, 1.0f},
        {0.4f, 0.1f, 0.1f, -1.0e7f, 1.0f},
        {0.5f, 0.1f, 0.1f, 0.25f, 1.0f},
        {0.6f, 0.1f, 0.1f, 0.25f, 1.0f},
    }));
    // 5: 同値時刻の安定ソート(BL-007)
    out.push_back(encode_s2b_in(0.5f, 1, {
        {0.1f, 0.1f, 0.1f, 1.0f, 10.0f},
        {1.1f, 0.1f, 0.1f, 2.0f, 5.0f},
        {2.1f, 0.1f, 0.1f, 3.0f, 5.0f},
        {3.1f, 0.1f, 0.1f, 4.0f, 10.0f},
        {4.1f, 0.1f, 0.1f, 5.0f, 5.0f},
        {5.1f, 0.1f, 0.1f, 6.0f, 20.0f},
    }));
    // 6: 格子添字オーバーフロー分岐(入力そのまま出力、assignment=0..n-1)
    out.push_back(encode_s2b_in(0.01f, 1, {
        {0.0f, 0.0f, 0.0f, 1.0f, 3.0f},
        {5000.0f, 5000.0f, 5000.0f, 2.0f, 1.0f},
        {100.0f, 0.0f, 0.0f, 3.0f, 1.0f},
    }));
    // 7..31: 乱数 25 件(合計 32 件)
    for (int c = 0; c < 25; ++c) {
        const float leaf = (c % 2 == 0) ? 0.5f : 1.0f;
        const int n = uint_range(5, 60);
        const int groups = uint_range(1, 5);
        std::vector<Pt5> pts;
        pts.reserve(n);
        for (int i = 0; i < n; ++i) {
            pts.push_back(Pt5{
                ufloat(-2.0f, 2.0f), ufloat(-2.0f, 2.0f), ufloat(-1.0f, 1.0f),
                std::pow(10.0f, ufloat(-2.0f, 3.0f)),
                static_cast<float>(uint_range(0, groups - 1)) * 2.5f,
            });
        }
        out.push_back(encode_s2b_in(leaf, 1, pts));
    }
    return out;
}

// --- S3a IMU init ---

struct ImuSample { Eigen::Vector3d ang, acc; };

std::vector<uint8_t> encode_s3a_in(bool first, int32_t N, const Eigen::Vector3d &mean_acc,
                                   const Eigen::Vector3d &mean_gyr, const std::vector<ImuSample> &imus)
{
    Bytes b;
    b.u8(first ? 1 : 0);
    b.i32(N);
    b.v3d(mean_acc);
    b.v3d(mean_gyr);
    b.u32(static_cast<uint32_t>(imus.size()));
    for (const auto &s : imus) { b.v3d(s.ang); b.v3d(s.acc); }
    return b.data;
}

std::vector<uint8_t> run_s3a(const std::vector<uint8_t> &in)
{
    Reader rd{in};
    const bool first = (rd.u8() != 0);
    const int32_t N = rd.i32();
    const Eigen::Vector3d mean_acc = rd.v3d();
    const Eigen::Vector3d mean_gyr = rd.v3d();
    const uint32_t m = rd.u32();

    MeasureGroup meas;
    meas.lidar.reset(new PointCloudXYZI());
    for (uint32_t i = 0; i < m; ++i) {
        const Eigen::Vector3d ang = rd.v3d();
        const Eigen::Vector3d acc = rd.v3d();
        sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
        msg->angular_velocity.x = ang(0); msg->angular_velocity.y = ang(1); msg->angular_velocity.z = ang(2);
        msg->linear_acceleration.x = acc(0); msg->linear_acceleration.y = acc(1); msg->linear_acceleration.z = acc(2);
        meas.imu.push_back(msg);
    }

    ImuProcess proc;
    proc.imu_en = true;
    proc.imu_need_init_ = true;
    proc.restore_initialization(first, N, mean_acc, mean_gyr);

    // mean_gyr と init_iter_num は private のため、trace::Writer の Observer 経由で本番と同じ S3a OUT を読む。
    trace::Header h;
    h.commit = std::string(40, '0');
    h.build = "V0";
    h.compiler = "preprocess_golden";
    h.image = "sha256:" + std::string(64, '0');
    h.threads = "1";
    h.cpu = "golden";
    h.config_sha256 = std::string(64, '0');
    h.input_sha256 = std::string(64, '0');
    std::vector<uint8_t> s3a_out;
    g_trace.reset(new trace::Writer(h, [&](uint8_t stage, uint8_t kind, uint32_t, uint32_t, const trace::Bytes &payload) {
        if (stage == 5 && kind == 2) s3a_out = payload.data;
    }));
    PointCloudXYZI::Ptr dummy(new PointCloudXYZI());
    proc.Process(meas, dummy);
    g_trace->finish(0);
    g_trace.reset();
    if (s3a_out.size() != 54) throw std::runtime_error("failed to capture S3a OUT payload");
    return s3a_out;
}

std::vector<std::vector<uint8_t>> make_s3a_inputs()
{
    std::vector<std::vector<uint8_t>> out;
    auto rand_imus = [&](int m, double acc_scale, double gyr_scale) {
        std::vector<ImuSample> v;
        v.reserve(m);
        for (int i = 0; i < m; ++i) {
            v.push_back(ImuSample{
                Eigen::Vector3d(ureal(-gyr_scale, gyr_scale), ureal(-gyr_scale, gyr_scale), ureal(-gyr_scale, gyr_scale)),
                Eigen::Vector3d(ureal(-acc_scale, acc_scale), ureal(-acc_scale, acc_scale), ureal(-acc_scale, acc_scale)),
            });
        }
        return v;
    };
    // 0: 初回 1 件
    out.push_back(encode_s3a_in(true, 1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), rand_imus(1, 10.0, 0.5)));
    // 1: 初回 99 件(N=100 ちょうど -> imu_need_init=1)
    out.push_back(encode_s3a_in(true, 1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), rand_imus(99, 10.0, 0.5)));
    // 2: 初回 100 件(N=101 -> imu_need_init=0)
    out.push_back(encode_s3a_in(true, 1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), rand_imus(100, 10.0, 0.5)));
    // 3: 継続 N=100 -> 101
    out.push_back(encode_s3a_in(false, 100, Eigen::Vector3d(0.1, -0.2, 9.8), Eigen::Vector3d(0.01, -0.02, 0.03),
                                rand_imus(1, 10.0, 0.5)));
    // 4: 継続 N=50 -> 100 (境界)
    out.push_back(encode_s3a_in(false, 50, Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(0.0, 0.0, 0.0),
                                rand_imus(50, 2.0, 1.0)));
    // 5..31: 乱数 27 件(合計 32 件)
    for (int c = 0; c < 27; ++c) {
        const bool first = (c % 3 == 0);
        const int32_t N = first ? 1 : uint_range(2, 105);
        const int m = uint_range(1, 40);
        const double acc_scale = (c % 2 == 0) ? 1.5 : 15.0;
        const Eigen::Vector3d ma = first ? Eigen::Vector3d::Zero()
                                         : Eigen::Vector3d(ureal(-1, 1), ureal(-1, 1), ureal(-10, 10));
        const Eigen::Vector3d mg = first ? Eigen::Vector3d::Zero()
                                         : Eigen::Vector3d(ureal(-0.1, 0.1), ureal(-0.1, 0.1), ureal(-0.1, 0.1));
        out.push_back(encode_s3a_in(first, N, ma, mg, rand_imus(m, acc_scale, 2.0)));
    }
    return out;
}

// --- S3b init_attitude / Set_init ---

std::vector<uint8_t> encode_s3b_in(const Eigen::Vector3d &mean_acc, const Eigen::Vector3d &gravity, double g_norm)
{
    Bytes b;
    b.v3d(mean_acc);
    b.v3d(gravity);
    b.f64(g_norm);
    return b.data;
}

std::vector<uint8_t> run_s3b(const std::vector<uint8_t> &in)
{
    Reader rd{in};
    const Eigen::Vector3d mean_acc = rd.v3d();
    const Eigen::Vector3d gravity = rd.v3d();
    const double g_norm = rd.f64();

    const bool saved_imu_en = imu_en;
    const double saved_g = G_m_s2;
    const auto saved_p_imu = p_imu;
    const auto saved_x = kf_output.x_;

    p_imu.reset(new ImuProcess());
    p_imu->gravity_ = gravity;
    p_imu->mean_acc = mean_acc;
    imu_en = true;
    G_m_s2 = g_norm;
    kf_output.x_.gravity = gravity;

    uint8_t branch = 255;
    init_attitude(&branch);

    Bytes b;
    b.u8(branch);
    b.m3d_rm(kf_output.x_.rot);
    b.v3d(kf_output.x_.acc);

    imu_en = saved_imu_en;
    G_m_s2 = saved_g;
    p_imu = saved_p_imu;
    kf_output.x_ = saved_x;
    return b.data;
}

std::vector<std::vector<uint8_t>> make_s3b_inputs()
{
    std::vector<std::vector<uint8_t>> out;
    const std::vector<Eigen::Vector3d> gravs = {
        Eigen::Vector3d(0.0, 0.0, -9.81),
        Eigen::Vector3d(0.0, 0.0, 9.81),
        Eigen::Vector3d(9.81, 0.0, 0.0),
        Eigen::Vector3d(-9.81, 0.0, 0.0),
        Eigen::Vector3d(0.0, 9.81, 0.0),
        Eigen::Vector3d(1.0, -2.0, 3.0).normalized() * 9.81,
    };
    // 0..5: 分岐 0(平行、mean_acc = -gravity)
    for (const auto &g : gravs) out.push_back(encode_s3b_in(-g, g, g.norm()));
    // 6..11: 分岐 1(逆向き、BL-009: mean_acc = +gravity)
    for (const auto &g : gravs) out.push_back(encode_s3b_in(g, g, g.norm()));
    // 12..17: 分岐 0 / 2 境界(align_norm ≒ 1e-6)と Exp 閾値 1e-5 の前後
    const Eigen::Vector3d g0(0.0, 0.0, -9.81);
    for (double theta : {5e-7, 1.5e-6, 5e-6, 9e-6, 1.1e-5, 2e-5}) {
        const Eigen::Vector3d t = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitX()) * g0;
        out.push_back(encode_s3b_in(-t, g0, 9.81));
    }
    // 18..21: π 近傍(分岐 1 / 分岐 2 境界)
    for (double delta : {5e-7, 2e-6, 1e-4, 1e-2}) {
        const Eigen::Vector3d t = Eigen::AngleAxisd(M_PI - delta, Eigen::Vector3d::UnitY()) * g0;
        out.push_back(encode_s3b_in(-t, g0, 9.81));
    }
    // 22..41: 乱数 20 件(合計 42 件)
    std::normal_distribution<double> nd(0.0, 1.0);
    for (int c = 0; c < 20; ++c) {
        Eigen::Vector3d dir(nd(rng), nd(rng), nd(rng));
        dir.normalize();
        const double scale = (c % 2 == 0) ? 1.0 : 9.81;
        const Eigen::Vector3d g = gravs[c % gravs.size()];
        out.push_back(encode_s3b_in(dir * scale, g, g.norm()));
    }
    return out;
}

std::string encode_file(const Case &c)
{
    Bytes b;
    b.append("PLPREG01", 8);
    b.u32(1);
    b.u32(c.id);
    b.u32(static_cast<uint32_t>(c.inputs.size()));
    for (const auto &in : c.inputs) {
        const auto out = c.run(in);
        b.u32(static_cast<uint32_t>(in.size()));
        b.append(in.data(), in.size());
        b.u32(static_cast<uint32_t>(out.size()));
        b.append(out.data(), out.size());
    }
    return std::string(reinterpret_cast<const char *>(b.data.data()), b.data.size());
}

std::vector<Case> all_cases()
{
    return {
        {"s2a_avia", 1, make_avia_inputs(), run_s2a_avia},
        {"s2a_ouster", 2, make_ouster_inputs(), run_s2a_ouster},
        {"s2b_downsample", 3, make_s2b_inputs(), run_s2b},
        {"s3a_imu_init", 4, make_s3a_inputs(), run_s3a},
        {"s3b_init_attitude", 5, make_s3b_inputs(), run_s3b},
    };
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc != 3 || (std::string(argv[1]) != "write" && std::string(argv[1]) != "check")) {
        std::cerr << "usage: preprocess_golden write|check <dir>\n";
        return 2;
    }
    const std::string mode = argv[1];
    const std::string dir = argv[2];
    int failures = 0;
    try {
        for (const auto &c : all_cases()) {
            const std::string path = dir + "/" + c.name + ".bin";
            const std::string bytes = encode_file(c);
            if (mode == "write") {
                std::ofstream out(path, std::ios::binary);
                if (!out) throw std::runtime_error("cannot write " + path);
                out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
                out.close();
                if (!out) throw std::runtime_error("write failed " + path);
                std::cout << "wrote " << c.name << " records=" << c.inputs.size() << " bytes=" << bytes.size() << "\n";
            } else {
                std::ifstream in(path, std::ios::binary);
                if (!in) throw std::runtime_error("cannot read " + path);
                std::string got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                if (got == bytes) {
                    std::cout << "ok " << c.name << " records=" << c.inputs.size() << "\n";
                } else {
                    std::cerr << "FAIL " << c.name << " bytes differ (got=" << got.size()
                              << " expected=" << bytes.size() << ")\n";
                    ++failures;
                }
            }
        }
    } catch (const std::exception &e) {
        std::cerr << "ERROR: " << e.what() << "\n";
        return 2;
    }
    return failures ? 1 : 0;
}
