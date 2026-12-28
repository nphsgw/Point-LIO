// 前処理(S2a・S2b・S3a・S3b)の L1 テスト(docs/preprocess-definition.md)。
// B の前処理の挙動を、仕様・解析解・性質と比べる。既存の tests/math/math_tests.cpp は変更しない。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>

#include "Estimator.h"
#include "mapping_core.h"
#include "point_order.h"

namespace {

void expect_point_bits(const PointType &a, const PointType &b, const char *ctx)
{
    const float fa[] = {a.x, a.y, a.z, a.intensity, a.curvature};
    const float fb[] = {b.x, b.y, b.z, b.intensity, b.curvature};
    EXPECT_EQ(std::memcmp(fa, fb, sizeof fa), 0) << ctx;
}

double max_abs(const Eigen::Matrix3d &m) { return m.cwiseAbs().maxCoeff(); }

livox_ros_driver::CustomPoint make_avia_pt(uint32_t offset_time, float x, float y, float z,
                                           uint8_t reflectivity, uint8_t tag, uint8_t line)
{
    livox_ros_driver::CustomPoint p;
    p.offset_time = offset_time;
    p.x = x;
    p.y = y;
    p.z = z;
    p.reflectivity = reflectivity;
    p.tag = tag;
    p.line = line;
    return p;
}

// --- S2a: Avia ---

TEST(PreprocessAvia, SkipsIndexZeroAndFiltersLineTagFilterNumRangeAndDuplicates)
{
    Preprocess pre;
    pre.set(false, AVIA, 0.5, 2);
    pre.N_SCANS = 6;
    pre.det_range = 100.0;
    std::vector<uint32_t> indices;
    pre.source_indices = &indices;

    livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
    // [0]: i=0 は条件を満たしても必ず捨てる(BL-020)。
    msg->points.push_back(make_avia_pt(100000, 1.0f, 0.0f, 0.0f, 10, 0x00, 0));
    // [1]: line=0, tag=0x00 -> valid_num=1 (filter_num=2 で間引き。pl_full[1] は (0,0,0) のまま)。
    msg->points.push_back(make_avia_pt(200000, 2.0f, 0.0f, 0.0f, 20, 0x00, 0));
    // [2]: line=5, tag=0x10 -> valid_num=2 -> 採用。pl_full[1]=(0,0,0) との差 > 1e-7。
    msg->points.push_back(make_avia_pt(300000, 3.0f, 0.0f, 0.0f, 30, 0x10, 5));
    // [3]: line=6 (N_SCANS 以上) -> 無効。
    msg->points.push_back(make_avia_pt(400000, 4.0f, 0.0f, 0.0f, 40, 0x00, 6));
    // [4]: tag=0x20 -> 無効。
    msg->points.push_back(make_avia_pt(500000, 5.0f, 0.0f, 0.0f, 50, 0x20, 1));
    // [5]: tag=0x30 -> 無効。
    msg->points.push_back(make_avia_pt(600000, 6.0f, 0.0f, 0.0f, 60, 0x30, 1));
    // [6]: line=1, tag=0x00 -> valid_num=3 (間引き。pl_full[6] は (0,0,0))。
    msg->points.push_back(make_avia_pt(700000, 7.0f, 0.0f, 0.0f, 70, 0x00, 1));
    // [7]: blind 未満 (0.49m) -> valid_num=4 だが距離で除外。ただし pl_full[7]=(0.49,0,0) は書かれる。
    msg->points.push_back(make_avia_pt(800000, 0.49f, 0.0f, 0.0f, 80, 0x00, 1));
    // [8]: valid_num=5 (間引き。pl_full[8] は (0,0,0))。
    msg->points.push_back(make_avia_pt(900000, 9.0f, 0.0f, 0.0f, 90, 0x00, 1));
    // [9]: det_range 超過 (100.1m) -> valid_num=6 だが距離で除外。
    msg->points.push_back(make_avia_pt(1000000, 100.1f, 0.0f, 0.0f, 100, 0x00, 1));
    // [10]: valid_num=7 (間引き)。
    msg->points.push_back(make_avia_pt(1100000, 1.0f, 0.0f, 0.0f, 110, 0x00, 1));
    // [11]: valid_num=8、採用(境界: dist = 0.5^2 ちょうど)。
    msg->points.push_back(make_avia_pt(1234567, 0.5f, 0.0f, 0.0f, 120, 0x10, 2));
    // [12]: valid_num=9 (間引き。pl_full[12] は (0,0,0))。
    msg->points.push_back(make_avia_pt(1300000, 0.0f, 0.0f, 0.0f, 130, 0x00, 2));
    // [13]: valid_num=10、x=0.5f で [12] の既定値 (0,0,0) と比較されるため採用。
    msg->points.push_back(make_avia_pt(1400000, 0.5f, 0.0f, 0.0f, 140, 0x00, 2));

    msg->point_num = static_cast<uint32_t>(msg->points.size());
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);

    ASSERT_EQ(out->size(), 3u);
    ASSERT_EQ(indices.size(), 3u);
    EXPECT_EQ(indices, (std::vector<uint32_t>{2u, 11u, 13u}));
    for (size_t i = 1; i < indices.size(); ++i) EXPECT_LT(indices[i - 1], indices[i]);

    PointType e0;
    e0.x = 3.0f; e0.y = 0.0f; e0.z = 0.0f; e0.intensity = 30.0f; e0.curvature = 300000.0f / 1000000.0f;
    expect_point_bits(out->points[0], e0, "idx 2");
    PointType e1;
    e1.x = 0.5f; e1.y = 0.0f; e1.z = 0.0f; e1.intensity = 120.0f; e1.curvature = 1234567.0f / 1000000.0f;
    expect_point_bits(out->points[1], e1, "idx 11");
    PointType e2;
    e2.x = 0.5f; e2.y = 0.0f; e2.z = 0.0f; e2.intensity = 140.0f; e2.curvature = 1400000.0f / 1000000.0f;
    expect_point_bits(out->points[2], e2, "idx 13");

    // point_filter_num=1 での重複判定 1e-7 境界(非ゼロ差)と、距離除外より前に pl_full[i-1] を書く副作用(BL-020)。
    pre.set(false, AVIA, 0.5, 1);
    livox_ros_driver::CustomMsg::Ptr dup(new livox_ros_driver::CustomMsg());
    const float just_below_blind = std::nextafter(0.5f, 0.0f);
    dup->points.push_back(make_avia_pt(0, 1.0f, 0.0f, 0.0f, 1, 0x00, 0));              // [0] skipped
    dup->points.push_back(make_avia_pt(1, 2.0f, 0.0f, 0.0f, 2, 0x00, 0));              // [1] kept
    dup->points.push_back(make_avia_pt(2, 2.0f, 5e-8f, 0.0f, 3, 0x00, 0));             // [2] |dy|=5e-8 < 1e-7 -> dup, skipped
    dup->points.push_back(make_avia_pt(3, 2.0f, 2e-7f, 0.0f, 4, 0x00, 0));             // [3] |dy|=1.5e-7 > 1e-7 -> kept
    dup->points.push_back(make_avia_pt(4, 1.0f, 0.0f, 0.0f, 5, 0x00, 0));              // [4] kept
    dup->points.push_back(make_avia_pt(5, 1.0f, 0.0f, 0.0f, 6, 0x20, 0));              // [5] bad tag -> pl_full[5]=(0,0,0)
    dup->points.push_back(make_avia_pt(6, 1.0f, 0.0f, 0.0f, 7, 0x00, 0));              // [6] compared vs (0,0,0) -> kept
    dup->points.push_back(make_avia_pt(7, just_below_blind, 0.0f, 0.0f, 8, 0x00, 0));  // [7] < blind, but written to pl_full[7]
    dup->points.push_back(make_avia_pt(8, 0.5f, 0.0f, 0.0f, 9, 0x00, 0));              // [8] |0.5 - prev|=2.98e-8 < 1e-7 -> dup, skipped
    dup->points.push_back(make_avia_pt(9, 100.0f, 0.0f, 0.0f, 10, 0x00, 0));           // [9] == det_range -> kept
    dup->points.push_back(make_avia_pt(10, 100.0f, 0.0f, 0.0f, 11, 0x00, 0));          // [10] exact dup of [9] -> skipped
    dup->point_num = static_cast<uint32_t>(dup->points.size());
    pre.process(dup, out);
    EXPECT_EQ(indices, (std::vector<uint32_t>{1u, 3u, 4u, 6u, 9u}));
}

TEST(PreprocessAvia, EmptyWhenAllFiltered)
{
    Preprocess pre;
    pre.set(false, AVIA, 0.5, 1);
    pre.N_SCANS = 6;
    std::vector<uint32_t> indices{99u};
    pre.source_indices = &indices;

    livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
    msg->points.push_back(make_avia_pt(0, 1.0f, 0.0f, 0.0f, 1, 0x00, 0));  // i=0 skipped
    msg->points.push_back(make_avia_pt(1, 0.1f, 0.0f, 0.0f, 2, 0x00, 0));  // < blind
    msg->points.push_back(make_avia_pt(2, 2.0f, 0.0f, 0.0f, 3, 0x00, 6));  // >= N_SCANS
    msg->point_num = static_cast<uint32_t>(msg->points.size());
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);
    EXPECT_TRUE(out->empty());
    EXPECT_TRUE(indices.empty());
}

// --- S2a: Ouster ---

TEST(PreprocessOuster, FiltersStrideRangeNaNAndAppliesTimeUnitScale)
{
    pcl::PointCloud<ouster_ros::Point> raw;
    auto add = [&](float x, float y, float z, float inten, uint32_t t) {
        ouster_ros::Point p{};
        p.x = x; p.y = y; p.z = z; p.intensity = inten; p.t = t;
        raw.push_back(p);
    };
    const float nan = std::numeric_limits<float>::quiet_NaN();
    add(5.0f, 0.0f, 0.0f, 10.0f, 1234567u);     // [0] stride pass, kept
    add(6.0f, 0.0f, 0.0f, 20.0f, 2000000u);     // [1] stride skip
    add(3.99f, 0.0f, 0.0f, 30.0f, 3000000u);    // [2] < blind (4.0)
    add(7.0f, 0.0f, 0.0f, 40.0f, 4000000u);     // [3] stride skip
    add(nan, 5.0f, 0.0f, 50.0f, 5000000u);      // [4] NaN x
    add(7.0f, 0.0f, 0.0f, 60.0f, 6000000u);     // [5] stride skip
    add(5.0f, nan, 0.0f, 70.0f, 7000000u);      // [6] NaN y
    add(8.0f, 0.0f, 0.0f, 80.0f, 8000000u);     // [7] stride skip
    add(4.0f, 0.0f, 0.0f, 90.0f, 9000000u);     // [8] == blind -> kept
    add(10.0f, 0.0f, 0.0f, 100.0f, 10000000u);  // [9] stride skip
    add(5.0f, 0.0f, nan, 110.0f, 11000000u);    // [10] NaN z
    add(11.0f, 0.0f, 0.0f, 120.0f, 12000000u);  // [11] stride skip
    add(100.1f, 0.0f, 0.0f, 130.0f, 13000000u); // [12] > det_range (100.0)
    add(12.0f, 0.0f, 0.0f, 140.0f, 14000000u);  // [13] stride skip
    add(100.0f, 0.0f, 0.0f, 150.0f, 15000000u); // [14] == det_range -> kept

    sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
    pcl::toROSMsg(raw, *msg);

    const struct { int unit; float scale; } units[] = {
        {SEC, 1.e3f}, {MS, 1.f}, {US, 1.e-3f}, {NS, 1.e-6f}, {99, 1.f}};
    size_t checked = 0;
    for (const auto &u : units) {
        Preprocess pre;
        pre.set(false, OUST64, 4.0, 2);
        pre.det_range = 100.0;
        pre.time_unit = u.unit;
        std::vector<uint32_t> indices;
        pre.source_indices = &indices;
        PointCloudXYZI::Ptr out(new PointCloudXYZI());
        pre.process(msg, out);

        ASSERT_EQ(out->size(), 3u) << u.unit;
        EXPECT_EQ(indices, (std::vector<uint32_t>{0u, 8u, 14u})) << u.unit;
        for (size_t k = 0; k < out->size(); ++k) {
            const auto &src = raw.points[indices[k]];
            PointType expected;
            expected.x = src.x;
            expected.y = src.y;
            expected.z = src.z;
            expected.intensity = src.intensity;
            expected.curvature = static_cast<float>(src.t) * u.scale;
            expect_point_bits(out->points[k], expected, "ouster unit");
            EXPECT_EQ(out->points[k].normal_x, 0.0f);
            EXPECT_EQ(out->points[k].normal_y, 0.0f);
            EXPECT_EQ(out->points[k].normal_z, 0.0f);
        }
        ++checked;
    }
    EXPECT_EQ(checked, 5u);
}

TEST(PreprocessOuster, EmptyInputReturnsEmpty)
{
    pcl::PointCloud<ouster_ros::Point> raw;
    sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
    pcl::toROSMsg(raw, *msg);
    Preprocess pre;
    pre.set(false, OUST64, 4.0, 4);
    pre.time_unit = NS;
    std::vector<uint32_t> indices{42u};
    pre.source_indices = &indices;
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);
    EXPECT_TRUE(out->empty());
    EXPECT_TRUE(indices.empty());
}

// --- S2b: time_compressing ---

TEST(TimeCompressing, SplitsStrictIncreasesAndPreservesTotalCount)
{
    const struct { std::vector<float> ts; std::vector<int> expected; } cases[] = {
        {{1.0f}, {1}},
        {{1.0f, 1.0f, 1.0f}, {3}},
        {{1.0f, 2.0f, 3.0f}, {1, 1, 1}},
        {{0.0f, 0.0f, 1.5f, 1.5f, 1.5f, 2.0f}, {2, 3, 1}},
        {{0.0f, 1.0f, 1.0f, 2.0f, 3.0f, 3.0f}, {1, 2, 1, 2}},
    };
    size_t checked = 0;
    for (const auto &tc : cases) {
        PointCloudXYZI::Ptr c(new PointCloudXYZI());
        for (float t : tc.ts) {
            PointType p;
            p.curvature = t;
            c->push_back(p);
        }
        auto seq = time_compressing<int>(c);
        EXPECT_EQ(seq, tc.expected) << checked;
        int sum = 0;
        for (int g : seq) sum += g;
        EXPECT_EQ(sum, static_cast<int>(tc.ts.size())) << checked;
        ++checked;
    }
    EXPECT_EQ(checked, 5u);
}

// 台帳 BL-017: 空点群に対して time_compressing は {1} を返す(上流の挙動)。
TEST(TimeCompressing, EmptyCloudReturnsSingleOne)
{
    PointCloudXYZI::Ptr empty(new PointCloudXYZI());
    EXPECT_EQ(time_compressing<int>(empty), (std::vector<int>{1}));
}

// --- S3a: ImuProcess ---

sensor_msgs::Imu::ConstPtr make_imu(const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr)
{
    sensor_msgs::Imu::Ptr m(new sensor_msgs::Imu());
    m->linear_acceleration.x = acc(0);
    m->linear_acceleration.y = acc(1);
    m->linear_acceleration.z = acc(2);
    m->angular_velocity.x = gyr(0);
    m->angular_velocity.y = gyr(1);
    m->angular_velocity.z = gyr(2);
    return m;
}

TEST(ImuInit, MatchesArithmeticMeanAcrossMultipleFrames)
{
    std::mt19937_64 rng(20261222);
    std::uniform_real_distribution<double> da(-12.0, 12.0), dg(-3.0, 3.0);

    ImuProcess proc;
    proc.imu_en = true;
    MeasureGroup meas;
    meas.lidar.reset(new PointCloudXYZI());

    // BL-013 の累積動作を含め、3 フレームに渡って meas.imu をクリアせずに Process を呼ぶ。
    // IMU_init は b_first_frame_ で N=1 に初期化したサンプルを N=1 でもう一度足す((c-c)/1=0)ため、
    // 処理された全サンプルの単純算術平均と一致する。
    std::vector<Eigen::Vector3d> seen_acc;
    size_t frames = 0;
    for (int f = 0; f < 3; ++f) {
        for (int i = 0; i < 5; ++i) {
            meas.imu.push_back(make_imu(Eigen::Vector3d(da(rng), da(rng), da(rng)),
                                        Eigen::Vector3d(dg(rng), dg(rng), dg(rng))));
        }
        for (const auto &im : meas.imu) {
            seen_acc.emplace_back(im->linear_acceleration.x, im->linear_acceleration.y, im->linear_acceleration.z);
        }
        PointCloudXYZI::Ptr out(new PointCloudXYZI());
        proc.Process(meas, out);
        EXPECT_TRUE(proc.imu_need_init_);
        EXPECT_FALSE(proc.after_imu_init_);
        ++frames;
    }
    EXPECT_EQ(frames, 3u);
    ASSERT_EQ(seen_acc.size(), 5u + 10u + 15u);

    Eigen::Vector3d sum_acc = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < seen_acc.size(); ++i) sum_acc += seen_acc[i];
    const Eigen::Vector3d exp_acc = sum_acc / static_cast<double>(seen_acc.size());
    EXPECT_LE((proc.mean_acc - exp_acc).norm(), 1e-13 * std::max(1.0, exp_acc.norm()));
    // mean_gyr は private のため S3a ゴールデンで検証する。
}

TEST(ImuInit, BoundaryAtMaxIniCount)
{
    ImuProcess proc;
    proc.imu_en = true;
    PointType marker;
    marker.x = 7.5f;
    MeasureGroup meas;
    meas.lidar.reset(new PointCloudXYZI());
    meas.lidar->push_back(marker);
    for (int i = 0; i < 99; ++i)
        meas.imu.push_back(make_imu(Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d(0.01, -0.02, 0.03)));

    // 99 件処理後: N は 1 -> 100 (MAX_INI_COUNT ちょうど) なので初期化継続、出力点群は未更新。
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    proc.Process(meas, out);
    EXPECT_TRUE(proc.imu_need_init_);
    EXPECT_FALSE(proc.after_imu_init_);
    EXPECT_TRUE(out->empty());

    // 1 件追加して再度 Process: N は 100 -> 200 (> 100) で初期化完了、点群コピー。
    meas.imu.push_back(make_imu(Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d(0.01, -0.02, 0.03)));
    proc.Process(meas, out);
    EXPECT_FALSE(proc.imu_need_init_);
    EXPECT_FALSE(proc.after_imu_init_);
    ASSERT_EQ(out->size(), 1u);
    EXPECT_EQ(out->points[0].x, 7.5f);

    // 次のフレームで after_imu_init_ が真になる。
    PointCloudXYZI::Ptr out2(new PointCloudXYZI());
    proc.Process(meas, out2);
    EXPECT_FALSE(proc.imu_need_init_);
    EXPECT_TRUE(proc.after_imu_init_);
    ASSERT_EQ(out2->size(), 1u);
    EXPECT_EQ(out2->points[0].x, 7.5f);
}

TEST(ImuInit, EmptyImuDoesNothing)
{
    ImuProcess proc;
    proc.imu_en = true;
    proc.mean_acc = Eigen::Vector3d(1.0, 2.0, 3.0);
    MeasureGroup meas;
    meas.lidar.reset(new PointCloudXYZI());
    meas.lidar->push_back(PointType());
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    proc.Process(meas, out);
    EXPECT_TRUE(proc.imu_need_init_);
    EXPECT_TRUE(proc.b_first_frame_);
    EXPECT_EQ(proc.mean_acc, Eigen::Vector3d(1.0, 2.0, 3.0));
    EXPECT_TRUE(out->empty());
}

// --- S3b: Set_init / init_attitude ---

TEST(SetInit, ParallelGravityReturnsIdentity)
{
    const Eigen::Vector3d gravs[] = {
        Eigen::Vector3d(0, 0, -9.81),
        Eigen::Vector3d(0, 0, 9.81),
        Eigen::Vector3d(1, -2, 3).normalized() * 9.81,
    };
    size_t checked = 0;
    for (const Eigen::Vector3d &g : gravs) {
        ImuProcess p;
        p.gravity_ = g;
        Eigen::Vector3d t = g;
        Eigen::Matrix3d r;
        uint8_t branch = 255;
        p.Set_init(t, r, &branch);
        EXPECT_EQ(branch, 0u);
        EXPECT_EQ(max_abs(r - Eigen::Matrix3d::Identity()), 0.0);

        // align_norm < 1e-6 の微小角も分岐 0。
        Eigen::Vector3d ortho = g.cross(Eigen::Vector3d::UnitX());
        if (ortho.norm() < 1e-6) ortho = g.cross(Eigen::Vector3d::UnitY());
        ortho.normalize();
        Eigen::Vector3d t_small = (g.normalized() + 5e-7 * ortho).normalized() * g.norm();
        branch = 255;
        p.Set_init(t_small, r, &branch);
        EXPECT_EQ(branch, 0u);
        EXPECT_EQ(max_abs(r - Eigen::Matrix3d::Identity()), 0.0);
        ++checked;
    }
    EXPECT_EQ(checked, 3u);
}

// 台帳 BL-009: 逆向きの重力で 180° の回転(行列式 +1)を返す。
TEST(SetInit, AntiParallelGravityReturnsProperRotation)
{
    const Eigen::Vector3d gravs[] = {
        Eigen::Vector3d(0, 0, -9.81),
        Eigen::Vector3d(0, 0, 9.81),
        Eigen::Vector3d(1, -2, 3).normalized() * 9.81,
    };
    size_t checked = 0;
    for (const Eigen::Vector3d &g : gravs) {
        ImuProcess p;
        p.gravity_ = g;
        Eigen::Vector3d t = -g;
        Eigen::Matrix3d r;
        uint8_t branch = 255;
        p.Set_init(t, r, &branch);
        EXPECT_EQ(branch, 1u);
        EXPECT_LE(max_abs(r.transpose() * r - Eigen::Matrix3d::Identity()), 1e-15);
        EXPECT_NEAR(r.determinant(), 1.0, 1e-15);
        EXPECT_LE((r * t - g).norm(), 1e-14 * g.norm());
        ++checked;
    }
    EXPECT_EQ(checked, 3u);
}

TEST(SetInit, GeneralAnglesAlignGravityAndStayOrthogonal)
{
    std::mt19937_64 rng(20261223);
    std::normal_distribution<double> n(0.0, 1.0);
    std::uniform_real_distribution<double> ang_dist(1e-4, 3.13);

    size_t checked = 0;
    const Eigen::Vector3d g(0.0, 0.0, -9.81);
    for (int i = 0; i < 50; ++i) {
        Eigen::Vector3d axis(n(rng), n(rng), n(rng));
        axis.normalize();
        const double angle = ang_dist(rng);
        Eigen::AngleAxisd aa(angle, axis);
        Eigen::Vector3d t = aa * g;

        ImuProcess p;
        p.gravity_ = g;
        Eigen::Matrix3d r;
        uint8_t branch = 255;
        p.Set_init(t, r, &branch);
        EXPECT_EQ(branch, 2u) << i;
        EXPECT_LE(max_abs(r.transpose() * r - Eigen::Matrix3d::Identity()), 1e-14) << i;
        EXPECT_NEAR(r.determinant(), 1.0, 1e-14) << i;
        // hat_grav * tmp_gravity = tmp_gravity × gravity_ なので、rot は IMU 座標系の tmp_gravity を世界座標系の gravity_ へ写す。
        EXPECT_LE((r * t - g).norm(), 1e-13 * g.norm()) << i;
        ++checked;
    }
    EXPECT_EQ(checked, 50u);

    // Exp(v1, v2, v3) の閾値 1e-5 の前後(どちらも Set_init の分岐 2)。
    for (double theta : {5e-6, 9e-6, 1.1e-5, 2e-5}) {
        Eigen::Vector3d t = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitX()) * g;
        ImuProcess p;
        p.gravity_ = g;
        Eigen::Matrix3d r;
        uint8_t branch = 255;
        p.Set_init(t, r, &branch);
        EXPECT_EQ(branch, 2u) << theta;
        if (theta <= 1e-5) {
            EXPECT_EQ(max_abs(r - Eigen::Matrix3d::Identity()), 0.0) << theta;
        } else {
            // Set_init は acos(align_cos) で角を求めるため、小角で条件数が 1/sin(θ) ≈ 1/θ になる。
            const double u = std::pow(2.0, -53);
            EXPECT_LE((r * t - g).norm(), 10.0 * u / theta * g.norm()) << theta;
        }
    }

    // init_attitude の acc = -rot^T * gravity を確認。
    const bool saved_imu_en = imu_en;
    const double saved_g = G_m_s2;
    const auto saved_p_imu = p_imu;
    const auto saved_x = kf_output.x_;
    p_imu.reset(new ImuProcess());
    p_imu->gravity_ = g;
    p_imu->mean_acc = Eigen::Vector3d(0.3, -0.4, 0.85);
    imu_en = true;
    G_m_s2 = 9.81;
    kf_output.x_.gravity = g;
    uint8_t branch = 255;
    init_attitude(&branch);
    EXPECT_EQ(branch, 2u);
    const Eigen::Vector3d expected_acc = -kf_output.x_.rot.transpose() * g;
    EXPECT_LE((kf_output.x_.acc - expected_acc).norm(), 1e-14 * g.norm());
    imu_en = saved_imu_en;
    G_m_s2 = saved_g;
    p_imu = saved_p_imu;
    kf_output.x_ = saved_x;
}

}  // namespace
