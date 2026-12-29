// L1 tests for the iVox scope (IVox, pointBodyToWorld, S3c init_map_frame, S8 MapIncremental).
// Independent mathematical, structural, and boundary assertions per docs/ivox-definition.md.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <tuple>
#include <vector>

#include "Estimator.h"
#include "mapping_core.h"
#include "parameters.h"
#include "trace.h"

extern PointCloudXYZI::Ptr feats_undistort;
extern PointCloudXYZI::Ptr init_feats_world;
extern bool init_map;

namespace {

using PointVector = IVoxType::PointVector;
using KeyType = IVoxType::KeyType;

PointType make_pt(float x, float y, float z, float intensity = 0.0f) {
    PointType p{};
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = intensity;
    return p;
}

class NoopOutput : public MappingOutput {
   public:
    void odometry(const nav_msgs::Odometry&) override {}
    void path(const nav_msgs::Path&) override {}
    void cloud_registered(const sensor_msgs::PointCloud2&) override {}
    void cloud_registered_body(const sensor_msgs::PointCloud2&) override {}
    void laser_map(const sensor_msgs::PointCloud2&) override {}
};

// RAII guard so global state is restored even if ASSERT_* exits early.
struct ScopedGlobals {
    std::shared_ptr<IVoxType> map;
    PointCloudXYZI undist;
    PointCloudXYZI world;
    PointCloudXYZI::Ptr init_feats;
    std::vector<PointVector> near;
    bool init_map_val;
    int init_size;
    double filter;
    state_output state;
    M3D r_li;
    V3D t_li;
    bool ext_en;
    bool use_imu;

    ScopedGlobals()
        : map(ivox_),
          undist(*feats_undistort),
          world(*feats_down_world),
          init_feats(init_feats_world),
          near(Nearest_Points),
          init_map_val(init_map),
          init_size(init_map_size),
          filter(filter_size_map_min),
          state(kf_output.x_),
          r_li(Lidar_R_wrt_IMU),
          t_li(Lidar_T_wrt_IMU),
          ext_en(extrinsic_est_en),
          use_imu(use_imu_as_input) {}

    ~ScopedGlobals() {
        ivox_ = map;
        *feats_undistort = undist;
        *feats_down_world = world;
        init_feats_world = init_feats;
        Nearest_Points = near;
        init_map = init_map_val;
        init_map_size = init_size;
        filter_size_map_min = filter;
        kf_output.x_ = state;
        Lidar_R_wrt_IMU = r_li;
        Lidar_T_wrt_IMU = t_li;
        extrinsic_est_en = ext_en;
        use_imu_as_input = use_imu;
    }
};

std::vector<KeyType> nearby_offsets(IVoxType::NearbyType nt) {
    std::vector<KeyType> out = {KeyType(0, 0, 0)};
    if (nt == IVoxType::NearbyType::CENTER) return out;
    const std::vector<KeyType> n6 = {
        KeyType(-1, 0, 0), KeyType(1, 0, 0), KeyType(0, 1, 0),
        KeyType(0, -1, 0), KeyType(0, 0, -1), KeyType(0, 0, 1),
    };
    out.insert(out.end(), n6.begin(), n6.end());
    if (nt == IVoxType::NearbyType::NEARBY6) return out;
    const std::vector<KeyType> n18 = {
        KeyType(1, 1, 0),  KeyType(-1, 1, 0), KeyType(1, -1, 0), KeyType(-1, -1, 0),
        KeyType(1, 0, 1),  KeyType(-1, 0, 1), KeyType(1, 0, -1), KeyType(-1, 0, -1),
        KeyType(0, 1, 1),  KeyType(0, -1, 1), KeyType(0, 1, -1), KeyType(0, -1, -1),
    };
    out.insert(out.end(), n18.begin(), n18.end());
    if (nt == IVoxType::NearbyType::NEARBY18) return out;
    const std::vector<KeyType> n26 = {
        KeyType(1, 1, 1),  KeyType(-1, 1, 1), KeyType(1, -1, 1),  KeyType(1, 1, -1),
        KeyType(-1, -1, 1), KeyType(-1, 1, -1), KeyType(1, -1, -1), KeyType(-1, -1, -1),
    };
    out.insert(out.end(), n26.begin(), n26.end());
    return out;
}

TEST(IVoxL1, Pos2GridFloorAndNegativeCoordinates) {
    IVoxType::Options opt;
    opt.resolution_ = 2.0f;
    opt.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    opt.capacity_ = 100;
    IVoxType ivox(opt);

    EXPECT_EQ(ivox.Pos2Grid(Eigen::Vector3f(0.0f, 0.0f, 0.0f)), KeyType(0, 0, 0));
    EXPECT_EQ(ivox.Pos2Grid(Eigen::Vector3f(1.999f, -0.001f, -2.0f)), KeyType(0, -1, -1));
    EXPECT_EQ(ivox.Pos2Grid(Eigen::Vector3f(-2.001f, 2.0f, 4.0f)), KeyType(-2, 1, 2));

    IVoxType::Options opt3;
    opt3.resolution_ = 0.3f;
    IVoxType ivox3(opt3);
    const float inv3 = static_cast<float>(1.0 / static_cast<double>(0.3f));
    for (float v : {-1.5f, -0.3f, -0.0001f, 0.0f, 0.3f, 0.9f, 3.0f}) {
        const KeyType got = ivox3.Pos2Grid(Eigen::Vector3f(v, v, v));
        const int expected = static_cast<int>(std::floor(v * inv3));
        EXPECT_EQ(got, KeyType(expected, expected, expected));
    }
}

TEST(IVoxL1, AddPointsLruReaccessAndCapacityBoundary) {
    IVoxType::Options opt;
    opt.resolution_ = 1.0f;
    opt.capacity_ = 3;
    IVoxType ivox(opt);

    std::vector<std::pair<KeyType, uint32_t>> evicted;
    PointVector batch1 = {
        make_pt(0.5f, 0.5f, 0.5f),
        make_pt(1.5f, 0.5f, 0.5f),
    };
    ivox.AddPoints(batch1, &evicted);
    EXPECT_TRUE(evicted.empty());
    EXPECT_EQ(ivox.NumValidGrids(), 2u);
    EXPECT_EQ(ivox.next_pid(), 2u);

    // Re-access (0,0,0) moves it to MRU front -> (1,0,0) is evicted when (2,0,0) is added.
    PointVector batch2 = {
        make_pt(0.6f, 0.5f, 0.5f),
        make_pt(2.5f, 0.5f, 0.5f),
    };
    ivox.AddPoints(batch2, &evicted);
    ASSERT_EQ(evicted.size(), 1u);
    EXPECT_EQ(evicted[0].first, KeyType(1, 0, 0));
    EXPECT_EQ(evicted[0].second, 1u);
    EXPECT_EQ(ivox.NumValidGrids(), 2u);
    EXPECT_EQ(ivox.next_pid(), 4u);

    std::vector<KeyType> lru_keys;
    std::vector<std::vector<uint32_t>> lru_pids;
    ivox.visit_cells_lru([&](const KeyType& k, const IVoxType::NodeType& n) {
        lru_keys.push_back(k);
        lru_pids.push_back(n.pids());
    });
    ASSERT_EQ(lru_keys.size(), 2u);
    EXPECT_EQ(lru_keys[0], KeyType(2, 0, 0));
    EXPECT_EQ(lru_pids[0], std::vector<uint32_t>({3u}));
    EXPECT_EQ(lru_keys[1], KeyType(0, 0, 0));
    EXPECT_EQ(lru_pids[1], (std::vector<uint32_t>{0u, 2u}));

    // capacity = 1 immediately evicts each newly created cell.
    IVoxType::Options opt1;
    opt1.resolution_ = 1.0f;
    opt1.capacity_ = 1;
    IVoxType ivox1(opt1);
    evicted.clear();
    ivox1.AddPoints({make_pt(0.1f, 0.1f, 0.1f), make_pt(0.2f, 0.1f, 0.1f)}, &evicted);
    ASSERT_EQ(evicted.size(), 2u);
    EXPECT_EQ(ivox1.NumValidGrids(), 0u);
    EXPECT_EQ(ivox1.next_pid(), 2u);
}

TEST(IVoxL1, HashMapDependsOnLruOrderAndPids) {
    IVoxType::Options opt;
    opt.resolution_ = 1.0f;
    opt.capacity_ = 10;

    IVoxType a(opt), b(opt);
    a.AddPoints({make_pt(0.1f, 0.0f, 0.0f), make_pt(1.1f, 0.0f, 0.0f)});
    b.AddPoints({make_pt(1.1f, 0.0f, 0.0f), make_pt(0.1f, 0.0f, 0.0f)});
    EXPECT_NE(trace::hash_map(a), trace::hash_map(b));

    IVoxType c(opt);
    c.AddPoints({make_pt(0.1f, 0.0f, 0.0f), make_pt(1.1f, 0.0f, 0.0f)});
    EXPECT_EQ(trace::hash_map(a), trace::hash_map(c));

    const uint64_t h_before = trace::hash_map(a);
    a.AddPoints({make_pt(0.2f, 0.0f, 0.0f)});
    EXPECT_NE(trace::hash_map(a), h_before);
}

TEST(IVoxL1, GetClosestPointMatchesBruteForceAllNearbyTypes) {
    std::mt19937 rng(20261229u);
    std::uniform_real_distribution<float> dist(-3.5f, 3.5f);

    for (auto nt : {IVoxType::NearbyType::CENTER, IVoxType::NearbyType::NEARBY6,
                    IVoxType::NearbyType::NEARBY18, IVoxType::NearbyType::NEARBY26}) {
        IVoxType::Options opt;
        opt.resolution_ = 1.0f;
        opt.nearby_type_ = nt;
        opt.capacity_ = 10000;
        IVoxType ivox(opt);

        PointVector pts;
        for (int i = 0; i < 120; ++i) {
            pts.push_back(make_pt(dist(rng), dist(rng), dist(rng), static_cast<float>(i)));
        }
        pts.push_back(make_pt(0.5f, 0.0f, 0.0f, 900.0f));
        pts.push_back(make_pt(-0.5f, 0.0f, 0.0f, 901.0f));
        pts.push_back(make_pt(0.0f, 0.5f, 0.0f, 902.0f));
        pts.push_back(make_pt(0.0f, -0.5f, 0.0f, 903.0f));
        pts.push_back(make_pt(0.0f, 0.0f, 0.5f, 904.0f));
        pts.push_back(make_pt(0.0f, 0.0f, -0.5f, 905.0f));
        ivox.AddPoints(pts);

        const auto offsets = nearby_offsets(nt);
        const double max_range = 2.0;
        const double max_range2 = max_range * max_range;

        for (int qi = 0; qi < 30; ++qi) {
            const PointType q = (qi == 0) ? make_pt(0.0f, 0.0f, 0.0f)
                                          : make_pt(dist(rng), dist(rng), dist(rng));
            const KeyType qkey = ivox.Pos2Grid(Eigen::Vector3f(q.x, q.y, q.z));

            struct Cand {
                double d;
                uint32_t pid;
                PointType pt;
            };
            std::vector<Cand> ref;
            double ref_outside = std::numeric_limits<double>::infinity();
            for (uint32_t pid = 0; pid < pts.size(); ++pid) {
                const KeyType pkey = ivox.Pos2Grid(Eigen::Vector3f(pts[pid].x, pts[pid].y, pts[pid].z));
                bool in_nb = false;
                for (const auto& off : offsets) {
                    if (pkey == qkey + off) {
                        in_nb = true;
                        break;
                    }
                }
                if (!in_nb) continue;
                // Eigen 3.3.7 V0 Vector3f::squaredNorm() is right-associative: dx^2 + (dy^2 + dz^2)
                const float dx = pts[pid].x - q.x;
                const float dy = pts[pid].y - q.y;
                const float dz = pts[pid].z - q.z;
                const double d = static_cast<double>(dx * dx + (dy * dy + dz * dz));
                if (d < max_range2) {
                    ref.push_back({d, pid, pts[pid]});
                } else if (d >= max_range2 && d < ref_outside) {
                    ref_outside = d;
                }
            }
            std::sort(ref.begin(), ref.end(), [](const Cand& a, const Cand& b) {
                return a.d < b.d || (a.d == b.d && a.pid < b.pid);
            });

            PointVector out = {make_pt(999.0f, 999.0f, 999.0f)};
            IVoxType::DistPoint next;
            std::vector<uint32_t> pids;
            std::vector<double> dists;
            double outside_min = -1.0;
            const bool found = ivox.GetClosestPoint(q, out, 5, max_range, &next, &pids, &dists, &outside_min);

            EXPECT_EQ(found, !ref.empty());
            const size_t expected_k = std::min<size_t>(ref.size(), 5u);
            ASSERT_EQ(out.size(), expected_k);
            ASSERT_EQ(pids.size(), expected_k);
            ASSERT_EQ(dists.size(), expected_k);
            for (size_t i = 0; i < expected_k; ++i) {
                EXPECT_EQ(pids[i], ref[i].pid);
                EXPECT_DOUBLE_EQ(dists[i], ref[i].d);
                EXPECT_FLOAT_EQ(out[i].x, ref[i].pt.x);
                EXPECT_FLOAT_EQ(out[i].y, ref[i].pt.y);
                EXPECT_FLOAT_EQ(out[i].z, ref[i].pt.z);
                EXPECT_FLOAT_EQ(out[i].intensity, ref[i].pt.intensity);
            }
            if (ref.size() > 5u) {
                ASSERT_NE(next.node, nullptr);
                EXPECT_EQ(next.pid, ref[5].pid);
                EXPECT_DOUBLE_EQ(next.dist, ref[5].d);
            } else {
                EXPECT_EQ(next.node, nullptr);
            }
            if (std::isinf(ref_outside)) {
                EXPECT_TRUE(std::isinf(outside_min));
            } else {
                EXPECT_DOUBLE_EQ(outside_min, ref_outside);
            }
        }
    }
}

TEST(IVoxL1, GetClosestPointMaxRangeStrictLessBoundary) {
    IVoxType::Options opt;
    opt.resolution_ = 2.0f;
    opt.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    IVoxType ivox(opt);

    ivox.AddPoints({
        make_pt(2.0f, 0.0f, 0.0f),
        make_pt(3.0f, 0.0f, 0.0f),
    });
    PointVector out = {make_pt(1.0f, 2.0f, 3.0f)};
    IVoxType::DistPoint next;
    std::vector<uint32_t> pids;
    std::vector<double> dists;
    double outside_min = 0.0;
    const bool found = ivox.GetClosestPoint(make_pt(0.0f, 0.0f, 0.0f), out, 5, 2.0, &next, &pids, &dists, &outside_min);
    EXPECT_FALSE(found);
    EXPECT_TRUE(out.empty());
    EXPECT_TRUE(pids.empty());
    EXPECT_EQ(next.node, nullptr);
    EXPECT_DOUBLE_EQ(outside_min, 4.0);
}

TEST(IVoxL1, PointBodyToWorldRigidTransformAndIntensity) {
    ScopedGlobals guard;
    extrinsic_est_en = false;
    use_imu_as_input = false;
    Eigen::Matrix3d rz;
    rz << 0, -1, 0,
          1,  0, 0,
          0,  0, 1;
    Eigen::Matrix3d rx;
    rx << 1, 0,  0,
          0, 0, -1,
          0, 1,  0;
    kf_output.x_.rot = rz;
    kf_output.x_.pos = V3D(10.0, -20.0, 30.0);
    Lidar_R_wrt_IMU = rx;
    Lidar_T_wrt_IMU = V3D(0.1, 0.2, 0.3);

    const PointType pi = make_pt(1.0f, 2.0f, 3.0f, 42.5f);
    PointType po{};
    po.curvature = 123.0f;
    pointBodyToWorld(&pi, &po);

    EXPECT_FLOAT_EQ(po.x, static_cast<float>(12.8));
    EXPECT_FLOAT_EQ(po.y, static_cast<float>(-18.9));
    EXPECT_FLOAT_EQ(po.z, static_cast<float>(32.3));
    EXPECT_FLOAT_EQ(po.intensity, 42.5f);
    EXPECT_FLOAT_EQ(po.curvature, 123.0f);
}

TEST(IVoxL1, S3cInitMapAccumulatesAcrossFramesThenBuildsAndResets) {
    ScopedGlobals guard;
    extrinsic_est_en = false;
    use_imu_as_input = false;
    kf_output.x_.rot = M3D::Identity();
    kf_output.x_.pos = V3D(1.0, 2.0, 3.0);
    Lidar_R_wrt_IMU = M3D::Identity();
    Lidar_T_wrt_IMU = V3D::Zero();
    IVoxType::Options opt;
    opt.resolution_ = 2.0f;
    opt.capacity_ = 100;
    ivox_ = std::make_shared<IVoxType>(opt);
    init_feats_world.reset(new PointCloudXYZI());
    init_map = false;
    init_map_size = 5;

    NoopOutput out;
    trace::EvictedCells evicted;

    feats_undistort->points = {make_pt(0, 0, 0, 1), make_pt(1, 0, 0, 2), make_pt(2, 0, 0, 3)};
    init_map_frame(out, &evicted);
    EXPECT_FALSE(init_map);
    EXPECT_EQ(init_feats_world->size(), 3u);
    EXPECT_EQ(ivox_->next_pid(), 0u);
    EXPECT_TRUE(evicted.empty());
    ASSERT_EQ(feats_down_world->size(), 3u);
    EXPECT_FLOAT_EQ(feats_down_world->points[0].x, 1.0f);
    EXPECT_FLOAT_EQ(feats_down_world->points[0].y, 2.0f);
    EXPECT_FLOAT_EQ(feats_down_world->points[0].z, 3.0f);

    feats_undistort->points = {make_pt(3, 0, 0, 4), make_pt(4, 0, 0, 5)};
    init_map_frame(out, &evicted);
    EXPECT_TRUE(init_map);
    EXPECT_EQ(init_feats_world->size(), 0u);
    EXPECT_EQ(ivox_->next_pid(), 5u);
    EXPECT_TRUE(evicted.empty());
}

TEST(IVoxL1, S8MapIncrementalFloatDivisionAndStrictHalfBoundary) {
    ScopedGlobals guard;
    IVoxType::Options opt;
    opt.resolution_ = 2.0f;
    opt.capacity_ = 100;

    // Part 1: exact |dis| == 0.5 * filter (filter = 1.0, exact in binary) must insert (< is strict)
    ivox_ = std::make_shared<IVoxType>(opt);
    filter_size_map_min = 1.0;
    feats_down_world->points = {
        make_pt(0.25f, 0.25f, 0.25f),  // center (0.5,0.5,0.5), near (0.0,0.5,0.5) -> |dx| == 0.5 -> insert
        make_pt(1.25f, 0.25f, 0.25f),  // center (1.5,0.5,0.5), near (1.001,0.5,0.5) -> |dx| < 0.5 -> suppress
        make_pt(2.25f, 0.25f, 0.25f),  // empty near -> insert
    };
    Nearest_Points = {
        {make_pt(0.0f, 0.5f, 0.5f)},
        {make_pt(1.001f, 0.5f, 0.5f)},
        {},
    };
    std::vector<uint32_t> inserted;
    trace::EvictedCells evicted;
    MapIncremental(&inserted, &evicted);
    EXPECT_EQ(inserted, (std::vector<uint32_t>{0u, 2u}));
    EXPECT_EQ(ivox_->next_pid(), 2u);

    // Part 2: separate f32 real division from both f32 reciprocal multiplication and f64 division.
    // For filter = 0.3, v = 4.5f:
    //   f32 div: floor(4.5f / 0.3f) = 14 -> center_x = 14.5f * 0.3f = 4.35000038f
    //   f32 mul: floor(4.5f * (1.0f / 0.3f)) = 15 -> center_x = 15.5f * 0.3f = 4.65000010f
    //   f64 div: floor(4.5 / 0.3) = 15 -> center_x = 4.65
    // Near at (4.35f, 0.15f, 0.15f) is suppressed iff f32 real division is used.
    ivox_ = std::make_shared<IVoxType>(opt);
    filter_size_map_min = 0.3;
    feats_down_world->points = {
        make_pt(4.5f, 0.0f, 0.0f),
        make_pt(-0.1f, -0.1f, -0.1f),
    };
    Nearest_Points = {
        {make_pt(4.35f, 0.15f, 0.15f)},
        {make_pt(0.1f, -0.15f, -0.15f)},
    };
    inserted.clear();
    evicted.clear();
    MapIncremental(&inserted, &evicted);
    EXPECT_EQ(inserted, (std::vector<uint32_t>{1u}));
    EXPECT_EQ(ivox_->next_pid(), 1u);
    EXPECT_TRUE(evicted.empty());
}

}  // namespace
