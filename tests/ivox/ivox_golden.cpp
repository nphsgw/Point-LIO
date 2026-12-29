// L2 component golden generator and self-checker for the iVox scope.
// Format: PLIVXG01 v1 (little-endian), 5 component files.
// Usage: ivox_golden write|check <dir>
// Production generator has no fault-injection hooks; injection builds patch a copy via prepare_ivox_injections.py.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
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

struct Buf {
    std::vector<uint8_t> data;
    void u8(uint8_t v) { data.push_back(v); }
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i) u8(static_cast<uint8_t>(v >> (i * 8)));
    }
    void i32(int32_t v) { u32(static_cast<uint32_t>(v)); }
    void u64(uint64_t v) {
        for (int i = 0; i < 8; ++i) u8(static_cast<uint8_t>(v >> (i * 8)));
    }
    void f32(float v) {
        uint32_t bits = 0;
        std::memcpy(&bits, &v, 4);
        u32(bits);
    }
    void f64(double v) {
        uint64_t bits = 0;
        std::memcpy(&bits, &v, 8);
        u64(bits);
    }
    void pt4(const PointType& p) {
        f32(p.x);
        f32(p.y);
        f32(p.z);
        f32(p.intensity);
    }
    void mat3(const M3D& m) {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) f64(m(r, c));
    }
    void vec3(const V3D& v) {
        f64(v[0]);
        f64(v[1]);
        f64(v[2]);
    }
    void bytes(const std::vector<uint8_t>& b) { data.insert(data.end(), b.begin(), b.end()); }
};

struct Record {
    std::vector<uint8_t> in;
    std::vector<uint8_t> out;
};

struct ComponentFile {
    uint32_t id;
    std::string name;
    std::vector<Record> records;
};

std::vector<uint8_t> serialize_component(const ComponentFile& cf) {
    Buf b;
    const char magic[8] = {'P', 'L', 'I', 'V', 'X', 'G', '0', '1'};
    for (char c : magic) b.u8(static_cast<uint8_t>(c));
    b.u32(1u);
    b.u32(cf.id);
    b.u32(static_cast<uint32_t>(cf.records.size()));
    for (const auto& rec : cf.records) {
        b.u32(static_cast<uint32_t>(rec.in.size()));
        b.bytes(rec.in);
        b.u32(static_cast<uint32_t>(rec.out.size()));
        b.bytes(rec.out);
    }
    return b.data;
}

PointType make_pt(float x, float y, float z, float intensity = 0.0f) {
    PointType p{};
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = intensity;
    return p;
}

uint8_t nearby_code(IVoxType::NearbyType nt) {
    switch (nt) {
        case IVoxType::NearbyType::CENTER: return 0;
        case IVoxType::NearbyType::NEARBY6: return 6;
        case IVoxType::NearbyType::NEARBY18: return 18;
        case IVoxType::NearbyType::NEARBY26: return 26;
    }
    return 6;
}

class NoopOutput : public MappingOutput {
   public:
    void odometry(const nav_msgs::Odometry&) override {}
    void path(const nav_msgs::Path&) override {}
    void cloud_registered(const sensor_msgs::PointCloud2&) override {}
    void cloud_registered_body(const sensor_msgs::PointCloud2&) override {}
    void laser_map(const sensor_msgs::PointCloud2&) override {}
};

M3D rot_axis_angle(const V3D& axis, double angle) {
    V3D u = axis.normalized();
    Eigen::AngleAxisd aa(angle, u);
    return aa.toRotationMatrix();
}

// Component 1: ivox_add_lru (33 records)
ComponentFile gen_ivox_add_lru() {
    ComponentFile cf{1u, "ivox_add_lru", {}};
    std::mt19937 rng(1001u);
    std::uniform_real_distribution<float> u(-8.0f, 8.0f);

    const std::vector<float> resolutions = {2.0f, 1.0f, 0.5f, 0.2f};
    const std::vector<uint32_t> capacities = {1u, 2u, 3u, 4u, 6u, 8u, 16u, 100u};

    for (size_t idx = 0; idx < 33; ++idx) {
        const float res = resolutions[idx % resolutions.size()];
        const uint32_t cap = capacities[idx % capacities.size()];
        const IVoxType::NearbyType nt = IVoxType::NearbyType::NEARBY6;

        std::vector<PointVector> batches;
        if (idx == 0) {
            batches = {{}};
        } else if (idx == 1) {
            batches = {
                {make_pt(0.2f, 0.2f, 0.2f, 1.0f), make_pt(2.2f, 0.2f, 0.2f, 2.0f)},
                {make_pt(0.3f, 0.2f, 0.2f, 3.0f), make_pt(4.2f, 0.2f, 0.2f, 4.0f)},
                {make_pt(2.3f, 0.2f, 0.2f, 5.0f), make_pt(6.2f, 0.2f, 0.2f, 6.0f)},
            };
        } else if (idx == 2) {
            batches = {
                {make_pt(-0.001f, -2.0f, -2.001f, 1.0f), make_pt(0.0f, 2.0f, -1.999f, 2.0f),
                 make_pt(-0.5f, -2.5f, -3.5f, 3.0f), make_pt(-0.001f, -2.0f, -2.001f, 4.0f)},
                {make_pt(4.5f, 0.5f, 0.5f, 5.0f), make_pt(-6.5f, 0.5f, 0.5f, 6.0f)},
            };
        } else if (idx == 32) {
            // Deterministic resolution = 0.3f boundaries:
            //   4.5f separates pt * float(1.0/double(0.3f)) from f32 pt / 0.3f and f64 div (15 vs 14 vs 14).
            //   1.5f / 3.0f separate pt * inv_resolution_ from f64 double(pt) / double(0.3f) (5 vs 4, 10 vs 9).
            batches = {
                {make_pt(-1.5f, 1.5f, -1.5f, 1.0f), make_pt(-0.9f, 0.9f, -0.9f, 2.0f),
                 make_pt(-0.3f, 0.3f, -0.3f, 3.0f), make_pt(0.3f, -0.3f, 0.3f, 4.0f)},
                {make_pt(0.9f, -0.9f, 0.9f, 5.0f), make_pt(1.5f, -1.5f, 1.5f, 6.0f),
                 make_pt(4.5f, -4.5f, 4.5f, 7.0f), make_pt(3.0f, -3.0f, 3.0f, 8.0f)},
            };
        } else {
            const size_t n_batches = 2 + (idx % 4);
            for (size_t bi = 0; bi < n_batches; ++bi) {
                PointVector batch;
                const size_t n_pts = 3 + ((idx + bi * 3) % 10);
                for (size_t pi = 0; pi < n_pts; ++pi) {
                    if (pi % 3 == 0) {
                        batch.push_back(make_pt(0.1f * res, 0.1f * res, 0.1f * res, static_cast<float>(pi)));
                    } else {
                        batch.push_back(make_pt(u(rng), u(rng), u(rng), static_cast<float>(pi * 0.5f)));
                    }
                }
                batches.push_back(std::move(batch));
            }
        }

        const uint32_t eff_cap = (idx == 1) ? 3u : ((idx == 32) ? 100u : cap);
        const float eff_res = (idx == 1) ? 2.0f : ((idx == 32) ? 0.3f : res);

        Buf in;
        in.f32(eff_res);
        in.u8(nearby_code(nt));
        in.u32(eff_cap);
        in.u32(static_cast<uint32_t>(batches.size()));
        for (const auto& batch : batches) {
            in.u32(static_cast<uint32_t>(batch.size()));
            for (const auto& p : batch) in.pt4(p);
        }

        IVoxType::Options opt;
        opt.resolution_ = eff_res;
        opt.nearby_type_ = nt;
        opt.capacity_ = eff_cap;
        IVoxType ivox(opt);

        std::vector<trace::EvictedCells> all_evicted;
        for (const auto& batch : batches) {
            trace::EvictedCells ev;
            ivox.AddPoints(batch, &ev);
            all_evicted.push_back(std::move(ev));
        }
        uint32_t num_points = 0;
        ivox.visit_cells_lru([&](const KeyType&, const IVoxType::NodeType& n) {
            num_points += static_cast<uint32_t>(n.Size());
        });
        uint32_t next_pid = ivox.next_pid();
        /* IVOX_PERTURB_ADD_LRU */

        Buf out;
        out.u32(next_pid);
        out.u32(static_cast<uint32_t>(ivox.NumValidGrids()));
        out.u32(num_points);
        out.u64(trace::hash_map(ivox));
        out.u32(static_cast<uint32_t>(all_evicted.size()));
        for (const auto& ev : all_evicted) {
            out.u32(static_cast<uint32_t>(ev.size()));
            for (const auto& c : ev) {
                out.i32(c.first[0]);
                out.i32(c.first[1]);
                out.i32(c.first[2]);
                out.u32(c.second);
            }
        }
        cf.records.push_back({std::move(in.data), std::move(out.data)});
    }
    return cf;
}

// Component 2: ivox_knn (36 records)
// Capacity is large (10000) so knn tests stay orthogonal to LRU capacity eviction injections.
ComponentFile gen_ivox_knn() {
    ComponentFile cf{2u, "ivox_knn", {}};
    std::mt19937 rng(2002u);
    std::uniform_real_distribution<float> u(-4.0f, 4.0f);

    const std::vector<IVoxType::NearbyType> nts = {
        IVoxType::NearbyType::CENTER,
        IVoxType::NearbyType::NEARBY6,
        IVoxType::NearbyType::NEARBY18,
        IVoxType::NearbyType::NEARBY26,
    };

    for (size_t idx = 0; idx < 36; ++idx) {
        const IVoxType::NearbyType nt = nts[idx % nts.size()];
        // Use res=2.0f for idx==1,2 so explicit boundary points fall inside adjacent nearby cells.
        const float res = (idx == 1 || idx == 2) ? 2.0f : ((idx % 3 == 0) ? 2.0f : ((idx % 3 == 1) ? 1.0f : 0.5f));
        const uint32_t cap = 10000u;

        PointVector pts;
        struct Query {
            float x, y, z;
            uint32_t max_num;
            double max_range;
        };
        std::vector<Query> queries;

        if (idx == 0) {
            queries = {{0.0f, 0.0f, 0.0f, 5u, 5.0}, {1.0f, 2.0f, 3.0f, 5u, 5.0}};
        } else if (idx == 1) {
            pts = {
                make_pt(1.0f, 0.0f, 0.0f, 1.0f),  make_pt(-1.0f, 0.0f, 0.0f, 2.0f),
                make_pt(0.0f, 1.0f, 0.0f, 3.0f),  make_pt(0.0f, -1.0f, 0.0f, 4.0f),
                make_pt(0.0f, 0.0f, 1.0f, 5.0f),  make_pt(0.0f, 0.0f, -1.0f, 6.0f),
                make_pt(2.0f, 0.0f, 0.0f, 7.0f),  make_pt(2.5f, 0.0f, 0.0f, 8.0f),
            };
            queries = {
                {0.0f, 0.0f, 0.0f, 5u, 2.0},
                {0.0f, 0.0f, 0.0f, 5u, 1.0},
                {50.0f, 50.0f, 50.0f, 5u, 5.0},
            };
        } else if (idx == 2) {
            for (int k = 0; k < 8; ++k) {
                pts.push_back(make_pt(0.05f * static_cast<float>(k + 1), 0.0f, 0.0f, static_cast<float>(k)));
            }
            pts.push_back(make_pt(1.8f, 0.0f, 0.0f, 99.0f));
            queries = {{0.0f, 0.0f, 0.0f, 5u, 5.0}};
        } else {
            const size_t n_pts = 20 + (idx % 30);
            for (size_t i = 0; i < n_pts; ++i) {
                pts.push_back(make_pt(u(rng), u(rng), u(rng), static_cast<float>(i)));
            }
            if (idx % 4 == 0) {
                pts.push_back(make_pt(0.25f, 0.0f, 0.0f, 100.0f));
                pts.push_back(make_pt(-0.25f, 0.0f, 0.0f, 101.0f));
                pts.push_back(make_pt(0.0f, 0.25f, 0.0f, 102.0f));
                pts.push_back(make_pt(0.0f, -0.25f, 0.0f, 103.0f));
                pts.push_back(make_pt(0.0f, 0.0f, 0.25f, 104.0f));
                pts.push_back(make_pt(0.0f, 0.0f, -0.25f, 105.0f));
            }
            const size_t n_q = 4 + (idx % 5);
            for (size_t qi = 0; qi < n_q; ++qi) {
                if (qi == 0 && idx % 4 == 0) {
                    queries.push_back({0.0f, 0.0f, 0.0f, 5u, 5.0});
                } else if (qi == 1 && idx % 5 == 0) {
                    queries.push_back({100.0f, 100.0f, 100.0f, 5u, 5.0});
                } else {
                    const double mr = (qi % 2 == 0) ? 5.0 : 1.5;
                    queries.push_back({u(rng), u(rng), u(rng), 5u, mr});
                }
            }
        }

        Buf in;
        in.f32(res);
        in.u8(nearby_code(nt));
        in.u32(cap);
        in.u32(static_cast<uint32_t>(pts.size()));
        for (const auto& p : pts) in.pt4(p);
        in.u32(static_cast<uint32_t>(queries.size()));
        for (const auto& q : queries) {
            in.f32(q.x);
            in.f32(q.y);
            in.f32(q.z);
            in.u32(q.max_num);
            in.f64(q.max_range);
        }

        IVoxType::Options opt;
        opt.resolution_ = res;
        opt.nearby_type_ = nt;
        opt.capacity_ = cap;
        IVoxType ivox(opt);
        ivox.AddPoints(pts);

        Buf out;
        out.u32(static_cast<uint32_t>(queries.size()));
        for (const auto& q : queries) {
            PointVector near_pts = {make_pt(999.0f, -999.0f, 42.0f, 7.0f)};
            IVoxType::DistPoint next;
            std::vector<uint32_t> pids;
            std::vector<double> dists;
            double outside_min = 0.0;
            const bool found = ivox.GetClosestPoint(make_pt(q.x, q.y, q.z), near_pts, static_cast<int>(q.max_num),
                                                    q.max_range, &next, &pids, &dists, &outside_min);
            /* IVOX_PERTURB_KNN */
            out.u8(found ? 1u : 0u);
            out.u32(static_cast<uint32_t>(near_pts.size()));
            for (size_t i = 0; i < near_pts.size(); ++i) {
                out.pt4(near_pts[i]);
                out.u32(i < pids.size() ? pids[i] : 0xffffffffu);
                out.f64(i < dists.size() ? dists[i] : 0.0);
            }
            const bool has_next = (next.node != nullptr);
            out.u8(has_next ? 1u : 0u);
            out.u32(has_next ? next.pid : 0u);
            out.f64(has_next ? next.dist : 0.0);
            const bool has_outside = (outside_min != std::numeric_limits<double>::infinity());
            out.u8(has_outside ? 1u : 0u);
            out.f64(has_outside ? outside_min : 0.0);
        }
        cf.records.push_back({std::move(in.data), std::move(out.data)});
    }
    return cf;
}

// Component 3: point_body_to_world (32 records)
ComponentFile gen_point_body_to_world() {
    ComponentFile cf{3u, "point_body_to_world", {}};
    std::mt19937 rng(3003u);
    std::uniform_real_distribution<double> u_ang(-3.141592653589793, 3.141592653589793);
    std::uniform_real_distribution<double> u_pos(-500.0, 500.0);
    std::uniform_real_distribution<float> u_pt(-30.0f, 30.0f);

    const auto saved_state = kf_output.x_;
    const auto saved_r = Lidar_R_wrt_IMU;
    const auto saved_t = Lidar_T_wrt_IMU;
    const bool saved_ext = extrinsic_est_en;
    const bool saved_use_imu = use_imu_as_input;
    extrinsic_est_en = false;
    use_imu_as_input = false;

    for (size_t idx = 0; idx < 32; ++idx) {
        M3D rot = M3D::Identity();
        V3D pos = V3D::Zero();
        M3D lidar_r = M3D::Identity();
        V3D lidar_t = V3D::Zero();
        PointVector pts;

        if (idx == 0) {
            // Empty cloud
        } else if (idx == 1) {
            rot = rot_axis_angle(V3D(1.0, 2.0, 3.0), 1.23456789);
            pos = V3D(1234.56789, -987.65432, 456.78901);
            lidar_r = M3D::Identity();
            lidar_t = V3D(0.04165, 0.02326, -0.0284);
            for (int i = 0; i < 16; ++i) {
                pts.push_back(make_pt(u_pt(rng), u_pt(rng), u_pt(rng), static_cast<float>(i)));
            }
        } else {
            rot = rot_axis_angle(V3D(u_pos(rng) + 1.0, u_pos(rng) - 2.0, u_pos(rng) + 3.0), u_ang(rng));
            pos = V3D(u_pos(rng), u_pos(rng), u_pos(rng));
            if (idx % 2 == 0) {
                lidar_r = M3D::Identity();
                lidar_t = V3D(0.04165, 0.02326, -0.0284);
            } else {
                lidar_r = rot_axis_angle(V3D(0.3, -0.7, 0.5), u_ang(rng));
                lidar_t = V3D(0.12, -0.34, 0.56);
            }
            const size_t n_pts = 4 + (idx % 12);
            for (size_t i = 0; i < n_pts; ++i) {
                pts.push_back(make_pt(u_pt(rng), u_pt(rng), u_pt(rng), static_cast<float>(i * 1.25f)));
            }
        }

        Buf in;
        in.mat3(rot);
        in.vec3(pos);
        in.mat3(lidar_r);
        in.vec3(lidar_t);
        in.u32(static_cast<uint32_t>(pts.size()));
        for (const auto& p : pts) in.pt4(p);

        kf_output.x_.rot = rot;
        kf_output.x_.pos = pos;
        Lidar_R_wrt_IMU = lidar_r;
        Lidar_T_wrt_IMU = lidar_t;

        PointVector world(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) {
            pointBodyToWorld(&pts[i], &world[i]);
        }
        /* IVOX_PERTURB_PBTW */

        Buf out;
        out.u32(static_cast<uint32_t>(world.size()));
        for (const auto& p : world) out.pt4(p);
        cf.records.push_back({std::move(in.data), std::move(out.data)});
    }

    kf_output.x_ = saved_state;
    Lidar_R_wrt_IMU = saved_r;
    Lidar_T_wrt_IMU = saved_t;
    extrinsic_est_en = saved_ext;
    use_imu_as_input = saved_use_imu;
    return cf;
}

// Component 4: s3c_init_map (24 records)
// Harness contract: unlike the live pipeline (which stops calling init_map_frame once init_map==true),
// every frame in a record calls init_map_frame unconditionally (resetting init_map=false after recording)
// so that post-build init_feats_world reset and repeated builds (first_pid > 0) are verified.
ComponentFile gen_s3c_init_map() {
    ComponentFile cf{4u, "s3c_init_map", {}};
    std::mt19937 rng(4004u);
    std::uniform_real_distribution<double> u_ang(-3.141592653589793, 3.141592653589793);
    std::uniform_real_distribution<float> u_pt(-20.0f, 20.0f);

    const auto saved_map = ivox_;
    const auto saved_undist = *feats_undistort;
    const auto saved_world = *feats_down_world;
    const auto saved_init_feats = init_feats_world;
    const bool saved_init_map = init_map;
    const int saved_init_size = init_map_size;
    const auto saved_state = kf_output.x_;
    const auto saved_r = Lidar_R_wrt_IMU;
    const auto saved_t = Lidar_T_wrt_IMU;
    const bool saved_ext = extrinsic_est_en;
    const bool saved_use_imu = use_imu_as_input;
    extrinsic_est_en = false;
    use_imu_as_input = false;

    NoopOutput noop;
    for (size_t idx = 0; idx < 24; ++idx) {
        const float res = (idx % 2 == 0) ? 2.0f : 1.0f;
        const IVoxType::NearbyType nt = IVoxType::NearbyType::NEARBY6;
        // Distinct-cell eviction on idx > 0 && idx % 4 == 0 so lru_gt_capacity triggers while idx == 0 covers empty frame
        const uint32_t cap = (idx > 0 && idx % 4 == 0) ? 4u : 1000u;
        const uint32_t im_size = (idx % 3 == 0) ? 10u : 6u;
        const M3D lidar_r = M3D::Identity();
        const V3D lidar_t = (idx % 2 == 0) ? V3D(0.04165, 0.02326, -0.0284) : V3D::Zero();

        struct Frame {
            M3D rot;
            V3D pos;
            PointVector pts;
        };
        std::vector<Frame> frames;
        const size_t n_frames = (idx == 0) ? 3u : (2u + (idx % 3));
        for (size_t fi = 0; fi < n_frames; ++fi) {
            Frame f;
            f.rot = rot_axis_angle(V3D(1.0 + fi, -2.0, 0.5 + idx), u_ang(rng));
            f.pos = V3D(100.0 * static_cast<double>(fi + 1), -50.0, 25.0);
            if (idx > 0 && idx % 4 == 0) {
                f.rot = M3D::Identity();
                f.pos = V3D(0.0, 0.0, 0.0);
                for (int pi = 0; pi < 4; ++pi) {
                    const float x = static_cast<float>(fi * 10 + pi * 3) + 0.25f;
                    f.pts.push_back(make_pt(x, 0.25f, 0.25f, static_cast<float>(pi)));
                }
            } else {
                const size_t n_pts = (fi == 0 && idx == 0) ? 0u : (3u + ((idx + fi) % 5));
                for (size_t pi = 0; pi < n_pts; ++pi) {
                    f.pts.push_back(make_pt(u_pt(rng), u_pt(rng), u_pt(rng), static_cast<float>(pi)));
                }
            }
            frames.push_back(std::move(f));
        }

        Buf in;
        in.f32(res);
        in.u8(nearby_code(nt));
        in.u32(cap);
        in.u32(im_size);
        in.mat3(lidar_r);
        in.vec3(lidar_t);
        in.u32(static_cast<uint32_t>(frames.size()));
        for (const auto& f : frames) {
            in.mat3(f.rot);
            in.vec3(f.pos);
            in.u32(static_cast<uint32_t>(f.pts.size()));
            for (const auto& p : f.pts) in.pt4(p);
        }

        IVoxType::Options opt;
        opt.resolution_ = res;
        opt.nearby_type_ = nt;
        opt.capacity_ = cap;
        ivox_ = std::make_shared<IVoxType>(opt);
        init_feats_world.reset(new PointCloudXYZI());
        init_map = false;
        init_map_size = static_cast<int>(im_size);
        Lidar_R_wrt_IMU = lidar_r;
        Lidar_T_wrt_IMU = lidar_t;

        Buf out;
        out.u32(static_cast<uint32_t>(frames.size()));
        for (const auto& f : frames) {
            kf_output.x_.rot = f.rot;
            kf_output.x_.pos = f.pos;
            feats_undistort->points = f.pts;
            const uint32_t first_pid = ivox_->next_pid();
            trace::EvictedCells evicted;
            init_map_frame(noop, &evicted);

            PointVector world = feats_down_world->points;
            /* IVOX_PERTURB_S3C */
            out.u32(static_cast<uint32_t>(world.size()));
            for (const auto& p : world) out.pt4(p);
            out.u8(init_map ? 1u : 0u);
            if (init_map) {
                out.u32(first_pid);
                out.u32(ivox_->next_pid() - first_pid);
                out.u32(static_cast<uint32_t>(evicted.size()));
                for (const auto& c : evicted) {
                    out.i32(c.first[0]);
                    out.i32(c.first[1]);
                    out.i32(c.first[2]);
                    out.u32(c.second);
                }
                out.u64(trace::hash_map(*ivox_));
                init_map = false;
            } else {
                out.u32(0u);
                out.u32(0u);
                out.u32(0u);
                out.u64(0u);
            }
        }
        cf.records.push_back({std::move(in.data), std::move(out.data)});
    }

    ivox_ = saved_map;
    *feats_undistort = saved_undist;
    *feats_down_world = saved_world;
    init_feats_world = saved_init_feats;
    init_map = saved_init_map;
    init_map_size = saved_init_size;
    kf_output.x_ = saved_state;
    Lidar_R_wrt_IMU = saved_r;
    Lidar_T_wrt_IMU = saved_t;
    extrinsic_est_en = saved_ext;
    use_imu_as_input = saved_use_imu;
    return cf;
}

// Component 5: s8_map_incremental (33 records)
ComponentFile gen_s8_map_incremental() {
    ComponentFile cf{5u, "s8_map_incremental", {}};
    std::mt19937 rng(5005u);
    std::uniform_real_distribution<float> u(-10.0f, 10.0f);
    std::uniform_real_distribution<float> u_off(-0.45f, 0.45f);

    const auto saved_map = ivox_;
    const auto saved_world = *feats_down_world;
    const auto saved_near = Nearest_Points;
    const double saved_filter = filter_size_map_min;

    const std::vector<double> filters = {0.4, 0.5, 0.3, 1.0};

    for (size_t idx = 0; idx < 33; ++idx) {
        const float res = (idx % 2 == 0) ? 2.0f : 1.0f;
        const IVoxType::NearbyType nt = IVoxType::NearbyType::NEARBY6;
        const uint32_t cap = (idx == 1) ? 3u : 1000u;
        const double fsize = (idx == 0 || idx == 1 || idx == 32) ? 1.0 : ((idx == 2) ? 0.3 : filters[idx % filters.size()]);

        PointVector init_pts;
        struct S8Frame {
            PointVector world;
            std::vector<PointVector> near;
        };
        std::vector<S8Frame> frames;

        if (idx == 0) {
            // Exact 0.5 * filter_size_map_min boundary (tests < vs <= for s8_le_boundary)
            S8Frame fr;
            fr.world = {
                make_pt(0.25f, 0.25f, 0.25f, 1.0f),
                make_pt(1.25f, 0.25f, 0.25f, 2.0f),
                make_pt(2.25f, 0.25f, 0.25f, 3.0f),
                make_pt(3.25f, 0.25f, 0.25f, 4.0f),
                make_pt(4.25f, 0.25f, 0.25f, 5.0f),
                make_pt(-0.25f, -0.25f, -0.25f, 6.0f),
            };
            fr.near = {
                {},
                {make_pt(1.5f, 0.5f, 0.5f)},
                {make_pt(2.0f, 0.5f, 0.5f)},
                {make_pt(3.5f, 1.0f, 0.5f)},
                {make_pt(4.5f, 0.5f, 0.0f)},
                {make_pt(-0.5f, -0.5f, -0.5f)},
            };
            frames.push_back(std::move(fr));
        } else if (idx == 1) {
            // Small capacity=3 with distinct cells (no re-access)
            S8Frame fr;
            fr.world = {
                make_pt(0.25f, 0.25f, 0.25f),
                make_pt(2.25f, 0.25f, 0.25f),
                make_pt(4.25f, 0.25f, 0.25f),
                make_pt(6.25f, 0.25f, 0.25f),
            };
            fr.near = {{}, {}, {}, {}};
            frames.push_back(std::move(fr));
        } else if (idx == 2) {
            // Deterministic non-front cell re-access (exercises LRU splice in hash_map)
            // plus f32 real division vs f32 reciprocal mul & f64 division boundary (filter = 0.3)
            init_pts = {
                make_pt(0.1f, 0.1f, 0.1f, 0.0f),  // cell (0,0,0) -> oldest
                make_pt(4.1f, 0.1f, 0.1f, 1.0f),  // cell (2,0,0) -> front
            };
            S8Frame fr;
            fr.world = {
                make_pt(0.2f, 0.1f, 0.1f, 2.0f),   // re-hits non-front cell (0,0,0) -> moves to front
                make_pt(4.5f, 0.0f, 0.0f, 3.0f),   // suppressed iff f32 real division (differs from f32 mul & f64 div)
                make_pt(-0.1f, -0.1f, -0.1f, 4.0f),
            };
            fr.near = {
                {},
                {make_pt(4.35f, 0.15f, 0.15f)},
                {make_pt(0.1f, -0.15f, -0.15f)},
            };
            frames.push_back(std::move(fr));
        } else if (idx == 32) {
            // All points suppressed (points_to_add empty): next_pid, map, and evicted must remain unchanged.
            init_pts = {
                make_pt(0.5f, 0.5f, 0.5f, 0.0f),
            };
            S8Frame fr;
            fr.world = {
                make_pt(0.25f, 0.25f, 0.25f, 1.0f),
                make_pt(1.25f, 0.25f, 0.25f, 2.0f),
            };
            fr.near = {
                {make_pt(0.5f, 0.5f, 0.5f)},
                {make_pt(1.5f, 0.5f, 0.5f)},
            };
            frames.push_back(std::move(fr));
        } else {
            for (int k = 0; k < 4; ++k) {
                init_pts.push_back(make_pt(static_cast<float>(k) * 5.0f + 0.1f, 0.1f, 0.1f, static_cast<float>(k)));
            }
            const size_t n_frames = 1 + (idx % 3);
            for (size_t fi = 0; fi < n_frames; ++fi) {
                S8Frame fr;
                const size_t n_pts = 5 + ((idx + fi) % 8);
                for (size_t pi = 0; pi < n_pts; ++pi) {
                    const PointType pw = make_pt(u(rng), u(rng), u(rng), static_cast<float>(pi));
                    fr.world.push_back(pw);
                    PointVector nears;
                    if (pi % 4 == 0) {
                    } else {
                        const size_t nn = 1 + (pi % 5);
                        for (size_t ni = 0; ni < nn; ++ni) {
                            nears.push_back(make_pt(pw.x + u_off(rng), pw.y + u_off(rng), pw.z + u_off(rng)));
                        }
                    }
                    fr.near.push_back(std::move(nears));
                }
                frames.push_back(std::move(fr));
            }
        }

        Buf in;
        in.f32(res);
        in.u8(nearby_code(nt));
        in.u32(cap);
        in.f64(fsize);
        in.u32(static_cast<uint32_t>(init_pts.size()));
        for (const auto& p : init_pts) in.pt4(p);
        in.u32(static_cast<uint32_t>(frames.size()));
        for (const auto& fr : frames) {
            in.u32(static_cast<uint32_t>(fr.world.size()));
            for (size_t i = 0; i < fr.world.size(); ++i) {
                in.pt4(fr.world[i]);
                in.u32(static_cast<uint32_t>(fr.near[i].size()));
                for (const auto& np : fr.near[i]) in.pt4(np);
            }
        }

        IVoxType::Options opt;
        opt.resolution_ = res;
        opt.nearby_type_ = nt;
        opt.capacity_ = cap;
        ivox_ = std::make_shared<IVoxType>(opt);
        if (!init_pts.empty()) ivox_->AddPoints(init_pts);
        filter_size_map_min = fsize;

        Buf out;
        out.u32(static_cast<uint32_t>(frames.size()));
        for (const auto& fr : frames) {
            feats_down_world->points = fr.world;
            Nearest_Points = fr.near;
            const uint32_t first_pid = ivox_->next_pid();
            std::vector<uint32_t> inserted;
            trace::EvictedCells evicted;
            MapIncremental(&inserted, &evicted);
            uint32_t next_pid = ivox_->next_pid();
            /* IVOX_PERTURB_S8 */

            out.u32(static_cast<uint32_t>(inserted.size()));
            for (uint32_t ii : inserted) out.u32(ii);
            out.u32(first_pid);
            out.u32(next_pid);
            out.u32(static_cast<uint32_t>(evicted.size()));
            for (const auto& c : evicted) {
                out.i32(c.first[0]);
                out.i32(c.first[1]);
                out.i32(c.first[2]);
                out.u32(c.second);
            }
            out.u64(trace::hash_map(*ivox_));
        }
        cf.records.push_back({std::move(in.data), std::move(out.data)});
    }

    ivox_ = saved_map;
    *feats_down_world = saved_world;
    Nearest_Points = saved_near;
    filter_size_map_min = saved_filter;
    return cf;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: " << argv[0] << " write|check <dir>\n";
        return 2;
    }
    const std::string mode = argv[1];
    const std::string dir = argv[2];
    if (mode != "write" && mode != "check") {
        std::cerr << "mode must be write or check\n";
        return 2;
    }

    std::vector<ComponentFile> comps;
    comps.push_back(gen_ivox_add_lru());
    comps.push_back(gen_ivox_knn());
    comps.push_back(gen_point_body_to_world());
    comps.push_back(gen_s3c_init_map());
    comps.push_back(gen_s8_map_incremental());

    int rc = 0;
    for (const auto& cf : comps) {
        const std::vector<uint8_t> bytes = serialize_component(cf);
        const std::string path = dir + "/" + cf.name + ".bin";
        if (mode == "write") {
            std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
            if (!ofs) {
                std::cerr << "FAIL: cannot open " << path << " for write\n";
                return 2;
            }
            ofs.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            if (!ofs) {
                std::cerr << "FAIL: write failed for " << path << "\n";
                return 2;
            }
            std::cout << "WROTE " << cf.name << ".bin (" << cf.records.size() << " records, " << bytes.size()
                      << " bytes)\n";
        } else {
            std::ifstream ifs(path, std::ios::binary);
            if (!ifs) {
                std::cerr << "FAIL: cannot open " << path << " for check\n";
                return 2;
            }
            std::vector<uint8_t> disk((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
            if (disk != bytes) {
                std::cerr << "FAIL: " << cf.name << ".bin differs (disk=" << disk.size()
                          << " bytes, generated=" << bytes.size() << " bytes)\n";
                rc = 1;
            } else {
                std::cout << "OK " << cf.name << ".bin (" << cf.records.size() << " records, " << bytes.size()
                          << " bytes)\n";
            }
        }
    }
    return rc;
}
