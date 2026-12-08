"""Add J2 wiring injections to a disposable copy of the B sources."""
from pathlib import Path
import sys


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'J2 injection anchor changed: {old.strip()}')
    return source.replace(old, new)


def prepare(root):
    mapping = root / 'src/laserMapping.cpp'
    source = mapping.read_text()

    source = replace(
        source,
        '#include "trace.h"',
        '''#include "trace.h"
#include <cstdlib>
#include <cstring>

static const std::string& j2_injection_mode()
{
    static const char* requested = std::getenv("POINTLIO_J2_INJECTION");
    static const std::string mode = requested ? requested : "";
    return mode;
}''',
    )

    # 1. s2b-points: pass the previous processed frame's S2a output to S2b.
    source = replace(
        source,
        '            p_imu->Process(Measures, feats_undistort);',
        '''            p_imu->Process(Measures, feats_undistort);
            {
                static bool has_prev_s2b = false;
                static bool injected_s2b = false;
                static PointCloudXYZI prev_s2b_cloud;
                static uint64_t prev_s2b_hash = 0;
                if (init_map && !feats_undistort->empty())
                {
                    trace::Bytes cur_pl;
                    for (const auto& pt : feats_undistort->points) cur_pl.PL(pt);
                    const uint64_t cur_hash = trace::xxhash64(cur_pl.data.data(), cur_pl.data.size());
                    if (has_prev_s2b && !injected_s2b && j2_injection_mode() == "s2b-points" &&
                        (feats_undistort->size() != prev_s2b_cloud.size() || cur_hash != prev_s2b_hash))
                    {
                        *feats_undistort = prev_s2b_cloud;
                        injected_s2b = true;
                    }
                    else
                    {
                        prev_s2b_cloud = *feats_undistort;
                        prev_s2b_hash = cur_hash;
                        has_prev_s2b = true;
                    }
                }
            }''',
    )

    # Frame-level state for s9-state (last S7 output vs its preceding state).
    source = replace(
        source,
        '            if (!use_imu_as_input)\n            {     \n                bool imu_upda_cov = false;',
        '''            bool last_s7_state_changed = false;
            state_output prev_last_s7_state = kf_output.x_;
            if (!use_imu_as_input)
            {     
                bool imu_upda_cov = false;''',
    )

    # Group-level state for s4g-cov (last S6 output covariance vs its preceding covariance).
    source = replace(
        source,
        '                    group_begin(imu_upda_cov);',
        '''                    bool s6_cov_changed = false;
                    esekfom::esekf<state_output, 30, input_ikfom>::cov prev_s6_cov = kf_output.get_P();
                    group_begin(imu_upda_cov);''',
    )

    source = replace(
        source,
        '                            predict_state_to_imu();',
        '''                            predict_state_to_imu();
                            s6_cov_changed = false;''',
    )

    # 2. s6-imu: pass the previous S6 IMU angular/acceleration to S6.
    # Also capture pre-S6 covariance for s4g-cov.
    source = replace(
        source,
        '                                    double solve_imu_start = omp_get_wtime();',
        '''                                    prev_s6_cov = kf_output.get_P();
                                    const uint64_t s6_cov_before_hash = trace::hash_cov(prev_s6_cov);
                                    {
                                        static bool has_prev_s6_imu = false;
                                        static bool injected_s6_imu = false;
                                        static V3D prev_s6_angvel = V3D::Zero();
                                        static V3D prev_s6_acc = V3D::Zero();
                                        const bool s6_imu_differs = has_prev_s6_imu &&
                                            (std::memcmp(angvel_avr.data(), prev_s6_angvel.data(), 3 * sizeof(double)) != 0 ||
                                             std::memcmp(acc_avr.data(), prev_s6_acc.data(), 3 * sizeof(double)) != 0);
                                        if (!injected_s6_imu && j2_injection_mode() == "s6-imu" && s6_imu_differs)
                                        {
                                            angvel_avr = prev_s6_angvel;
                                            acc_avr = prev_s6_acc;
                                            injected_s6_imu = true;
                                        }
                                        else
                                        {
                                            prev_s6_angvel = angvel_avr;
                                            prev_s6_acc = acc_avr;
                                            has_prev_s6_imu = true;
                                        }
                                    }
                                    double solve_imu_start = omp_get_wtime();''',
    )

    source = replace(
        source,
        '                                    solve_time += omp_get_wtime() - solve_imu_start;',
        '''                                    s6_cov_changed = (trace::hash_cov(kf_output.get_P()) != s6_cov_before_hash);
                                    solve_time += omp_get_wtime() - solve_imu_start;''',
    )

    # 3. s4g-cov & 4. s7-state around predict_state_to_group().
    source = replace(
        source,
        '                    predict_state_to_group();',
        '''                    {
                        static bool injected_s4g_cov = false;
                        if (!injected_s4g_cov && j2_injection_mode() == "s4g-cov" && s6_cov_changed)
                        {
                            kf_output.change_P(prev_s6_cov);
                            injected_s4g_cov = true;
                        }
                    }
                    const state_output prev_s4g_state = kf_output.x_;
                    const uint64_t prev_s4g_state_hash = trace::hash_state(prev_s4g_state);
                    predict_state_to_group();
                    {
                        static bool injected_s7_state = false;
                        if (!injected_s7_state && j2_injection_mode() == "s7-state" &&
                            trace::hash_state(kf_output.x_) != prev_s4g_state_hash)
                        {
                            kf_output.x_ = prev_s4g_state;
                            injected_s7_state = true;
                        }
                    }''',
    )

    # 5. s9-state: capture pre-S7 state and inject before publish_odometry().
    source = replace(
        source,
        '                    std::unique_ptr<S7Trace> s7_trace;',
        '''                    const state_output s7_before_state = kf_output.x_;
                    const uint64_t s7_before_hash = trace::hash_state(s7_before_state);
                    std::unique_ptr<S7Trace> s7_trace;''',
    )

    source = replace(
        source,
        '                        if(s7_trace)s7_trace->finish(false);',
        '''                        if(s7_trace)s7_trace->finish(false);
                        last_s7_state_changed = (trace::hash_state(kf_output.x_) != s7_before_hash);
                        prev_last_s7_state = s7_before_state;''',
    )

    source = replace(
        source,
        '                    if(s7_trace)s7_trace->finish(true);',
        '''                    if(s7_trace)s7_trace->finish(true);
                    last_s7_state_changed = (trace::hash_state(kf_output.x_) != s7_before_hash);
                    prev_last_s7_state = s7_before_state;''',
    )

    source = replace(
        source,
        '            if (!publish_odometry_without_downsample)\n            {\n                publish_odometry(out);',
        '''            if (!publish_odometry_without_downsample)
            {
                static bool injected_s9_state = false;
                if (!injected_s9_state && j2_injection_mode() == "s9-state" && last_s7_state_changed)
                {
                    kf_output.x_ = prev_last_s7_state;
                    injected_s9_state = true;
                }
                publish_odometry(out);''',
    )

    mapping.write_text(source)


if __name__ == '__main__':
    prepare(Path(sys.argv[1]))
