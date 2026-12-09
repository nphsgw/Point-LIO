"""Add J3, J4, and J5 injections to a disposable copy of the B sources."""
from pathlib import Path
import sys


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'J3/J4/J5 injection anchor changed: {old.strip()}')
    return source.replace(old, new)


MODE_HELPER = '''
#include <cstdlib>
#include <string>
static inline const std::string& pl_j345_mode()
{
    static const char* requested = std::getenv("POINTLIO_J345_INJECTION");
    static const std::string mode = requested ? requested : "";
    return mode;
}
'''


def prepare(root):
    # 1. src/Estimator.cpp: jacobian-omit and saturation-flip
    est = root / 'src/Estimator.cpp'
    s = est.read_text()
    s = replace(s, '#include "Estimator.h"', '#include "Estimator.h"\n' + MODE_HELPER)
    s = replace(
        s,
        '''Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in)
{
\tEigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Zero();
\tcov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();''',
        '''Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in)
{
\tEigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Zero();
\tcov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
\tif (pl_j345_mode() == "jacobian-omit") cov(0, 12) = 0.0;''',
    )
    for var, idx, limit in (
        ('angvel_avr(0)', 0, 'satu_gyro'),
        ('angvel_avr(1)', 1, 'satu_gyro'),
        ('angvel_avr(2)', 2, 'satu_gyro'),
        ('acc_avr(0)', 3, 'satu_acc'),
        ('acc_avr(1)', 4, 'satu_acc'),
        ('acc_avr(2)', 5, 'satu_acc'),
    ):
        old = f'if(fabs({var}) >= 0.99 * {limit})'
        new = f'if(pl_j345_mode() == "saturation-flip" ? (fabs({var}) < 0.99 * {limit}) : (fabs({var}) >= 0.99 * {limit}))'
        s = replace(s, old, new)
    est.write_text(s)

    # 2. include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp: valid-flip
    esekf = root / 'include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp'
    s = esekf.read_text()
    s = replace(
        s,
        '\t\t\th_dyn_share_modified_1(x_, P_.template block<3, 3>(0, 0), P_. template block<3, 3>(3, 3), dyn_share);\n\t\t\tif(! dyn_share.valid)',
        '''\t\t\th_dyn_share_modified_1(x_, P_.template block<3, 3>(0, 0), P_. template block<3, 3>(3, 3), dyn_share);
\t\t\t{
\t\t\t\tstatic const char* env = std::getenv("POINTLIO_J345_INJECTION");
\t\t\t\tstatic bool flipped = false;
\t\t\t\tif (!flipped && env && std::string(env) == "valid-flip" && dyn_share.valid)
\t\t\t\t{
\t\t\t\t\tdyn_share.valid = false;
\t\t\t\t\tflipped = true;
\t\t\t\t}
\t\t\t}
\t\t\tif(! dyn_share.valid)''',
    )
    esekf.write_text(s)

    # 3. include/IKFoM/IKFoM_toolkit/mtk/types/SOn.hpp: boxplus-left
    son = root / 'include/IKFoM/IKFoM_toolkit/mtk/types/SOn.hpp'
    s = son.read_text()
    s = replace(
        s,
        '\tvoid boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale=1) {\n\t\tSO3 delta = exp(vec, scale);\n\t\t*this = *this * delta;\n\t}',
        '''\tvoid boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale=1) {
\t\tSO3 delta = exp(vec, scale);
\t\tstatic const char* env = std::getenv("POINTLIO_J345_INJECTION");
\t\tif (env && std::string(env) == "boxplus-left") *this = delta * *this;
\t\telse *this = *this * delta;
\t}''',
    )
    son.write_text(s)

    # 4. include/ivox/ivox3d.h: ivox-capacity (+ configurable baseline capacity for synthetic eviction)
    ivox = root / 'include/ivox/ivox3d.h'
    s = ivox.read_text()
    s = replace(
        s,
        '            if (grids_map_.size() >= options_.capacity_) {',
        '''            std::size_t cap = options_.capacity_;
            if (const char* cap_env = std::getenv("POINTLIO_IVOX_CAPACITY")) {
                if (*cap_env) cap = std::stoull(cap_env);
            }
            if (const char* inj_env = std::getenv("POINTLIO_J345_INJECTION")) {
                if (std::string(inj_env) == "ivox-capacity" && cap > 1) cap -= 1;
            }
            if (grids_map_.size() >= cap) {''',
    )
    ivox.write_text(s)

    # 5. src/IMU_Processing.cpp: f32-accum
    imu = root / 'src/IMU_Processing.cpp'
    s = imu.read_text()
    s = replace(s, '#include "IMU_Processing.h"', '#include "IMU_Processing.h"\n' + MODE_HELPER)
    s = replace(
        s,
        '    mean_acc      += (cur_acc - mean_acc) / N;\n    mean_gyr      += (cur_gyr - mean_gyr) / N;',
        '''    if (pl_j345_mode() == "f32-accum")
    {
      mean_acc = (mean_acc.cast<float>() + (cur_acc.cast<float>() - mean_acc.cast<float>()) / static_cast<float>(N)).cast<double>();
      mean_gyr = (mean_gyr.cast<float>() + (cur_gyr.cast<float>() - mean_gyr.cast<float>()) / static_cast<float>(N)).cast<double>();
    }
    else
    {
      mean_acc      += (cur_acc - mean_acc) / N;
      mean_gyr      += (cur_gyr - mean_gyr) / N;
    }''',
    )
    imu.write_text(s)

    # 6. src/laserMapping.cpp: floor-to-trunc, quat-order, dt-shift, fixed-perturb, nan-state, nan-cov
    lm = root / 'src/laserMapping.cpp'
    s = lm.read_text()
    s = replace(
        s,
        '#include "trace.h"',
        '#include "trace.h"\n#include <cmath>\n#include <limits>\n' + MODE_HELPER,
    )
    s = replace(
        s,
        '''            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;''',
        '''            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;
            if (pl_j345_mode() == "floor-to-trunc")
            {
                center = ((point_world.getVector3fMap() / filter_size_map_min).array().unaryExpr([](float v) { return std::trunc(v); }) + 0.5f) * static_cast<float>(filter_size_map_min);
            }''',
    )
    s = replace(
        s,
        '''        Eigen::Quaterniond q(kf_output.x_.rot);
        out.orientation.x = q.coeffs()[0];
        out.orientation.y = q.coeffs()[1];
        out.orientation.z = q.coeffs()[2];
        out.orientation.w = q.coeffs()[3];''',
        '''        Eigen::Quaterniond q(kf_output.x_.rot);
        if (pl_j345_mode() == "quat-order")
        {
            out.orientation.x = q.coeffs()[3];
            out.orientation.y = q.coeffs()[0];
            out.orientation.z = q.coeffs()[1];
            out.orientation.w = q.coeffs()[2];
        }
        else
        {
            out.orientation.x = q.coeffs()[0];
            out.orientation.y = q.coeffs()[1];
            out.orientation.z = q.coeffs()[2];
            out.orientation.w = q.coeffs()[3];
        }''',
    )
    s = replace(
        s,
        '                            kf_output.predict(dt, Q_output, input_in, true, false);\n                            time_predict_last_const = imu_next.header.stamp.toSec(); // big problem',
        '''                            double predict_dt = dt;
                            {
                                static bool has_prev_dt = false;
                                static double prev_dt = 0.0;
                                static bool shifted = false;
                                if (!shifted && pl_j345_mode() == "dt-shift" && has_prev_dt && prev_dt != dt)
                                {
                                    predict_dt = prev_dt;
                                    shifted = true;
                                }
                                else
                                {
                                    prev_dt = dt;
                                    has_prev_dt = true;
                                }
                            }
                            kf_output.predict(predict_dt, Q_output, input_in, true, false);
                            time_predict_last_const = imu_next.header.stamp.toSec(); // big problem''',
    )
    s = replace(
        s,
        '                                    kf_output.predict(dt_cov, Q_output, input_in, false, true);',
        '''                                    kf_output.predict(dt_cov, Q_output, input_in, false, true);
                                    {
                                        static bool injected_nan_cov = false;
                                        if (!injected_nan_cov && pl_j345_mode() == "nan-cov")
                                        {
                                            auto cov = kf_output.get_P();
                                            cov(0, 0) = std::numeric_limits<double>::quiet_NaN();
                                            kf_output.change_P(cov);
                                            injected_nan_cov = true;
                                        }
                                    }''',
    )
    s = replace(
        s,
        '                    kf_output.predict(dt, Q_output, input_in, true, false);\n                    propag_time += omp_get_wtime() - propag_state_start;',
        '''                    kf_output.predict(dt, Q_output, input_in, true, false);
                    {
                        static bool injected_perturb = false;
                        if (!injected_perturb && pl_j345_mode() == "fixed-perturb")
                        {
                            double* fields[] = {
                                &kf_output.x_.pos(0), &kf_output.x_.pos(1), &kf_output.x_.pos(2),
                                &kf_output.x_.vel(0), &kf_output.x_.vel(1), &kf_output.x_.vel(2),
                                &kf_output.x_.omg(0), &kf_output.x_.omg(1), &kf_output.x_.omg(2),
                                &kf_output.x_.acc(0), &kf_output.x_.acc(1), &kf_output.x_.acc(2),
                                &kf_output.x_.gravity(0), &kf_output.x_.gravity(1), &kf_output.x_.gravity(2),
                                &kf_output.x_.bg(0), &kf_output.x_.bg(1), &kf_output.x_.bg(2),
                                &kf_output.x_.ba(0), &kf_output.x_.ba(1), &kf_output.x_.ba(2),
                            };
                            double* best = fields[0];
                            for (double* ptr : fields)
                                if (std::abs(*ptr) > std::abs(*best)) best = ptr;
                            *best += std::abs(*best) * 1e-9;
                            injected_perturb = true;
                        }
                        static bool injected_nan_state = false;
                        if (!injected_nan_state && pl_j345_mode() == "nan-state")
                        {
                            kf_output.x_.pos(0) = std::numeric_limits<double>::quiet_NaN();
                            injected_nan_state = true;
                        }
                    }
                    propag_time += omp_get_wtime() - propag_state_start;''',
    )
    lm.write_text(s)


if __name__ == '__main__':
    prepare(Path(sys.argv[1]))
