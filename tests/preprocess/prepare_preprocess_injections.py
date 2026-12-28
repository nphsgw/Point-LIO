#!/usr/bin/env python3
"""Inject faults into disposable copies of B preprocess sources and golden runner."""
from pathlib import Path
import sys


def replace_once(src, old, new, label):
    if src.count(old) != 1:
        raise RuntimeError(f"anchor not unique for {label}")
    return src.replace(old, new)


HELPER = r'''
#include <cstdlib>
#include <string>
static inline const std::string &pl_pre_inj()
{
    static const char *e = std::getenv("PL_PRE_INJECTION");
    static const std::string mode = e ? e : "baseline";
    return mode;
}
'''


def patch_preprocess_cpp(path):
    s = path.read_text()
    s = replace_once(s, '#include "preprocess.h"', '#include "preprocess.h"\n' + HELPER, "preprocess include")
    # s2a_avia_start0: include index 0 when valid (without reading pl_full[-1])
    s = replace_once(
        s,
        "  for(uint i=1; i<plsize; i++)\n  {",
        """  if (pl_pre_inj() == "s2a_avia_start0" && plsize > 0 &&
      (msg->points[0].line < N_SCANS) && ((msg->points[0].tag & 0x30) == 0x10 || (msg->points[0].tag & 0x30) == 0x00))
  {
    valid_num++;
    if (valid_num % point_filter_num == 0) {
      pl_full[0].x = msg->points[0].x;
      pl_full[0].y = msg->points[0].y;
      pl_full[0].z = msg->points[0].z;
      pl_full[0].intensity = msg->points[0].reflectivity;
      pl_full[0].curvature = msg->points[0].offset_time / float(1000000);
      double dist0 = pl_full[0].x * pl_full[0].x + pl_full[0].y * pl_full[0].y + pl_full[0].z * pl_full[0].z;
      if (!(dist0 < blind * blind || dist0 > det_range * det_range)) {
        pl_surf.push_back(pl_full[0]);
        if (source_indices) source_indices->push_back(0);
      }
    }
  }
  for(uint i=1; i<plsize; i++)
  {""",
        "avia start0",
    )
    # s2a_ouster_scale: double the curvature scale
    s = replace_once(
        s,
        "    added_pt.curvature = pl_orig.points[i].t * time_unit_scale; // curvature unit: ms",
        "    added_pt.curvature = pl_orig.points[i].t * (pl_pre_inj() == \"s2a_ouster_scale\" ? time_unit_scale * 2.0f : time_unit_scale);",
        "ouster scale",
    )
    path.write_text(s)


def patch_point_order_h(path):
    s = path.read_text()
    s = replace_once(s, "#include <common_lib.h>", "#include <common_lib.h>\n" + HELPER, "point_order include")
    # s2b_unstable_sort: reverse ties with equal curvature (guaranteed to break stability on tie cases)
    s = replace_once(
        s,
        "    std::stable_sort(permutation->begin(),permutation->end(),\n"
        "        [&](uint32_t a,uint32_t b) { return cloud.points[a].curvature < cloud.points[b].curvature; });",
        """    std::stable_sort(permutation->begin(),permutation->end(),
        [&](uint32_t a,uint32_t b) { return cloud.points[a].curvature < cloud.points[b].curvature; });
    if (pl_pre_inj() == "s2b_unstable_sort") {
        size_t i = 0;
        while (i < permutation->size()) {
            size_t j = i + 1;
            while (j < permutation->size() &&
                   cloud.points[(*permutation)[j]].curvature == cloud.points[(*permutation)[i]].curvature) ++j;
            if (j - i > 1) std::reverse(permutation->begin() + i, permutation->begin() + j);
            i = j;
        }
    }""",
        "s2b unstable sort",
    )
    path.write_text(s)


def patch_imu_processing_cpp(path):
    s = path.read_text()
    s = replace_once(s, '#include "IMU_Processing.h"', '#include "IMU_Processing.h"\n' + HELPER, "imu include")
    # s3a_f32_accum: compute IMU_init update in float32
    s = replace_once(
        s,
        "    mean_acc      += (cur_acc - mean_acc) / N;\n    mean_gyr      += (cur_gyr - mean_gyr) / N;",
        """    if (pl_pre_inj() == "s3a_f32_accum") {
      mean_acc = (mean_acc.cast<float>() + (cur_acc.cast<float>() - mean_acc.cast<float>()) / static_cast<float>(N)).cast<double>();
      mean_gyr = (mean_gyr.cast<float>() + (cur_gyr.cast<float>() - mean_gyr.cast<float>()) / static_cast<float>(N)).cast<double>();
    } else {
      mean_acc      += (cur_acc - mean_acc) / N;
      mean_gyr      += (cur_gyr - mean_gyr) / N;
    }""",
        "s3a f32 accum",
    )
    # s3b_bl009_mirror: revert branch 1 to A's reflection (-Eye3d)
    s = replace_once(
        s,
        "      rot = 2.0 * axis * axis.transpose() - Eye3d;",
        '      if (pl_pre_inj() == "s3b_bl009_mirror") rot = -Eye3d;\n'
        "      else rot = 2.0 * axis * axis.transpose() - Eye3d;",
        "s3b bl009 mirror",
    )
    path.write_text(s)


def patch_preprocess_golden_cpp(path):
    s = path.read_text()
    hook = r'''
static inline float shift_f32_4ulp(float x)
{
    for (int i = 0; i < 4; ++i) x = std::nextafter(x, std::numeric_limits<float>::infinity());
    return x;
}

std::vector<uint8_t> inject_output(const Case &c, std::vector<uint8_t> out)
{
    const char *e = std::getenv("PL_PRE_INJECTION");
    const std::string mode = e ? e : "baseline";
    if (mode == "perturb" || (mode == "s2b_f32_perturb" && c.name == "s2b_downsample")) {
        if (c.name == "s2a_avia" || c.name == "s2a_ouster" || c.name == "s2b_downsample") {
            uint32_t n = 0;
            std::memcpy(&n, out.data(), 4);
            if (n > 0) {
                size_t best_off = 4;
                float best_abs = -1.0f;
                for (uint32_t i = 0; i < n * 5; ++i) {
                    float v = 0.0f;
                    std::memcpy(&v, out.data() + 4 + i * 4, 4);
                    if (std::abs(v) > best_abs) { best_abs = std::abs(v); best_off = 4 + i * 4; }
                }
                float v = 0.0f;
                std::memcpy(&v, out.data() + best_off, 4);
                v = shift_f32_4ulp(v);
                std::memcpy(out.data() + best_off, &v, 4);
            }
        } else if (c.name == "s3a_imu_init") {
            size_t best_off = 0;
            double best_abs = -1.0;
            for (int i = 0; i < 6; ++i) {
                double v = 0.0;
                std::memcpy(&v, out.data() + i * 8, 8);
                if (std::abs(v) > best_abs) { best_abs = std::abs(v); best_off = i * 8; }
            }
            double v = 0.0;
            std::memcpy(&v, out.data() + best_off, 8);
            v += std::abs(v) * 1e-9;
            std::memcpy(out.data() + best_off, &v, 8);
        } else if (c.name == "s3b_init_attitude") {
            Eigen::Matrix3d rot;
            for (int r = 0; r < 3; ++r)
                for (int col = 0; col < 3; ++col)
                    std::memcpy(&rot(r, col), out.data() + 1 + (r * 3 + col) * 8, 8);
            rot = rot * Eigen::AngleAxisd(1e-9, Eigen::Vector3d::UnitX()).toRotationMatrix();
            for (int r = 0; r < 3; ++r)
                for (int col = 0; col < 3; ++col)
                    std::memcpy(out.data() + 1 + (r * 3 + col) * 8, &rot(r, col), 8);
        }
    }
    return out;
}
'''
    s = replace_once(s, "std::string encode_file(const Case &c)", hook + "\nstd::string encode_file(const Case &c)", "hook insert")
    s = replace_once(s, "        const auto out = c.run(in);", "        const auto out = inject_output(c, c.run(in));", "call hook")
    path.write_text(s)


def main():
    repo = Path(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for rel, fn in (
        ("src/preprocess.cpp", patch_preprocess_cpp),
        ("src/point_order.h", patch_point_order_h),
        ("src/IMU_Processing.cpp", patch_imu_processing_cpp),
        ("tests/preprocess/preprocess_golden.cpp", patch_preprocess_golden_cpp),
    ):
        dst = out / Path(rel).name
        dst.write_text((repo / rel).read_text())
        fn(dst)


if __name__ == "__main__":
    main()
