#!/usr/bin/env python3
"""Prepare temporary patched C++ sources for iVox golden fault-injection validation.

Repository source files are never modified; patched copies are written to out_dir
and overlay-mounted into Docker by run_ivox_injections.sh.
"""
from pathlib import Path
import sys


def replace_once(text: str, old: str, new: str, label: str) -> str:
    count = text.count(old)
    if count != 1:
        raise RuntimeError(f"expected exactly 1 occurrence for {label}, found {count}")
    return text.replace(old, new, 1)


def main() -> int:
    if len(sys.argv) != 3:
        print(f"usage: {sys.argv[0]} <repo_root> <out_dir>", file=sys.stderr)
        return 2
    repo = Path(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)

    # 1. include/ivox/ivox3d.h: lru_gt_capacity, lru_no_splice, knn_no_bl010_clear
    ivox3d = (repo / "include/ivox/ivox3d.h").read_text(encoding="utf-8")
    ivox3d = replace_once(
        ivox3d,
        "#include <unordered_map>",
        "#include <cstdlib>\n#include <cstring>\n#include <unordered_map>",
        "ivox3d headers",
    )
    ivox3d = replace_once(
        ivox3d,
        "        closest_pt.clear();  // BL-010: 前の呼び出しの近傍点を残さない",
        '        const char* inj_bl010 = std::getenv("PL_IVOX_INJECTION");\n'
        '        if (!inj_bl010 || std::strcmp(inj_bl010, "knn_no_bl010_clear") != 0)\n'
        "            closest_pt.clear();  // BL-010: 前の呼び出しの近傍点を残さない",
        "knn_no_bl010_clear",
    )
    ivox3d = replace_once(
        ivox3d,
        "            if (grids_map_.size() >= options_.capacity_) {",
        '            const char* inj_cap = std::getenv("PL_IVOX_INJECTION");\n'
        '            const bool gt_only = (inj_cap && std::strcmp(inj_cap, "lru_gt_capacity") == 0);\n'
        "            if (gt_only ? (grids_map_.size() > options_.capacity_) : (grids_map_.size() >= options_.capacity_)) {",
        "lru_gt_capacity",
    )
    ivox3d = replace_once(
        ivox3d,
        "            grids_cache_.splice(grids_cache_.begin(), grids_cache_, iter->second);\n"
        "            grids_map_[key] = grids_cache_.begin();",
        '            const char* inj_sp = std::getenv("PL_IVOX_INJECTION");\n'
        '            if (!inj_sp || std::strcmp(inj_sp, "lru_no_splice") != 0) {\n'
        "                grids_cache_.splice(grids_cache_.begin(), grids_cache_, iter->second);\n"
        "                grids_map_[key] = grids_cache_.begin();\n"
        "            }",
        "lru_no_splice",
    )
    (out / "ivox3d.h").write_text(ivox3d, encoding="utf-8")

    # 2. include/ivox/ivox3d_node.hpp: knn_bad_tie_order
    node = (repo / "include/ivox/ivox3d_node.hpp").read_text(encoding="utf-8")
    node = replace_once(
        node,
        "#include <cmath>",
        "#include <cmath>\n#include <cstdlib>\n#include <cstring>",
        "ivox3d_node headers",
    )
    node = replace_once(
        node,
        "    inline bool operator<(const DistPoint& rhs) const { return dist < rhs.dist || (dist == rhs.dist && pid < rhs.pid); }",
        '    inline bool operator<(const DistPoint& rhs) const {\n'
        '        const char* inj = std::getenv("PL_IVOX_INJECTION");\n'
        '        if (inj && std::strcmp(inj, "knn_bad_tie_order") == 0)\n'
        "            return dist < rhs.dist || (dist == rhs.dist && pid > rhs.pid);\n"
        "        return dist < rhs.dist || (dist == rhs.dist && pid < rhs.pid);\n"
        "    }",
        "knn_bad_tie_order",
    )
    (out / "ivox3d_node.hpp").write_text(node, encoding="utf-8")

    # 3. src/Estimator.cpp: pbtw_f32_math
    est = (repo / "src/Estimator.cpp").read_text(encoding="utf-8")
    est = replace_once(
        est,
        "#include \"Estimator.h\"",
        "#include <cstdlib>\n#include <cstring>\n#include \"Estimator.h\"",
        "Estimator headers",
    )
    est = replace_once(
        est,
        "\t\t\tp_global = kf_output.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) + kf_output.x_.pos; // .normalized()",
        '\t\t\tconst char* inj = std::getenv("PL_IVOX_INJECTION");\n'
        '\t\t\tif (inj && std::strcmp(inj, "pbtw_f32_math") == 0) {\n'
        "\t\t\t\tEigen::Vector3f pf = kf_output.x_.rot.cast<float>() * (Lidar_R_wrt_IMU.cast<float>() * p_body.cast<float>() + Lidar_T_wrt_IMU.cast<float>()) + kf_output.x_.pos.cast<float>();\n"
        "\t\t\t\tp_global = pf.cast<double>();\n"
        "\t\t\t} else {\n"
        "\t\t\t\tp_global = kf_output.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) + kf_output.x_.pos; // .normalized()\n"
        "\t\t\t}",
        "pbtw_f32_math",
    )
    (out / "Estimator.cpp").write_text(est, encoding="utf-8")

    # 4. src/laserMapping.cpp: s8_le_boundary
    lm = (repo / "src/laserMapping.cpp").read_text(encoding="utf-8")
    lm = replace_once(
        lm,
        "                if (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&\n"
        "                    fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&\n"
        "                    fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {",
        '                const char* inj_s8 = std::getenv("PL_IVOX_INJECTION");\n'
        '                const bool use_le = (inj_s8 && std::strcmp(inj_s8, "s8_le_boundary") == 0);\n'
        "                const bool inside = use_le\n"
        "                    ? (fabs(dis_2_center.x()) <= 0.5 * filter_size_map_min &&\n"
        "                       fabs(dis_2_center.y()) <= 0.5 * filter_size_map_min &&\n"
        "                       fabs(dis_2_center.z()) <= 0.5 * filter_size_map_min)\n"
        "                    : (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&\n"
        "                       fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&\n"
        "                       fabs(dis_2_center.z()) < 0.5 * filter_size_map_min);\n"
        "                if (inside) {",
        "s8_le_boundary",
    )
    (out / "laserMapping.cpp").write_text(lm, encoding="utf-8")

    # 5. tests/ivox/ivox_golden.cpp: fixed perturbation injection (only in patched build)
    gold = (repo / "tests/ivox/ivox_golden.cpp").read_text(encoding="utf-8")
    helper = (
        "static bool is_perturb() {\n"
        '    const char* v = std::getenv("PL_IVOX_INJECTION");\n'
        '    return v && std::strcmp(v, "perturb") == 0;\n'
        "}\n"
        "static float bump_f32_4ulp(float x) {\n"
        "    float v = x;\n"
        "    for (int i = 0; i < 4; ++i) v = std::nextafter(v, std::numeric_limits<float>::infinity());\n"
        "    return v;\n"
        "}\n"
        "static double bump_f64_1e9(double x) {\n"
        "    return x + ((x == 0.0) ? 1e-9 : std::abs(x) * 1e-9);\n"
        "}\n"
        "static void perturb_max_xyz_4ulp(PointVector& pts) {\n"
        "    if (pts.empty()) return;\n"
        "    size_t bi = 0; int bc = 0; float best = -1.0f;\n"
        "    for (size_t i = 0; i < pts.size(); ++i) {\n"
        "        const float vals[3] = {pts[i].x, pts[i].y, pts[i].z};\n"
        "        for (int c = 0; c < 3; ++c) {\n"
        "            if (std::abs(vals[c]) > best) { best = std::abs(vals[c]); bi = i; bc = c; }\n"
        "        }\n"
        "    }\n"
        "    if (bc == 0) pts[bi].x = bump_f32_4ulp(pts[bi].x);\n"
        "    else if (bc == 1) pts[bi].y = bump_f32_4ulp(pts[bi].y);\n"
        "    else pts[bi].z = bump_f32_4ulp(pts[bi].z);\n"
        "}\n"
    )
    gold = replace_once(gold, "// Component 1: ivox_add_lru", helper + "\n// Component 1: ivox_add_lru", "golden helper")
    gold = replace_once(gold, "/* IVOX_PERTURB_ADD_LRU */", "if (is_perturb()) next_pid += 1u;", "perturb add_lru")
    gold = replace_once(
        gold,
        "/* IVOX_PERTURB_KNN */",
        "if (is_perturb()) {\n"
        "                double best_abs = -1.0; int kind = 0; size_t best_i = 0;\n"
        "                for (size_t i = 0; i < dists.size(); ++i) {\n"
        "                    const double a = std::abs(dists[i]);\n"
        "                    if (a > best_abs) { best_abs = a; kind = 1; best_i = i; }\n"
        "                }\n"
        "                if (next.node != nullptr) {\n"
        "                    const double a = std::abs(next.dist);\n"
        "                    if (a > best_abs) { best_abs = a; kind = 2; }\n"
        "                }\n"
        "                if (outside_min != std::numeric_limits<double>::infinity()) {\n"
        "                    const double a = std::abs(outside_min);\n"
        "                    if (a > best_abs) { best_abs = a; kind = 3; }\n"
        "                }\n"
        "                if (kind == 1) dists[best_i] = bump_f64_1e9(dists[best_i]);\n"
        "                else if (kind == 2) next.dist = bump_f64_1e9(next.dist);\n"
        "                else if (kind == 3) outside_min = bump_f64_1e9(outside_min);\n"
        "            }",
        "perturb knn",
    )
    gold = replace_once(gold, "/* IVOX_PERTURB_PBTW */", "if (is_perturb()) perturb_max_xyz_4ulp(world);", "perturb pbtw")
    gold = replace_once(gold, "/* IVOX_PERTURB_S3C */", "if (is_perturb()) perturb_max_xyz_4ulp(world);", "perturb s3c")
    gold = replace_once(gold, "/* IVOX_PERTURB_S8 */", "if (is_perturb()) next_pid += 1u;", "perturb s8")
    (out / "ivox_golden.cpp").write_text(gold, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
