// 台帳 BL-007: 点の並びと、ボクセル内で足す順を、ソートの実装に依存させない(B の修正)
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>

#include <common_lib.h>

// 点を時刻(curvature)で並べる。時刻の等しい点は、元の並びを保つ
inline void sort_by_time(PointCloudXYZI &cloud)
{
    // time_list と同じ比較。std::stable_sort は const の要素も比べるので、const 参照で受ける
    std::stable_sort(cloud.points.begin(), cloud.points.end(),
                     [](const PointType &x, const PointType &y) { return x.curvature < y.curvature; });
}

// 任意の写像の出力先: ソート後の位置から元の位置へ。
inline void sort_by_time(PointCloudXYZI &cloud, std::vector<uint32_t>* permutation)
{
    if (!permutation) { sort_by_time(cloud); return; }
    permutation->resize(cloud.size());
    for (size_t i=0;i<cloud.size();++i) (*permutation)[i]=i;
    std::stable_sort(permutation->begin(),permutation->end(),
        [&](uint32_t a,uint32_t b) { return cloud.points[a].curvature < cloud.points[b].curvature; });
    auto points=cloud.points;
    for (size_t i=0;i<points.size();++i) cloud.points[i]=points[(*permutation)[i]];
}

// ボクセルの出力の添字を、同じ安定な時刻ソートの後の添字に写す。
inline void sort_by_time_and_remap(PointCloudXYZI& cloud, std::vector<uint32_t>& assignment)
{
    std::vector<uint32_t> permutation;
    sort_by_time(cloud,&permutation);
    std::vector<uint32_t> inverse(permutation.size());
    for (size_t i=0;i<permutation.size();++i) inverse[permutation[i]]=i;
    for (auto& a:assignment) if (a!=UINT32_MAX) a=inverse[a];
}

// pcl::VoxelGrid(PCL 1.10、voxel_grid.hpp)の applyFilter を写し、ボクセルの添字のソートを
// std::stable_sort に替え(BL-007)、空の入力(BL-015)と最小が最大より大きい場合(BL-029)に
// 格子を計算せずに抜ける分岐と、is_dense によらず非有限の点を飛ばす処理(BL-031)を足したもの。
// 同じボクセルの点は入力の順に並び、その順に足す。ほかの処理は元のまま
// 元のコード: Copyright (c) 2010-2011, Willow Garage, Inc. / 2012-, Open Perception, Inc. BSD ライセンス
template <typename PointT>
class StableVoxelGrid : public pcl::VoxelGrid<PointT>
{
public:
    void set_assignment_output(std::vector<uint32_t>* output) { assignment_=output; }
private:
    std::vector<uint32_t>* assignment_=nullptr;
protected:
    using PointCloud = typename pcl::Filter<PointT>::PointCloud;

    struct IndexIdx
    {
        unsigned int idx;
        unsigned int cloud_point_index;
        IndexIdx(unsigned int idx_, unsigned int cloud_point_index_) : idx(idx_), cloud_point_index(cloud_point_index_) {}
        bool operator<(const IndexIdx &p) const { return idx < p.idx; }
    };

    void applyFilter(PointCloud &output) override
    {
        const auto &input = this->input_;
        if (assignment_) assignment_->assign(input ? input->size() : 0, UINT32_MAX);
        if (!input)
        {
            PCL_WARN("[pcl::%s::applyFilter] No input dataset given!\n", this->getClassName().c_str());
            output.width = output.height = 0;
            output.points.clear();
            return;
        }

        output.height = 1;
        output.is_dense = true;

        // BL-015: 元は空の入力でも getMinMax3D の初期値(±FLT_MAX)から格子の幅を計算し、
        // ±inf を整数に変換していた(未定義の動作)。そのときの出力も空なので、出力は変わらない
        if (this->indices_->empty())
        {
            output.width = 0;
            output.points.clear();
            return;
        }

        Eigen::Vector4f min_p, max_p;
        if (!this->filter_field_name_.empty())
            pcl::getMinMax3D<PointT>(input, *this->indices_, this->filter_field_name_,
                                     static_cast<float>(this->filter_limit_min_), static_cast<float>(this->filter_limit_max_),
                                     min_p, max_p, this->filter_limit_negative_);
        else
        {
            // BL-031: is_dense が真でも非有限の点がありうる。PCL の非 dense 分岐と同じ計算で
            // 点ごと飛ばし、格子の計算で NaN・±inf を整数に変換する未定義の動作を避ける
            min_p.setConstant(std::numeric_limits<float>::max());
            max_p.setConstant(-std::numeric_limits<float>::max());
            for (const int &index : *this->indices_)
            {
                const PointT &p = input->points[index];
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                    continue;
                pcl::Array4fMapConst pt = p.getArray4fMap();
                min_p = min_p.array().min(pt);
                max_p = max_p.array().max(pt);
            }
        }

        // BL-029: 非有限の点だけでは最小・最大の計算が初期値(最小 FLT_MAX、最大 -FLT_MAX)のまま返る。
        // 格子の計算で ±inf を整数に変換する未定義の動作を避け、もとの出力と同じ空の出力を返す
        if (min_p[0] > max_p[0] || min_p[1] > max_p[1] || min_p[2] > max_p[2])
        {
            output.width = 0;
            output.points.clear();
            return;
        }

        const Eigen::Array4f &inv = this->inverse_leaf_size_;
        std::int64_t dx = static_cast<std::int64_t>((max_p[0] - min_p[0]) * inv[0]) + 1;
        std::int64_t dy = static_cast<std::int64_t>((max_p[1] - min_p[1]) * inv[1]) + 1;
        std::int64_t dz = static_cast<std::int64_t>((max_p[2] - min_p[2]) * inv[2]) + 1;
        if ((dx * dy * dz) > static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max()))
        {
            PCL_WARN("[pcl::%s::applyFilter] Leaf size is too small for the input dataset. Integer indices would overflow.", this->getClassName().c_str());
            output = *input;
            if (assignment_) for (size_t i=0;i<input->size();++i) (*assignment_)[i]=i;
            return;
        }

        Eigen::Vector4i &min_b = this->min_b_, &max_b = this->max_b_, &div_b = this->div_b_, &divb_mul = this->divb_mul_;
        min_b[0] = static_cast<int>(std::floor(min_p[0] * inv[0]));
        max_b[0] = static_cast<int>(std::floor(max_p[0] * inv[0]));
        min_b[1] = static_cast<int>(std::floor(min_p[1] * inv[1]));
        max_b[1] = static_cast<int>(std::floor(max_p[1] * inv[1]));
        min_b[2] = static_cast<int>(std::floor(min_p[2] * inv[2]));
        max_b[2] = static_cast<int>(std::floor(max_p[2] * inv[2]));
        div_b = max_b - min_b + Eigen::Vector4i::Ones();
        div_b[3] = 0;
        divb_mul = Eigen::Vector4i(1, div_b[0], div_b[0] * div_b[1], 0);

        std::vector<IndexIdx> index_vector;
        index_vector.reserve(this->indices_->size());

        std::vector<pcl::PCLPointField> fields;
        int distance_idx = -1;
        if (!this->filter_field_name_.empty())
        {
            distance_idx = pcl::getFieldIndex<PointT>(this->filter_field_name_, fields);
            if (distance_idx == -1)
                PCL_WARN("[pcl::%s::applyFilter] Invalid filter field name. Index is %d.\n", this->getClassName().c_str(), distance_idx);
        }
        for (std::vector<int>::const_iterator it = this->indices_->begin(); it != this->indices_->end(); ++it)
        {
            const PointT &p = input->points[*it];
            // BL-031: 添字の計算と出力でも、is_dense によらず非有限の点を飛ばす
            // filter_field_name の経路とも共有する。その経路で変わるのは、修正前に非有限の値を
            // 整数に変換していた(未定義の動作の)入力だけ
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                continue;

            if (!this->filter_field_name_.empty())
            {
                const std::uint8_t *pt_data = reinterpret_cast<const std::uint8_t *>(&p);
                float distance_value = 0;
                memcpy(&distance_value, pt_data + fields[distance_idx].offset, sizeof(float));
                if (this->filter_limit_negative_)
                {
                    if ((distance_value < this->filter_limit_max_) && (distance_value > this->filter_limit_min_))
                        continue;
                }
                else
                {
                    if ((distance_value > this->filter_limit_max_) || (distance_value < this->filter_limit_min_))
                        continue;
                }
            }

            int ijk0 = static_cast<int>(std::floor(p.x * inv[0]) - static_cast<float>(min_b[0]));
            int ijk1 = static_cast<int>(std::floor(p.y * inv[1]) - static_cast<float>(min_b[1]));
            int ijk2 = static_cast<int>(std::floor(p.z * inv[2]) - static_cast<float>(min_b[2]));
            int idx = ijk0 * divb_mul[0] + ijk1 * divb_mul[1] + ijk2 * divb_mul[2];
            index_vector.emplace_back(static_cast<unsigned int>(idx), *it);
        }

        // BL-007: 元は std::sort。同じボクセルの点を入力の順に保つ
        std::stable_sort(index_vector.begin(), index_vector.end());

        unsigned int total = 0;
        unsigned int index = 0;
        std::vector<std::pair<unsigned int, unsigned int>> first_and_last_indices_vector;
        first_and_last_indices_vector.reserve(index_vector.size());
        while (index < index_vector.size())
        {
            unsigned int i = index + 1;
            while (i < index_vector.size() && index_vector[i].idx == index_vector[index].idx)
                ++i;
            if (i - index >= this->min_points_per_voxel_)
            {
                ++total;
                first_and_last_indices_vector.emplace_back(index, i);
            }
            index = i;
        }

        output.points.resize(total);
        if (this->save_leaf_layout_)
        {
            try
            {
                std::uint32_t new_layout_size = div_b[0] * div_b[1] * div_b[2];
                std::uint32_t reinit_size = std::min(static_cast<unsigned int>(new_layout_size), static_cast<unsigned int>(this->leaf_layout_.size()));
                for (std::uint32_t i = 0; i < reinit_size; i++)
                    this->leaf_layout_[i] = -1;
                this->leaf_layout_.resize(new_layout_size, -1);
            }
            catch (std::bad_alloc &)
            {
                throw pcl::PCLException("VoxelGrid bin size is too low; impossible to allocate memory for layout", "voxel_grid.hpp", "applyFilter");
            }
            catch (std::length_error &)
            {
                throw pcl::PCLException("VoxelGrid bin size is too low; impossible to allocate memory for layout", "voxel_grid.hpp", "applyFilter");
            }
        }

        index = 0;
        for (const auto &cp : first_and_last_indices_vector)
        {
            unsigned int first_index = cp.first;
            unsigned int last_index = cp.second;
            if (assignment_) for (unsigned int li=first_index;li<last_index;++li)
                (*assignment_)[index_vector[li].cloud_point_index]=index;
            if (this->save_leaf_layout_)
                this->leaf_layout_[index_vector[first_index].idx] = index;

            if (!this->downsample_all_data_)
            {
                Eigen::Vector4f centroid(Eigen::Vector4f::Zero());
                for (unsigned int li = first_index; li < last_index; ++li)
                    centroid += input->points[index_vector[li].cloud_point_index].getVector4fMap();
                centroid /= static_cast<float>(last_index - first_index);
                output.points[index].getVector4fMap() = centroid;
            }
            else
            {
                pcl::CentroidPoint<PointT> centroid;
                for (unsigned int li = first_index; li < last_index; ++li)
                    centroid.add(input->points[index_vector[li].cloud_point_index]);
                centroid.get(output.points[index]);
            }
            ++index;
        }
        output.width = static_cast<std::uint32_t>(output.points.size());
    }
};
