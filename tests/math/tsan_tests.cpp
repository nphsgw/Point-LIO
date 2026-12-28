// BL-002 の TSan 回帰テスト:
// 購読コールバック(imu_cbk / livox_pcl_cbk)とメインループ(sync_packages / first_frame_init / group_begin /
// advance_imu_queue)を複数スレッドで同時に呼び、mtx_buffer による排他制御でデータ競合が起きないことを確かめる。
#include <atomic>
#include <thread>
#include <gtest/gtest.h>
#include "li_initialization.h"
#include "mapping_core.h"
#include "trace.h"

namespace
{
void reset_globals_for_test(bool imu_need_init)
{
    lidar_buffer.clear();
    time_buffer.clear();
    imu_deque.clear();
    lidar_seq_buffer.clear();
    last_timestamp_lidar = -1.0;
    last_timestamp_imu = -1.0;
    lidar_pushed = false;
    imu_pushed = false;
    lose_lid = false;
    scan_count = 0;
    frame_ct = 0;
    con_frame = false;
    cut_frame_init = false;
    imu_en = true;
    lidar_type = AVIA;
    gravity = {0.0, 0.0, -9.81};
    gravity_init = {0.0, 0.0, -9.81};
    p_pre.reset(new Preprocess());
    p_imu.reset(new ImuProcess());
    p_imu->gravity_ << 0.0, 0.0, -9.81;
    p_pre->lidar_type = AVIA;
    p_pre->N_SCANS = 6;
    p_pre->point_filter_num = 1;
    p_pre->blind = 0.1;
    p_pre->det_range = 1000.0;
    p_imu->imu_need_init_ = imu_need_init;
    is_first_frame = true;
    time_predict_last_const = 0.0;
    time_current = 0.0;
    first_imu_time = 0.0;
    imu_last = sensor_msgs::Imu();
    imu_next = sensor_msgs::Imu();
    Measures = MeasureGroup();
    g_trace.reset();
}

livox_ros_driver::CustomMsg::Ptr make_livox_msg(double stamp_sec)
{
    livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
    msg->header.stamp = ros::Time().fromSec(stamp_sec);
    msg->point_num = 2;
    livox_ros_driver::CustomPoint p0, p1;
    p0.x = 2.0f;
    p0.y = 0.0f;
    p0.z = 0.0f;
    p0.reflectivity = 10;
    p0.tag = 0x00;
    p0.line = 0;
    p0.offset_time = 0;
    p1 = p0;
    p1.x = 2.5f;
    p1.offset_time = 5000000;
    msg->points.push_back(p0);
    msg->points.push_back(p1);
    return msg;
}
}  // namespace

TEST(Bl002Concurrency, CallbacksAndSyncPackagesNoDataRace)
{
    reset_globals_for_test(false);

    constexpr int kNumImu = 400;
    constexpr int kNumLidar = 20;

    std::atomic<bool> imu_done{false};
    std::atomic<bool> lidar_done{false};
    std::atomic<int> consumed{0};

    std::thread imu_thread([&]() {
        for (int i = 0; i < kNumImu; ++i)
        {
            sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
            msg->header.stamp = ros::Time().fromSec(100.0 + i * 0.005);
            msg->angular_velocity.x = 0.01;
            msg->linear_acceleration.z = 9.81;
            imu_cbk(msg);
            if (i % 10 == 0)
                std::this_thread::yield();
        }
        imu_done.store(true);
    });

    std::thread lidar_thread([&]() {
        for (int j = 0; j < kNumLidar; ++j)
        {
            livox_pcl_cbk(make_livox_msg(100.05 + j * 0.05));
            std::this_thread::yield();
        }
        lidar_done.store(true);
    });

    std::thread consumer_thread([&]() {
        bool first = true;
        int idle_after_done = 0;
        while (consumed.load() < kNumLidar)
        {
            if (sync_packages(Measures))
            {
                if (first)
                {
                    first_frame_init();
                    first = false;
                }
                time_current = Measures.lidar_beg_time;
                bool imu_upda_cov = false;
                group_begin(imu_upda_cov);
                // advance_imu_queue() の while ループを確実に踏む
                time_predict_last_const = Measures.lidar_beg_time + 0.015;
                advance_imu_queue();
                consumed.fetch_add(1);
                idle_after_done = 0;
            }
            else
            {
                if (imu_done.load() && lidar_done.load())
                {
                    if (++idle_after_done > 10000)
                        break;
                }
                std::this_thread::yield();
            }
        }
    });

    imu_thread.join();
    lidar_thread.join();
    consumer_thread.join();

    EXPECT_EQ(consumed.load(), kNumLidar);
}

TEST(Bl002Concurrency, ImuInitAndDualLidarCallbacksNoDataRace)
{
    // sync_packages の imu_need_init_ 分岐(imu_deque 読み出し・pop)と、
    // 複数 LiDAR コールバック同時実行(p_pre->pl_surf・last_timestamp_lidar)を検証する。
    reset_globals_for_test(true);

    constexpr int kNumImu = 400;
    constexpr int kNumLidarPerThread = 15;

    std::atomic<bool> imu_done{false};
    std::atomic<bool> lidar1_done{false};
    std::atomic<bool> lidar2_done{false};
    std::atomic<int> consumed{0};
    std::atomic<size_t> imu_popped_by_sync{0};

    std::thread imu_thread([&]() {
        for (int i = 0; i < kNumImu; ++i)
        {
            sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
            msg->header.stamp = ros::Time().fromSec(200.0 + i * 0.005);
            msg->angular_velocity.x = 0.02;
            msg->linear_acceleration.z = 9.81;
            imu_cbk(msg);
            if (i % 8 == 0)
                std::this_thread::yield();
        }
        imu_done.store(true);
    });

    std::thread lidar_thread1([&]() {
        for (int j = 0; j < kNumLidarPerThread; ++j)
        {
            livox_pcl_cbk(make_livox_msg(200.05 + j * 0.05));
            std::this_thread::yield();
        }
        lidar1_done.store(true);
    });

    std::thread lidar_thread2([&]() {
        for (int j = 0; j < kNumLidarPerThread; ++j)
        {
            livox_pcl_cbk(make_livox_msg(200.075 + j * 0.05));
            std::this_thread::yield();
        }
        lidar2_done.store(true);
    });

    std::thread consumer_thread([&]() {
        bool first = true;
        int idle_after_done = 0;
        while (true)
        {
            if (sync_packages(Measures))
            {
                imu_popped_by_sync.store(Measures.imu.size());
                if (first)
                {
                    first_frame_init();
                    first = false;
                }
                time_current = Measures.lidar_beg_time;
                bool imu_upda_cov = false;
                group_begin(imu_upda_cov);
                advance_imu_queue();
                consumed.fetch_add(1);
                idle_after_done = 0;
            }
            else
            {
                if (imu_done.load() && lidar1_done.load() && lidar2_done.load())
                {
                    if (++idle_after_done > 10000)
                        break;
                }
                std::this_thread::yield();
            }
        }
    });

    imu_thread.join();
    lidar_thread1.join();
    lidar_thread2.join();
    consumer_thread.join();

    EXPECT_GT(consumed.load(), 0);
    EXPECT_GT(imu_popped_by_sync.load(), 0u);
}
