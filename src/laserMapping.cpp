#include "trace.h"
// #include <so3_math.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include "li_initialization.h"
#include "mapping_core.h"
#include "point_order.h"
#include <malloc.h>
#include <cerrno>
#include <cassert>
#include <stdexcept>
// #include <cv_bridge/cv_bridge.h>
// #include "matplotlibcpp.h"
// #include <ros/console.h>

using namespace std;     

#define PUBFRAME_PERIOD     (20)

const float MOV_THRESHOLD = 1.5f;

string root_dir = ROOT_DIR;

int time_log_counter = 0; //, publish_count = 0;

bool init_map = false, flg_first_scan = true;

// Time Log Variables
double match_time = 0, solve_time = 0, propag_time = 0, update_time = 0;

bool  flg_reset = false, flg_exit = false;

//surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
std::deque<PointCloudXYZI::Ptr> depth_feats_world;
StableVoxelGrid<PointType> downSizeFilterSurf;  // BL-007
pcl::VoxelGrid<PointType> downSizeFilterMap;

V3D euler_cur;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::PoseStamped msg_body_pose;

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang;
    if (!use_imu_as_input)
    {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    }
    else
    {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }
    
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    if (use_imu_as_input)
    {
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2)); // Bias_a  
    }
    else
    {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2)); // Bias_a  
    }
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu;
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
        }
        else
        {
            p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
        }
    }
    else
    {
        p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
    }
    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void MapIncremental(std::vector<uint32_t>* inserted,trace::EvictedCells* evicted) {
    PointVector points_to_add;
    int cur_pts = feats_down_world->size();
    points_to_add.reserve(cur_pts);

    for (size_t i = 0; i < cur_pts; ++i) {
        /* decide if need add to map */
        PointType &point_world = feats_down_world->points[i];
        if (!Nearest_Points[i].empty()) {
            const PointVector &points_near = Nearest_Points[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;
            bool need_add = true;
            for (int readd_i = 0; readd_i < points_near.size(); readd_i++) {
                Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
                if (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {
                    need_add = false;
                    break;
                }
            }
            if (need_add) {
                points_to_add.emplace_back(point_world);
                if(inserted)inserted->push_back(i);
            }
        } else {
            points_to_add.emplace_back(point_world);
            if(inserted)inserted->push_back(i);
        }
    }
    if(g_trace)g_trace->check_pid_insertion(ivox_->next_pid(),points_to_add.size());
    ivox_->AddPoints(points_to_add,evicted);
}

void publish_init_map(MappingOutput & out)
{
    int size_init_map = init_feats_world->size();

    sensor_msgs::PointCloud2 laserCloudmsg;

    pcl::toROSMsg(*init_feats_world, laserCloudmsg);

    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    out.laser_map(laserCloudmsg);
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(MappingOutput & out)
{
    if (scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(feats_down_body);
        int size = laserCloudFullRes->points.size();

        PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));
        
        for (int i = 0; i < size; i++)
        {
            memset(&laserCloudWorld->points[i], 0, sizeof(PointType));
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity; // feats_down_world->points[i].y; //
        }
        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        out.cloud_registered(laserCloudmsg);
        // publish_count -= PUBFRAME_PERIOD;
    }
    
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_down_world->points.size();
        PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }

        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(MappingOutput & out)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        pointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    out.cloud_registered_body(laserCloudmsg);
    // publish_count -= PUBFRAME_PERIOD;
}

template<typename T>
void set_posestamp(T & out)
{
    if (!use_imu_as_input)
    {
        out.position.x = kf_output.x_.pos(0);
        out.position.y = kf_output.x_.pos(1);
        out.position.z = kf_output.x_.pos(2);
        Eigen::Quaterniond q(kf_output.x_.rot);
        out.orientation.x = q.coeffs()[0];
        out.orientation.y = q.coeffs()[1];
        out.orientation.z = q.coeffs()[2];
        out.orientation.w = q.coeffs()[3];
    }
    else
    {
        out.position.x = kf_input.x_.pos(0);
        out.position.y = kf_input.x_.pos(1);
        out.position.z = kf_input.x_.pos(2);
        Eigen::Quaterniond q(kf_input.x_.rot);
        out.orientation.x = q.coeffs()[0];
        out.orientation.y = q.coeffs()[1];
        out.orientation.z = q.coeffs()[2];
        out.orientation.w = q.coeffs()[3];
    }
}

void publish_odometry(MappingOutput & out)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    if (publish_odometry_without_downsample)
    {
        odomAftMapped.header.stamp = ros::Time().fromSec(time_current);
    }
    else
    {
        odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);
    }
    set_posestamp(odomAftMapped.pose.pose);

    if(g_trace)g_trace->record(14,3,g_trace->last_frame(),trace::NONE,
        g_trace->full()?trace::payload_s9(kf_output.x_,lidar_end_time,
            odomAftMapped.header.stamp.sec,odomAftMapped.header.stamp.nsec,odomAftMapped.pose.pose):trace::Bytes{},g_trace->full());

    out.odometry(odomAftMapped);
}

void publish_path(MappingOutput & out)
{
    set_posestamp(msg_body_pose.pose);
    // msg_body_pose.header.stamp = ros::Time::now();
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";
    static int jjj = 0;
    jjj++;
    // if (jjj % 2 == 0) // if path is too large, the rvis will crash
    {
        path.poses.emplace_back(msg_body_pose);
        out.path(path);
    }
}        

// 以下は改造前の main() の局所変数。process_measures() をまたいで値を保つため、ファイル内の静的変数にした
/*** variables definition for counting ***/
static int frame_num = 0;
static double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_propag = 0;
static Eigen::Matrix<double, 24, 24> P_init; // = MD(18, 18)::Identity() * 0.1;
static Eigen::Matrix<double, 30, 30> P_init_output; // = MD(24, 24)::Identity() * 0.01;
static Eigen::Matrix<double, 24, 24> Q_input;
static Eigen::Matrix<double, 30, 30> Q_output;
static FILE *fp = NULL;

void mapping_init()
{
    ivox_ = std::make_shared<IVoxType>(ivox_options_);
    
    path.header.stamp    = ros::Time().fromSec(lidar_end_time);
    path.header.frame_id ="camera_init";

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    
        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
        else
        {
            kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
    }

    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    reset_cov(P_init);
    kf_input.change_P(P_init);
    reset_cov_output(P_init_output);
    kf_output.change_P(P_init_output);
    Q_input = process_noise_cov_input();
    Q_output = process_noise_cov_output();
}

void open_debug_logs()
{
    /*** debug record ***/
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");
    if (fp == NULL)
    {
        fprintf(stderr, "Warning: cannot open %s: %s; disabling runtime_pos_log (pos_log, mat_out and timing output)\n",
                pos_log_dir.c_str(), strerror(errno));
        runtime_pos_log = false;
    }
    open_file();
}

const Eigen::Matrix<double, 30, 30> &get_Q_output()
{
    return Q_output;
}

const Eigen::Matrix<double, 30, 30> &get_P_init_output()
{
    return P_init_output;
}

static bool imu_deque_is_empty()
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    return imu_deque.empty();
}

static bool imu_deque_pop_and_advance()
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    imu_deque.pop_front();
    if (imu_deque.empty()) return false;
    imu_last = imu_next;
    imu_next = *(imu_deque.front());
    return true;
}

void first_frame_init()
{
                first_lidar_time = Measures.lidar_beg_time;
                flg_first_scan = false;
                if (first_imu_time < 1)
                {
                    first_imu_time = imu_next.header.stamp.toSec();
                    printf("first imu time: %f\n", first_imu_time);
                }
                time_current = 0.0;
                if(imu_en)
                {
                    // imu_next = *(imu_deque.front());
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc *= -1; 

                    {
                        std::lock_guard<std::mutex> lock(mtx_buffer);
                        while (Measures.lidar_beg_time > imu_next.header.stamp.toSec()) // if it is needed for the new map?
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty())
                            {
                                break;
                            }
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            // imu_deque.pop();
                        }
                    }
                }
                else
                {
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity); // _init);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc *= -1; 
                    p_imu->imu_need_init_ = false;
                    // p_imu->after_imu_init_ = true;
                }     
                G_m_s2 = std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
}

void record_synced_frame(bool first)
{
    const auto frame = g_trace->next_frame();
    trace::Bytes payload;
    if (g_trace->full())
    {
        trace::SyncPayload s;
        s.lidar_rec = trace::rec_from_seq(trace_lidar_seq);
        s.trigger_rec = g_trace->last_rec();
        s.begin = Measures.lidar_beg_time;
        s.end = lidar_end_time;
        s.need_init = p_imu->imu_need_init_;
        s.first = first;
        if (first)
        {
            s.gravity_norm = G_m_s2;
            s.gravity = kf_output.x_.gravity;
        }
        s.added = trace_added_imu;
        if (s.added) s.added_first = trace::rec_from_seq(trace_first_imu_seq);
        s.last = trace::rec_from_seq(imu_last.header.seq);
        s.next = trace::rec_from_seq(imu_next.header.seq);
        {
            std::lock_guard<std::mutex> lock(mtx_buffer);
            s.front = imu_deque.empty() ? trace::NONE : trace::rec_from_seq(imu_deque.front()->header.seq);
            s.count = imu_deque.size();
        }
        payload = trace::payload_s1b(s);
    }
    g_trace->record(2,3,frame,trace::NONE,payload,g_trace->full());
}

void downsample_frame(std::vector<uint32_t>* assignment)
{
            if(space_down_sample)
            {
                downSizeFilterSurf.setInputCloud(feats_undistort);
                downSizeFilterSurf.set_assignment_output(assignment);
                downSizeFilterSurf.filter(*feats_down_body);
                downSizeFilterSurf.set_assignment_output(nullptr);
                if (assignment) {
                    sort_by_time_and_remap(*feats_down_body,*assignment);
                } else sort_by_time(*feats_down_body);  // BL-007
            }
            else
            {
                feats_down_body = Measures.lidar;
                sort_by_time(*feats_down_body);  // BL-007
            }
            {
                time_seq = time_compressing<int>(feats_down_body);
                feats_down_size = feats_down_body->points.size();
            }
}

void init_attitude(uint8_t* branch)
{
                    V3D tmp_gravity;
                    if (imu_en)
                    {tmp_gravity = - p_imu->mean_acc / p_imu->mean_acc.norm() * G_m_s2;}
                    else
                    {tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    p_imu->after_imu_init_ = true;
                    }
                    // V3D tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    M3D rot_init;
                    p_imu->Set_init(tmp_gravity, rot_init, branch);
                    kf_input.x_.rot = rot_init;
                    kf_output.x_.rot = rot_init;
                    // kf_input.x_.rot; //.normalize();
                    // kf_output.x_.rot; //.normalize();
                    kf_output.x_.acc = - rot_init.transpose() * kf_output.x_.gravity;
}

void init_map_frame(MappingOutput &out,std::vector<std::pair<Eigen::Vector3i,uint32_t>>* evicted)
{
                feats_down_world->resize(feats_undistort->size());
                for(int i = 0; i < feats_undistort->size(); i++)
                {
                    {
                        pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i]));
                    }
                }
                for (size_t i = 0; i < feats_down_world->size(); i++) 
                {
                    init_feats_world->points.emplace_back(feats_down_world->points[i]);
                }
                if(init_feats_world->size() < init_map_size) 
                {init_map = false;}
                else
                {   
                    if (g_trace) g_trace->check_pid_insertion(ivox_->next_pid(), init_feats_world->size());
                    ivox_->AddPoints(init_feats_world->points,evicted);
                    publish_init_map(out); //(pubLaserCloudFullRes);
                    
                    init_feats_world.reset(new PointCloudXYZI());
                    init_map = true;
                }
}

// Queue snapshots belong to S0 and S4g, including the conditional S0 send.
static void trace_queue(trace::Bytes& b) {
    b.u32(trace::rec_from_seq(imu_last.header.seq));b.u32(trace::rec_from_seq(imu_next.header.seq));
    std::lock_guard<std::mutex> lock(mtx_buffer);
    b.u32(imu_deque.empty()?trace::NONE:trace::rec_from_seq(imu_deque.front()->header.seq));
    b.u32(imu_deque.size());
}
static void trace_group_out() {
    trace::Bytes b;
    if(g_trace->full()){trace_queue(b);b.f64(time_predict_last_const);b.f64(time_update_last);}
    g_trace->record(8,2,g_trace->last_frame(),k,b,g_trace->full());
}
static trace::Bytes trace_prediction_in() {
    trace::Bytes b;b.H(trace::hash_state(kf_output.x_));b.H(trace::hash_cov(kf_output.get_P()));return b;
}

void group_begin(bool &imu_upda_cov)
{
                    if (is_first_frame)
                    {
                        if(imu_en)
                        {
                            {
                                std::lock_guard<std::mutex> lock(mtx_buffer);
                                while (time_current > imu_next.header.stamp.toSec())
                                {
                                    imu_deque.pop_front();
                                    if (imu_deque.empty()) break;
                                    imu_last = imu_next;
                                    imu_next = *(imu_deque.front());
                                }
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                        }
                        is_first_frame = false;
                        imu_upda_cov = true;
                        time_update_last = time_current;
                        time_predict_last_const = time_current;
                    }
}

void advance_imu_queue()
{
                        std::lock_guard<std::mutex> lock(mtx_buffer);
                        if (imu_deque.empty()) return;
                        bool last_imu = imu_next.header.stamp.toSec() == imu_deque.front()->header.stamp.toSec();
                        while (imu_next.header.stamp.toSec() < time_predict_last_const && !imu_deque.empty())
                        {
                            if (!last_imu)
                            {
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                                break;
                            }
                            else
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                        }
}

void predict_state_to_imu()
{
                            double dt = imu_next.header.stamp.toSec() - time_predict_last_const;
                            if(g_trace) {
                                trace::Bytes b;
                                if(g_trace->full()) {b=trace_prediction_in();b.f64(time_predict_last_const);
                                    b.u32(trace::rec_from_seq(imu_next.header.seq));b.f64(imu_next.header.stamp.toSec());}
                                g_trace->record(9,1,g_trace->last_frame(),k,b,g_trace->full());
                            }
                            kf_output.predict(dt, Q_output, input_in, true, false);
                            time_predict_last_const = imu_next.header.stamp.toSec(); // big problem
                            if(g_trace) g_trace->record(9,2,g_trace->last_frame(),k,
                                trace::payload_prediction_out(dt,time_predict_last_const,kf_output.x_,kf_output.get_P(),g_trace->full(),false));
}

bool predict_cov_to_imu()
{
                                double dt_cov = imu_next.header.stamp.toSec() - time_update_last; 

                                if (dt_cov > 0.0)
                                {
                                    if(g_trace) {
                                        trace::Bytes b;
                                        if(g_trace->full()){b=trace_prediction_in();b.COV(kf_output.get_P());
                                            b.u32(trace::rec_from_seq(imu_next.header.seq));b.f64(imu_next.header.stamp.toSec());b.f64(time_update_last);}
                                        g_trace->record(10,1,g_trace->last_frame(),k,b,g_trace->full());
                                    }
                                    time_update_last = imu_next.header.stamp.toSec();
                                    double propag_imu_start = omp_get_wtime();

                                    kf_output.predict(dt_cov, Q_output, input_in, false, true);

                                    propag_time += omp_get_wtime() - propag_imu_start;
                                    if(g_trace) g_trace->record(10,2,g_trace->last_frame(),k,
                                        trace::payload_prediction_out(dt_cov,time_update_last,kf_output.x_,kf_output.get_P(),g_trace->full(),true));
                                    return true;
                                }
                                return false;
}

void predict_state_to_group()
{
                    if(g_trace) {
                        trace::Bytes b;
                        if(g_trace->full()){b=trace_prediction_in();b.f64(time_predict_last_const);b.f64(time_current);trace_queue(b);}
                        g_trace->record(12,1,g_trace->last_frame(),k,b,g_trace->full());
                    }
                    double dt = time_current - time_predict_last_const;
                    double propag_state_start = omp_get_wtime();
                    if(!prop_at_freq_of_imu)
                    {
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_output.predict(dt_cov, Q_output, input_in, false, true);
                            time_update_last = time_current;   
                        }
                    }
                    kf_output.predict(dt, Q_output, input_in, true, false);
                    propag_time += omp_get_wtime() - propag_state_start;
                    time_predict_last_const = time_current;
                    if(g_trace) g_trace->record(12,2,g_trace->last_frame(),k,
                        trace::payload_prediction_out(dt,time_predict_last_const,kf_output.x_,kf_output.get_P(),g_trace->full(),false));
}

namespace {
// Retain only one S7 inlet. No other trace calls occur before its OUT.
struct S7Trace {
    trace::Bytes inlet, covariance;
    trace::S7Observation observation;
    Eigen::MatrixXd z,hx;
    uint32_t seq=0,frame=0,group=0;
    bool first=false,last=false;
    uint8_t branch=2;
    S7Trace() {
        seq=g_trace->next_s7();frame=g_trace->last_frame();group=k;
        if(g_trace->full()) {
            // Read the actual variables used by the immediately following call.
            covariance.COV(kf_output.get_P());
            inlet.u32(seq);inlet.H(trace::hash_state(kf_output.x_));
            inlet.H(trace::xxhash64(covariance.data.data(),covariance.data.size()));
            first=k==0;last=k+1==time_seq.size();
            trace_s7_observation=&observation;
        }
    }
    ~S7Trace() { trace_s7_observation=nullptr; }
    void capture_group() {
        if(!g_trace->full())return;
        // These are captured before the update, not reconstructed at its exit.
        group_input.u32(idx);group_input.u32(k);group_input.u32(time_seq[k]);
        trace::Bytes points;for(int j=0;j<time_seq[k];++j)points.PL(feats_down_body->points[idx+j+1]);
        group_input.H(trace::xxhash64(points.data.data(),points.data.size()));
        group_input.B(first);if(first)group_input.H(trace::hash_map(*ivox_));
    }
    void finish(bool valid) {
        trace_s7_observation=nullptr;
        bool selected=false;
        trace::Bytes out;
        if(g_trace->full()) {
            selected=g_trace->s7_thinning().select(seq,first,last,valid,branch,
                valid?0:trace::s7_failure(observation.points));
            inlet.B(selected);
            if(selected)inlet.data.insert(inlet.data.end(),covariance.data.begin(),covariance.data.end());
            inlet.data.insert(inlet.data.end(),group_input.data.begin(),group_input.data.end());
            out.B(selected);out.B(valid);out.u8(branch);out.u32(observation.effective);
            for(const auto& p:observation.points)trace::append_s7_point(out,p);
            for(int j=0;j<time_seq[k];++j)out.PW(feats_down_world->points[idx+j+1]);
        }
        trace::Bytes output_covariance;
        if(g_trace->full()) {
            output_covariance.COV(kf_output.get_P());
            out.STATE(kf_output.x_);out.H(trace::hash_state(kf_output.x_));
            out.H(trace::xxhash64(output_covariance.data.data(),output_covariance.data.size()));
        }
        trace::append_state_cov(out,kf_output.x_,kf_output.get_P(),false,false);
        if(g_trace->full() && selected){
            out.data.insert(out.data.end(),output_covariance.data.begin(),output_covariance.data.end());
            out.Z(z);out.HX(hx);
        }
        g_trace->record(13,1,frame,group,inlet,g_trace->full());
        g_trace->record(13,2,frame,group,out);
    }
private:
    trace::Bytes group_input;
};
}

void resize_observation_buffers(std::size_t point_count)
{
    const std::size_t selection_capacity = sizeof(point_selected_surf) / sizeof(point_selected_surf[0]);
    if (point_count > selection_capacity)
        throw std::length_error("BL-016: observation frame exceeds 100000 points");
    pbody_list.resize(point_count);
    crossmat_list.resize(point_count);
}

void transform_group_points()
{
                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j);
                    }
}

// 改造前の main() のループで、sync_packages(Measures) が true のときに実行していた本体。
// 行の並びとインデントは元のまま。continue は return に、各 publish の引数は out に置き換えた
// 段階の一部は、行を並べ替えずに関数へくくり出した
void process_measures(MappingOutput &out)
{

            if (flg_reset)
            {
                ROS_WARN("reset when rosbag play back");
                p_imu->Reset();
                feats_undistort.reset(new PointCloudXYZI());
                if (use_imu_as_input)
                {
                    // state_in = kf_input.get_x();
                    state_in = state_input();
                    kf_input.change_P(P_init);
                }
                else
                {
                    // state_out = kf_output.get_x();
                    state_out = state_output();
                    kf_output.change_P(P_init_output);
                }
                flg_first_scan = true;
                is_first_frame = true;
                flg_reset = false;
                init_map = false;
                
                {
                    ivox_.reset(new IVoxType(ivox_options_));
                }
            }

            bool trace_first=false;
            if (g_trace) trace_first=flg_first_scan;
            if (flg_first_scan)
            {
                first_frame_init();
            }

            if (g_trace) record_synced_frame(trace_first);

            double t0,t1,t2,t3,t4,t5,match_start, solve_start;
            match_time = 0;
            solve_time = 0;
            propag_time = 0;
            update_time = 0;
            t0 = omp_get_wtime();
            
            /*** downsample the feature points in a scan ***/
            t1 = omp_get_wtime();
            p_imu->Process(Measures, feats_undistort);
            std::vector<uint32_t> trace_assignment;
            if (g_trace) if(space_down_sample) {
                g_trace->record(4,1,g_trace->last_frame(),trace::NONE,g_trace->full()?trace::payload_s2b_in(*feats_undistort):trace::Bytes{},g_trace->full());
            }
            if (g_trace) {
                downsample_frame(g_trace->full() && space_down_sample ? &trace_assignment : nullptr);
            } else downsample_frame();
            if (g_trace) if(space_down_sample) {
                g_trace->record(4,2,g_trace->last_frame(),trace::NONE,g_trace->full()?trace::payload_s2b_out(*feats_down_body,time_seq,trace_assignment):trace::Bytes{},g_trace->full());
            }

            if (!p_imu->after_imu_init_) // !p_imu->UseLIInit && 
            {
                if (!p_imu->imu_need_init_)
                { 
                    if(g_trace) {
                        const bool full=g_trace->full();
                        g_trace->record(6,1,g_trace->last_frame(),trace::NONE,
                            full?trace::payload_s3b_in(p_imu->mean_acc,G_m_s2,kf_output.x_,kf_output.get_P()):trace::Bytes{},full);
                        uint8_t branch;
                        init_attitude(&branch);
                        g_trace->record(6,2,g_trace->last_frame(),trace::NONE,
                            trace::payload_s3b_out(branch,kf_output.x_,kf_output.get_P(),full));
                    } else init_attitude();
                }
                else{
                return;}
            }
            /*** initialize the map ***/
            if(!init_map)
            {
                if(g_trace) {
                    const bool full=g_trace->full();
                    uint32_t first_pid=0;
                    trace::EvictedCells evicted;
                    if(full) first_pid=ivox_->next_pid();
                    g_trace->record(7,1,g_trace->last_frame(),trace::NONE,
                        full?trace::payload_s3c_in(kf_output.x_,*feats_undistort,init_feats_world->size()):trace::Bytes{},full);
                    init_map_frame(out,full?&evicted:nullptr);
                    g_trace->record(7,2,g_trace->last_frame(),trace::NONE,
                        full?trace::payload_s3c_out(*feats_down_world,init_map,first_pid,
                            init_map?ivox_->next_pid()-first_pid:0,evicted,init_map?trace::hash_map(*ivox_):0):trace::Bytes{},full);
                } else init_map_frame(out);
                return;
            }

            // An empty S2b output cannot enter the group loop (BL-017).
            if (g_trace && feats_down_size == 0)
            {
                g_trace->stop(1);
            }

            /*** ICP and Kalman filter update ***/
            resize_observation_buffers(feats_down_body->size());
            assert(pbody_list.size() == feats_down_body->size());
            assert(crossmat_list.size() == feats_down_body->size());
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            Nearest_Points.resize(feats_down_size);

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            // pbody_ext_list.reserve(feats_down_size);
                          
            for (size_t i = 0; i < feats_down_body->size(); i++)
            {
                V3D point_this(feats_down_body->points[i].x,
                            feats_down_body->points[i].y,
                            feats_down_body->points[i].z);
                pbody_list[i]=point_this;
                if (!extrinsic_est_en)
                // {
                //     if (!use_imu_as_input)
                //     {
                //         point_this = kf_output.x_.offset_R_L_I * point_this + kf_output.x_.offset_T_L_I;
                //     }
                //     else
                //     {
                //         point_this = kf_input.x_.offset_R_L_I * point_this + kf_input.x_.offset_T_L_I;
                //     }
                // }
                // else
                {
                    point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
                    M3D point_crossmat;
                    point_crossmat << SKEW_SYM_MATRX(point_this);
                    crossmat_list[i]=point_crossmat;
                }
            }
            if (!use_imu_as_input)
            {     
                bool imu_upda_cov = false;
                effct_feat_num = 0;
                /**** point by point update ****/
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < time_seq.size(); k++)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];

                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;

                    if(g_trace) {
                        g_trace->check_identifier(k);
                        trace::Bytes b;
                        if(g_trace->full()){b.B(is_first_frame);b.u32(idx);b.u32(k);b.f64(time_current);
                            b.f64(time_predict_last_const);b.f64(time_update_last);trace_queue(b);}
                        g_trace->record(8,1,g_trace->last_frame(),k,b,g_trace->full());
                    }
                    group_begin(imu_upda_cov);
                    if(imu_en && !imu_deque_is_empty())
                    {
                        advance_imu_queue();
                        if(g_trace) trace_group_out();
                        bool imu_comes = time_current > imu_next.header.stamp.toSec();
                        while (imu_comes) 
                        {
                            imu_upda_cov = true;
                            angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                            acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;

                            /*** covariance update ***/
                            predict_state_to_imu();
                            
                            {
                                if (predict_cov_to_imu())
                                {
                                    double solve_imu_start = omp_get_wtime();
                                    if(g_trace) {
                                        trace::Bytes b;
                                        if(g_trace->full()){b=trace_prediction_in();b.V3(angvel_avr);b.V3(acc_avr);}
                                        g_trace->record(11,1,g_trace->last_frame(),k,b,g_trace->full());
                                        bool saturation[6];Eigen::Matrix<double,6,1> z;
                                        kf_output.update_iterated_dyn_share_IMU(g_trace->full()?saturation:nullptr,g_trace->full()?&z:nullptr);
                                        // IN payload must not be reused for OUT.
                                        trace::Bytes result;
                                        if(g_trace->full()){for(bool value:saturation)result.B(value);for(int j=0;j<6;++j)result.f64(z[j]);}
                                        trace::append_state_cov(result,kf_output.x_,kf_output.get_P(),g_trace->full(),true);
                                        g_trace->record(11,2,g_trace->last_frame(),k,result);
                                    } else kf_output.update_iterated_dyn_share_IMU();
                                    solve_time += omp_get_wtime() - solve_imu_start;
                                }
                            }
                            if (!imu_deque_pop_and_advance()) break;
                            imu_comes = time_current > imu_next.header.stamp.toSec();
                        }
                    }
                    else if(g_trace) trace_group_out();
                    if (flg_reset)
                    {
                        break;
                    }

                    predict_state_to_group();
                    double t_update_start = omp_get_wtime();

                    if (feats_down_size < 1)
                    {
                        ROS_WARN("No point, skip this scan!\n");
                        idx += time_seq[k];
                        continue;
                    }
                    std::unique_ptr<S7Trace> s7_trace;
                    if(g_trace){s7_trace.reset(new S7Trace());s7_trace->capture_group();}
                    if (!(s7_trace && g_trace->full()
                        ? kf_output.update_iterated_dyn_share_modified(&s7_trace->branch,&s7_trace->z,&s7_trace->hx)
                        : kf_output.update_iterated_dyn_share_modified()))
                    {
                        if(s7_trace)s7_trace->finish(false);
                        idx = idx+time_seq[k];
                        continue;
                    }
                    solve_start = omp_get_wtime();
                        
                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(out);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_output.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                            <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    transform_group_points();
                    if(s7_trace)s7_trace->finish(true);
                
                    solve_time += omp_get_wtime() - solve_start;
    
                    update_time += omp_get_wtime() - t_update_start;
                    idx += time_seq[k];
                    // cout << "pbp output effect feat num:" << effct_feat_num << endl;
                }
                }
                else
                {
                    bool has_imu = false;
                    {
                        std::lock_guard<std::mutex> lock(mtx_buffer);
                        if (!imu_deque.empty())
                        {
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            has_imu = true;
                        }
                    }
                    if (has_imu)
                    {

                    while (imu_next.header.stamp.toSec() > time_current && ((imu_next.header.stamp.toSec() < Measures.lidar_beg_time + lidar_time_inte )))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    std::lock_guard<std::mutex> lock(mtx_buffer);
                                    while (imu_next.header.stamp.toSec() < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        // meas.imu.emplace_back(imu_deque.front()); should add to initialization
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }
                                break;
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                                            
                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;

                            imu_upda_cov = true;
                            time_update_last = time_current;
                            time_predict_last_const = time_current;

                                is_first_frame = false;
                        }
                        time_current = imu_next.header.stamp.toSec();

                        if (!is_first_frame)
                        {
                        double dt = time_current - time_predict_last_const;
                        {
                            double dt_cov = time_current - time_update_last;
                            if (dt_cov > 0.0)
                            {
                                kf_output.predict(dt_cov, Q_output, input_in, false, true);
                                time_update_last = time_current;
                            }
                            kf_output.predict(dt, Q_output, input_in, true, false);
                        }

                        time_predict_last_const = time_current;

                        angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z; 
                        // acc_avr_norm = acc_avr * G_m_s2 / acc_norm;
                        kf_output.update_iterated_dyn_share_IMU();
                        if (!imu_deque_pop_and_advance()) break;
                    }
                    else
                    {
                        if (!imu_deque_pop_and_advance()) break;
                    }
                    }
                    }
                }
            }
            else
            {
                bool imu_prop_cov = false;
                effct_feat_num = 0;
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < time_seq.size(); k++)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];
                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;
                    if (is_first_frame)
                    {
                        {
                            std::lock_guard<std::mutex> lock(mtx_buffer);
                            while (time_current > imu_next.header.stamp.toSec()) 
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                        }
                        imu_prop_cov = true;

                        is_first_frame = false;
                        t_last = time_current;
                        time_update_last = time_current; 
                        {
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;                 
                            input_in.acc<<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        }
                    }
                    
                    while (time_current > imu_next.header.stamp.toSec()) // && !imu_deque.empty())
                    {
                        {
                            std::lock_guard<std::mutex> lock(mtx_buffer);
                            imu_deque.pop_front();
                        }
                        
                        input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                        input_in.acc <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z; 
                        input_in.acc    = input_in.acc * G_m_s2 / acc_norm; 
                        double dt = imu_last.header.stamp.toSec() - t_last;

                        double dt_cov = imu_last.header.stamp.toSec() - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_input.predict(dt_cov, Q_input, input_in, false, true); 
                            time_update_last = imu_last.header.stamp.toSec(); //time_current;
                        }
                        kf_input.predict(dt, Q_input, input_in, true, false); 
                        t_last = imu_last.header.stamp.toSec();
                        imu_prop_cov = true;

                        {
                            std::lock_guard<std::mutex> lock(mtx_buffer);
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                        }
                        // imu_upda_cov = true;
                    }     
                    if (flg_reset)
                    {
                        break;
                    }     
                    double dt = time_current - t_last;
                    t_last = time_current;
                    double propag_start = omp_get_wtime();
                    
                    if(!prop_at_freq_of_imu)
                    {   
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {    
                            kf_input.predict(dt_cov, Q_input, input_in, false, true); 
                            time_update_last = time_current; 
                        }
                    }
                    kf_input.predict(dt, Q_input, input_in, true, false); 

                    propag_time += omp_get_wtime() - propag_start;

                    double t_update_start = omp_get_wtime();
                    
                    if (feats_down_size < 1)
                    {
                        ROS_WARN("No point, skip this scan!\n");

                        idx += time_seq[k];
                        continue;
                    }
                    if (!kf_input.update_iterated_dyn_share_modified()) 
                    {
                        idx = idx+time_seq[k];
                        continue;
                    }

                    solve_start = omp_get_wtime();

                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(out);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_input.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                            <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j); 
                    }
                    solve_time += omp_get_wtime() - solve_start;
                
                    update_time += omp_get_wtime() - t_update_start;
                    idx = idx + time_seq[k];
                }  
                }
                else
                {
                    bool has_imu = false;
                    {
                        std::lock_guard<std::mutex> lock(mtx_buffer);
                        if (!imu_deque.empty())
                        {
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            has_imu = true;
                        }
                    }
                    if (has_imu)
                    {
                    while (imu_next.header.stamp.toSec() > time_current && ((imu_next.header.stamp.toSec() < Measures.lidar_beg_time + lidar_time_inte)))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    std::lock_guard<std::mutex> lock(mtx_buffer);
                                    while (imu_next.header.stamp.toSec() < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }
                                
                                break;
                            }
                            imu_prop_cov = true;
                            
                            t_last = time_current;
                            time_update_last = time_current; 
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            input_in.acc   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                            
                                is_first_frame = false;
                            
                        }
                        time_current = imu_next.header.stamp.toSec();

                        if (!is_first_frame)
                        {
                        double dt = time_current - t_last;

                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {        
                            // kf_input.predict(dt_cov, Q_input, input_in, false, true);
                            time_update_last = imu_next.header.stamp.toSec(); //time_current;
                        }
                        // kf_input.predict(dt, Q_input, input_in, true, false);

                        t_last = imu_next.header.stamp.toSec();
                    
                        input_in.gyro<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        input_in.acc<<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z; 
                        input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        if (!imu_deque_pop_and_advance()) break;
                        }
                        else
                        {
                            if (!imu_deque_pop_and_advance()) break;
                        }
                    }
                    }
                }
            }
            // M3D rot_cur_lidar;
            // {
            //     rot_cur_lidar = state.rot_end;
            // }
            // euler_cur = RotMtoEuler(rot_cur_lidar);
            // geoQuat = tf::createQuaternionMsgFromRollPitchYaw
            //                     (euler_cur(0), euler_cur(1), euler_cur(2));
            /******* Publish odometry downsample *******/
            if (!publish_odometry_without_downsample)
            {
                publish_odometry(out);
            }

            /*** add the feature points to map ***/
            t3 = omp_get_wtime();
            
            if(g_trace) {
                const bool called=feats_down_size>4,full=g_trace->full();
                trace::Bytes in;
                if(full) {
                    in=trace::payload_s8_in(called,feats_down_world->points,Nearest_Points,
                        trace_nearest_pids,trace_nearest_values);
                }
                g_trace->record(15,1,g_trace->last_frame(),trace::NONE,in,full);
                if(called) {
                    std::vector<uint32_t> inserted;trace::EvictedCells evicted;
                    const auto first=ivox_->next_pid();
                    MapIncremental(full?&inserted:nullptr,full?&evicted:nullptr);
                    g_trace->record(15,2,g_trace->last_frame(),trace::NONE,
                        full?trace::payload_s8_out(inserted,first,evicted,trace::hash_map(*ivox_)):trace::Bytes{},full);
                }
            }
            else if(feats_down_size > 4)
            {
                MapIncremental();
            }

            t5 = omp_get_wtime();
            /******* Publish points *******/
            if (path_en)                         publish_path(out);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(out);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(out);
            
            /*** Debug variables Logging ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                {aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + update_time/frame_num;}
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + solve_time/frame_num;
                aver_time_propag = aver_time_propag * (frame_num - 1)/frame_num + propag_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = aver_time_consu;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu, aver_time_icp, aver_time_propag); 
                if (!publish_odometry_without_downsample)
                {
                    if (!use_imu_as_input)
                    {
                        euler_cur = SO3ToEuler(kf_output.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                        <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                    else
                    {
                        euler_cur = SO3ToEuler(kf_input.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                        <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                }
                dump_lio_state_to_log(fp);
            }
}

void mapping_finish()
{
    //--------------------------save map-----------------------------------
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }
    fout_out.close();
    fout_imu_pbp.close();
}
