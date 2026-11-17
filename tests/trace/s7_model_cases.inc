// The trace_tests target intentionally has no full mapping core. Compile the
// production observation here with explicit parameter values, avoiding a new
// build target or a dependency on YAML/ROS parameter setup.
#include "Estimator.cpp"
bool use_imu_as_input=false,extrinsic_est_en=false,check_satu=false;
double match_s=1,laser_point_cov=0.001,acc_norm=1,satu_acc=1,satu_gyro=1;
float plane_thr=0.001f;
double acc_cov_input=1,gyr_cov_input=1,vel_cov=1,gyr_cov_output=1,acc_cov_output=1,b_gyr_cov=1,b_acc_cov=1;
double imu_meas_acc_cov=1,imu_meas_omg_cov=1;

TEST(S7, ObservationFailureClassification) {
    IVoxType::Options options;options.resolution_=2.0;
    ivox_.reset(new IVoxType(options));
    // Five points on z=1; a second cell's five points do not fit a plane.
    PointVector map;
    auto point=[](float x,float y,float z) {PointType p{};p.x=x;p.y=y;p.z=z;p.intensity=7;return p;};
    for(auto xy:std::vector<std::pair<float,float>>{{0,0},{.1f,0},{0,.1f},{.1f,.1f},{.05f,.02f}})
        map.push_back(point(xy.first,xy.second,1));
    for(auto xyz:std::vector<std::array<float,3>>{{{20,0,0}},{{20.1f,0,0}},{{20,.1f,0}},{{20,0,.1f}},{{20.1f,.1f,.1f}}})
        map.push_back(point(xyz[0],xyz[1],xyz[2]));
    ivox_->AddPoints(map);
    Lidar_R_wrt_IMU.setIdentity();Lidar_T_wrt_IMU.setZero();kf_output.x_=state_output();
    Nearest_Points.resize(2);feats_down_body->resize(2);feats_down_world->resize(2);pbody_list.resize(2);crossmat_list.resize(2);
    idx=-1;k=0;time_seq={2};
    const auto short_point=point(100,100,100),bad_plane=point(20,0,0),rejected=point(0,0,0);
    int expected=1;
    for(auto queries:std::vector<std::array<PointType,2>>{{{short_point,short_point}},{{bad_plane,short_point}},{{rejected,short_point}},{{rejected,bad_plane}}}) {
        for(int j=0;j<2;++j){feats_down_body->points[j]=queries[j];pbody_list[j]=V3D(queries[j].x,queries[j].y,queries[j].z);}
        trace::S7Observation result;trace_s7_observation=&result;
        esekfom::dyn_share_modified<double> data;data.valid=true;
        h_model_output(kf_output.x_,M3D::Identity(),M3D::Identity(),data);
        trace_s7_observation=nullptr;
        EXPECT_FALSE(data.valid);EXPECT_EQ(result.effective,0u);ASSERT_EQ(result.points.size(),2u);
        EXPECT_EQ(trace::s7_failure(result.points),expected);
        if(expected<3)++expected;
        // Keep a real production observation fixture for the Python classifier.
        trace::Bytes wire;wire.B(true);wire.B(data.valid);wire.u8(2);wire.u32(result.effective);
        for(const auto& p:result.points)trace::append_s7_point(wire,p);
        for(const auto& p:feats_down_world->points)wire.PW(p);
        auto cov=Eigen::Matrix<double,30,30>::Identity().eval();
        trace::append_state_cov(wire,kf_output.x_,cov,true,false);wire.COV(cov);
        wire.u32(0);wire.u32(0);
        static int fixture=0;
        std::ofstream out(dir()+"/s7-failure-"+std::to_string(fixture++)+".raw",std::ios::binary);
        out.write(reinterpret_cast<const char*>(wire.data.data()),wire.data.size());
    }
}

TEST(S7, SearchDiagnosticsPreserveCandidates) {
    IVoxType::Options options;options.resolution_=10;
    IVoxType map(options);PointVector points;
    for(float x:{0.f,.1f,.2f,.3f,.4f,.5f,.6f,1.f,1.2f}) {
        PointType p{};p.x=x;points.push_back(p);
    }
    map.AddPoints(points);PointType query{};PointVector plain,recorded;
    IVoxType::DistPoint next;std::vector<uint32_t> pids;std::vector<double> distances;double outside;
    EXPECT_TRUE(map.GetClosestPoint(query,plain,5,1));
    EXPECT_TRUE(map.GetClosestPoint(query,recorded,5,1,&next,&pids,&distances,&outside));
    ASSERT_EQ(plain.size(),5u);ASSERT_EQ(recorded.size(),5u);ASSERT_EQ(pids.size(),5u);ASSERT_EQ(distances.size(),5u);
    for(int i=0;i<5;++i) {
        EXPECT_EQ(pids[i],i);EXPECT_EQ(recorded[i].x,plain[i].x);
        EXPECT_EQ(distances[i],faster_lio::distance2(points[i],query));
    }
    ASSERT_NE(next.node,nullptr);EXPECT_EQ(next.pid,5u);EXPECT_EQ(next.dist,0.25);EXPECT_EQ(outside,1.0);
    query.x=100;
    EXPECT_FALSE(map.GetClosestPoint(query,recorded,5,1,&next,&pids,&distances,&outside));
    EXPECT_TRUE(recorded.empty());EXPECT_TRUE(pids.empty());EXPECT_TRUE(distances.empty());
    EXPECT_EQ(next.node,nullptr);EXPECT_EQ(outside,std::numeric_limits<double>::infinity());
}

TEST(S7, PlaneResidualMaximumPropagatesNaN) {
    Eigen::Vector4f plane;plane<<1,0,0,-2;
    PointVector points(5);
    const float xs[]={-3,1,2,4,9};
    for(int i=0;i<5;++i){points[i]=PointType{};points[i].x=xs[i];}
    EXPECT_EQ(trace::plane_residual_max(plane,points),7.0f);
    // Every position is covered; finite residuals after a NaN cannot erase it.
    for(int i=0;i<5;++i) {
        const float saved=points[i].x;
        points[i].x=std::numeric_limits<float>::quiet_NaN();
        EXPECT_TRUE(std::isnan(trace::plane_residual_max(plane,points)))<<"NaN at "<<i;
        points[i].x=saved;
    }
    EXPECT_EQ(trace::plane_residual_max(plane,points),7.0f);
}
