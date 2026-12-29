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

TEST(S7, ObservationWiringHasIndependentExpectedValues) {
    IVoxType::Options options;options.resolution_=20;
    ivox_.reset(new IVoxType(options));
    auto point=[](float x,float y,float z){PointType p{};p.x=x;p.y=y;p.z=z;return p;};
    // Exactly representable distances; first five define z=1. The sixth is
    // the next candidate, the seventh is outside the radius (distance^2=36).
    ivox_->AddPoints({point(0,0,1),point(.5,0,1),point(0,.5,1),
                      point(-.5,0,1),point(0,-.5,1),point(1,0,1),point(6,0,1)});
    Lidar_R_wrt_IMU.setIdentity();Lidar_T_wrt_IMU.setZero();kf_output.x_=state_output();
    Nearest_Points.resize(1);feats_down_body->resize(1);feats_down_world->resize(1);
    pbody_list.resize(1);crossmat_list.resize(1);crossmat_list[0].setZero();
    idx=-1;k=0;time_seq={1};feats_down_body->points[0]=point(0,0,1);pbody_list[0]=V3D(0,0,1);
    trace::S7Observation observed;trace_s7_observation=&observed;
    esekfom::dyn_share_modified<double> data;data.valid=true;
    h_model_output(kf_output.x_,M3D::Identity(),M3D::Identity(),data);trace_s7_observation=nullptr;
    ASSERT_EQ(observed.points.size(),1u);const auto& p=observed.points[0];
    EXPECT_EQ(p.near,std::vector<uint32_t>({0,1,2,3,4}));
    EXPECT_EQ(p.distances,std::vector<double>({0,.25,.25,.25,.25}));
    EXPECT_TRUE(p.has_next);EXPECT_EQ(p.next_distance,1);
    EXPECT_TRUE(p.has_outside);EXPECT_EQ(p.outside_distance,36);
    EXPECT_TRUE(p.fitted);EXPECT_TRUE(p.plane);EXPECT_TRUE(p.accepted);
    EXPECT_FLOAT_EQ(p.pabcd[0],0);EXPECT_FLOAT_EQ(p.pabcd[1],0);
    EXPECT_FLOAT_EQ(p.pabcd[2],-1);EXPECT_FLOAT_EQ(p.pabcd[3],1);
    // The specified residual uses the fitted f32 plane, whose normalization
    // need not yield exactly -1. All query/neighbor z values are exactly 1;
    // x/y coefficients above are zero, so both residuals reduce to this sum.
    const float residual=std::fabs(p.pabcd[2]+p.pabcd[3]);
    EXPECT_EQ(p.pd2,residual);EXPECT_EQ(p.residual,residual);EXPECT_EQ(observed.effective,1u);
    ASSERT_EQ(data.h_x.rows(), 1);
    EXPECT_DOUBLE_EQ(data.h_x(0, 2), p.pabcd[2]);
    EXPECT_DOUBLE_EQ(data.z(0), -static_cast<double>(p.pabcd[2]) - p.pabcd[3]);
}

namespace {

void write_estimator_candidate(const std::string& name, const trace::Bytes& payload)
{
    const char* output = std::getenv("ESTIMATOR_CANDIDATE_DIR");
    if (!output) return;
    std::ofstream file(std::string(output) + "/" + name + ".bin", std::ios::binary);
    file.write(reinterpret_cast<const char*>(payload.data.data()), payload.data.size());
    file.close();
    ASSERT_TRUE(file) << name;
}

int observation_count = 0;

void repeated_position_observation(state_output&, M3D, M3D, esekfom::dyn_share_modified<double>& data)
{
    data.valid = observation_count > 0;
    data.M_Noise = 0.25;
    data.h_x = Eigen::MatrixXd::Zero(observation_count, 12);
    data.h_x.col(0).setOnes();
    data.z = Eigen::VectorXd::Constant(observation_count, 2.0);
}

} // namespace

TEST(EstimatorImu, ScalingSaturationAndCovariance)
{
    using Filter = esekfom::esekf<state_output, 30, input_ikfom>;
    struct ImuCase { double scale, threshold; V3D acceleration; bool saturated; };
    const double boundary = 0.99 * 30.0;
    const std::vector<ImuCase> cases = {
        {1.0, 3.0, V3D(0.5, 0.0, 1.0), false},
        {9.81, 30.0, V3D(0.0, 0.0, std::nextafter(boundary, 0.0)), false},
        {9.81, 30.0, V3D(0.0, 0.0, -boundary), true},
        {9.81, 30.0, V3D(0.0, 0.0, std::nextafter(boundary, 40.0)), true},
        {9.81, 30.0, V3D::Constant(boundary), true},
    };
    const bool saved_check = check_satu;
    const double saved_scale = acc_norm, saved_acc = satu_acc, saved_gyro = satu_gyro, saved_gravity = G_m_s2;
    const V3D saved_angvel = angvel_avr, saved_acceleration = acc_avr;
    check_satu = true;
    satu_gyro = 35.0;
    G_m_s2 = 9.81;
    for (std::size_t i = 0; i < cases.size(); ++i) {
        SCOPED_TRACE(i);
        const auto& item = cases[i];
        acc_norm = item.scale;
        satu_acc = item.threshold;
        acc_avr = item.acceleration;
        angvel_avr = i == 4 ? V3D::Constant(0.99 * satu_gyro).eval() : V3D::Zero().eval();
        Filter filter;
        filter.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
        bool saturated[6];
        Eigen::Matrix<double, 6, 1> residual;
        filter.update_iterated_dyn_share_IMU(saturated, &residual);
        trace::Bytes bytes;
        for (int axis = 0; axis < 6; ++axis) {
            const bool expected_saturated = i == 4 || (axis == 5 && item.saturated);
            EXPECT_EQ(saturated[axis], expected_saturated);
            const double measurement = axis < 3 ? 0.0 : item.acceleration[axis - 3] * 9.81 / item.scale;
            const double expected_residual = expected_saturated ? 0.0 : measurement;
            const double noise = axis < 3 ? imu_meas_omg_cov : imu_meas_acc_cov;
            const double gain = expected_saturated ? 0.0 : 1.0 / (2.0 + noise);
            EXPECT_DOUBLE_EQ(residual[axis], expected_residual);
            EXPECT_DOUBLE_EQ(filter.get_P()(15 + axis, 15 + axis), 1.0 - gain);
            EXPECT_DOUBLE_EQ(filter.get_P()(15 + axis, 24 + axis), -gain);
            if (axis >= 3) EXPECT_DOUBLE_EQ(filter.x_.acc[axis - 3], gain * expected_residual);
            bytes.B(saturated[axis]);
            bytes.f64(residual[axis]);
        }
        bytes.STATE(filter.x_);
        bytes.COV(filter.get_P());
        write_estimator_candidate("imu-" + std::to_string(i), bytes);
    }
    check_satu = saved_check;
    acc_norm = saved_scale;
    satu_acc = saved_acc;
    satu_gyro = saved_gyro;
    G_m_s2 = saved_gravity;
    angvel_avr = saved_angvel;
    acc_avr = saved_acceleration;
}

TEST(EstimatorLidar, UpdateBranchesAtZeroTwentyNineAndThirty)
{
    using Filter = esekfom::esekf<state_output, 30, input_ikfom>;
    for (const int count : {0, 29, 30}) {
        SCOPED_TRACE(count);
        observation_count = count;
        Filter filter;
        filter.init_dyn_share_modified_3h(get_f_output, df_dx_output, repeated_position_observation, h_model_IMU_output);
        uint8_t branch = 255;
        Eigen::MatrixXd z, hx;
        const bool updated = filter.update_iterated_dyn_share_modified(&branch, &z, &hx);
        EXPECT_EQ(updated, count != 0);
        EXPECT_EQ(branch, count == 0 ? 2 : (count < 30 ? 0 : 1));
        EXPECT_EQ(z.rows(), count);
        EXPECT_EQ(hx.rows(), count);
        const double variance = count < 30 ? 0.25 / (count + 0.25) : 1.0 / (1.0 + count * 0.25);
        // The fixture has a rank-one observation. The scalar closed form is
        // independent of Eigen's inverse; the tolerance covers rounding of the products.
        EXPECT_NEAR(filter.get_P()(0, 0), variance, 4e-13);
        EXPECT_NEAR(filter.x_.pos[0], 2.0 * (1.0 - variance), 4e-13);
        EXPECT_DOUBLE_EQ(filter.get_P()(1, 1), 1.0);
        trace::Bytes bytes;
        bytes.B(updated);
        bytes.u8(branch);
        bytes.STATE(filter.x_);
        bytes.COV(filter.get_P());
        bytes.Z(z);
        bytes.HX(hx);
        write_estimator_candidate("lidar-" + std::to_string(count), bytes);
    }
}
