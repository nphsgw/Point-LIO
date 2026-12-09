// Replay B stages through sync, initialization, or frame output.
#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <openssl/sha.h>

#include "harness_input.h"
#include "li_initialization.h"
#include "mapping_core.h"
#include "trace.h"
#include "yaml_params.h"

extern PointCloudXYZI::Ptr feats_undistort;
extern PointCloudXYZI::Ptr init_feats_world;
extern bool init_map;
void publish_odometry(MappingOutput& output);

namespace {
constexpr uint8_t S1a = 1, S1b = 2, S2a = 3, S2b = 4, S3a = 5, S3b = 6, S3c = 7,
                  S0 = 8, S4i = 9, S5 = 10, S6 = 11, S4g = 12, S7 = 13, S9 = 14, S8 = 15, Terminal = 255;
constexpr uint8_t In = 1, Out = 2, Event = 3;
constexpr size_t StateBytes = 42 * 8, CovarianceBytes = 30 * 30 * 8;
using Covariance = Eigen::Matrix<double, 30, 30>;

uint32_t u32(const uint8_t* value)
{
    return uint32_t(value[0]) | (uint32_t(value[1]) << 8) |
           (uint32_t(value[2]) << 16) | (uint32_t(value[3]) << 24);
}

uint64_t u64(const uint8_t* value)
{
    return uint64_t(u32(value)) | (uint64_t(u32(value + 4)) << 32);
}

bool is_nan_f64(const uint8_t* value)
{
    const uint32_t high = u32(value + 4);
    return (high & 0x7ff00000) == 0x7ff00000 && ((high & 0xfffff) || u32(value));
}

std::string hex(const uint8_t* bytes, size_t size)
{
    std::string result;
    result.reserve(2 * size);
    const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < size; ++i)
    {
        result += digits[bytes[i] >> 4];
        result += digits[bytes[i] & 15];
    }
    return result;
}

std::string sha256(const std::string& path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open " + path);
    SHA256_CTX context;
    if (SHA256_Init(&context) != 1) throw std::runtime_error("cannot initialize SHA256");
    std::array<char, 65536> chunk;
    while (input.read(chunk.data(), chunk.size()) || input.gcount() > 0)
        if (SHA256_Update(&context, chunk.data(), input.gcount()) != 1)
            throw std::runtime_error("cannot update SHA256");
    if (input.bad() || !input.eof()) throw std::runtime_error("cannot read " + path);
    std::array<uint8_t, SHA256_DIGEST_LENGTH> digest;
    if (SHA256_Final(digest.data(), &context) != 1) throw std::runtime_error("cannot finalize SHA256");
    return hex(digest.data(), digest.size());
}

const char* stage_name(uint8_t stage)
{
    static const std::array<const char*, 16> names{{
        "unknown stage", "S1a", "S1b", "S2a", "S2b", "S3a", "S3b", "S3c",
        "S0", "S4i", "S5", "S6", "S4g", "S7", "S9", "S8"
    }};
    if (stage == Terminal) return "terminal";
    return stage < names.size() ? names[stage] : names[0];
}

struct Record
{
    uint8_t stage = 0, kind = 0;
    uint32_t call = 0, frame = trace::NONE, group = trace::NONE;
    std::vector<uint8_t> payload;

    std::runtime_error error(const std::string& message) const
    {
        return std::runtime_error("call=" + std::to_string(call) + " " + stage_name(stage) + ": " + message);
    }
};

class PayloadReader
{
public:
    explicit PayloadReader(const Record& record) : record_(record) {}

    uint32_t integer() { return u32(take(4)); }
    uint64_t hash() { return u64(take(8)); }
    void skip(size_t size) { take(size); }
    uint8_t byte() { return *take(1); }
    bool boolean()
    {
        const uint8_t value = byte();
        if (value > 1) throw record_.error("invalid boolean");
        return value != 0;
    }
    double real()
    {
        const uint64_t bits = u64(take(8));
        double value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    V3D vector()
    {
        V3D value;
        for (int i = 0; i < 3; ++i) value[i] = real();
        return value;
    }
    void state(state_output& state)
    {
        state.pos = vector();
        state.rot = rotation();
        state.offset_R_L_I = rotation();
        state.offset_T_L_I = vector();
        state.vel = vector();
        state.omg = vector();
        state.acc = vector();
        state.gravity = vector();
        state.bg = vector();
        state.ba = vector();
    }
    void covariance(Covariance& cov)
    {
        for (int row = 0; row < cov.rows(); ++row)
            for (int column = 0; column < cov.cols(); ++column)
                cov(row, column) = real();
    }
    PointType world_point()
    {
        PointType point{};
        point.x = scalar();
        point.y = scalar();
        point.z = scalar();
        point.intensity = scalar();
        return point;
    }
    void cloud(PointCloudXYZI& cloud)
    {
        const size_t size = integer();
        if (size > remaining() / 20) throw record_.error("point count exceeds replay payload");
        cloud.resize(size);
        for (auto& point : cloud)
        {
            point = world_point();
            point.curvature = scalar();
        }
    }
    size_t remaining() const { return record_.payload.size() - position_; }
    void finish() const
    {
        if (remaining()) throw record_.error("surplus replay input bytes");
    }

private:
    const Record& record_;
    size_t position_ = 0;

    const uint8_t* take(size_t size)
    {
        if (size > remaining()) throw record_.error("truncated replay input");
        const auto* bytes = record_.payload.data() + position_;
        position_ += size;
        return bytes;
    }
    float scalar()
    {
        const uint32_t bits = integer();
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    M3D rotation()
    {
        M3D value;
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                value(row, column) = real();
        return value;
    }
};

class TraceReader
{
public:
    TraceReader(const std::string& path, uint8_t through) :
        input_(path, std::ios::binary), through_(through)
    {
        if (!input_) throw std::runtime_error("cannot open trace: " + path);
        input_.seekg(0, std::ios::end);
        end_ = input_.tellg();
        input_.seekg(0);
        read_header();
    }

    const trace::Header& header() const { return header_; }
    const Record& current() const { return record_; }

    void advance()
    {
        std::array<uint8_t, 18> fields;
        while (true)
        {
            if (!input_.read(reinterpret_cast<char*>(fields.data()), fields.size()))
            {
                if (input_.gcount() == 0 && input_.eof())
                    throw std::runtime_error("missing trace terminal record");
                throw std::runtime_error("truncated trace record header");
            }
            record_.stage = fields[0];
            record_.kind = fields[1];
            record_.call = u32(fields.data() + 2);
            record_.frame = u32(fields.data() + 6);
            record_.group = u32(fields.data() + 10);
            const uint32_t size = u32(fields.data() + 14);
            if (record_.call != count_) throw record_.error("trace call is not contiguous from zero");
            if (record_.stage != Terminal &&
                (record_.stage == 0 || record_.stage > 15 || record_.call == trace::NONE))
                throw record_.error("invalid trace record framing");
            check_kind_and_pair();
            if (record_.stage == Terminal)
            {
                read_terminal(size);
                return;
            }
            ++count_;

            // Later stages are traversed without retaining their payloads.
            const bool stage_input = record_.stage <= through_ || (through_ == S4g && record_.stage == S7);
            if (stage_input ||
                (record_.stage == S3a && record_.kind == Out) ||
                (record_.stage == S4g && record_.kind == In))
            {
                const bool small_payload = record_.stage <= S1b || !stage_input;
                if (small_payload ? size > 82 : end_ - input_.tellg() < size)
                    throw record_.error("invalid replay payload length");
                record_.payload.resize(size);
                if (size && !input_.read(reinterpret_cast<char*>(record_.payload.data()), size))
                    throw record_.error("truncated trace payload");
                return;
            }
            if (size)
            {
                input_.ignore(size);
                if (input_.gcount() != size || input_.bad())
                    throw record_.error("truncated trace payload");
            }
        }
    }

    void compare(uint8_t stage, uint8_t kind, uint32_t frame, uint32_t group, const trace::Bytes& actual) const
    {
        if (record_.stage != stage)
            throw record_.error(std::string("replayed ") + stage_name(stage) + " instead");
        if (record_.kind != kind || record_.frame != frame || record_.group != group)
            throw record_.error("replayed record identifiers differ");
        if (actual.data != record_.payload)
        {
            const auto mismatch = std::mismatch(actual.data.begin(), actual.data.end(),
                                                record_.payload.begin(), record_.payload.end());
            throw record_.error("replayed payload differs at byte " +
                                std::to_string(mismatch.first - actual.data.begin()));
        }
        if (stage == S1b)
        {
            const auto* data = actual.data.data();
            if (is_nan_f64(data + 8) || is_nan_f64(data + 16))
                throw record_.error("NaN in LiDAR time");
            if (data[25])
                for (size_t offset = 26; offset < 58; offset += 8)
                    if (is_nan_f64(data + offset))
                        throw record_.error("NaN in initial gravity");
        }
    }

private:
    std::ifstream input_;
    const uint8_t through_;
    std::streampos end_;
    trace::Header header_;
    Record record_;
    uint32_t count_ = 0;
    uint8_t pending_stage_ = 0;
    uint32_t pending_frame_ = trace::NONE, pending_group_ = trace::NONE;

    void check_kind_and_pair()
    {
        const auto stage = record_.stage;
        const auto kind = record_.kind;
        const bool event_stage = stage == S1a || stage == S1b || stage == S9 || stage == Terminal;
        if (event_stage ? kind != Event : (stage == S2a ? kind != Out : kind != In && kind != Out))
            throw record_.error("invalid kind for trace stage");

        // A missing half of one of these pairs would discard recorded replay state.
        if (pending_stage_)
        {
            if (stage != pending_stage_ || kind != Out || record_.frame != pending_frame_ ||
                record_.group != pending_group_)
                throw record_.error("expected the matching OUT for " + std::string(stage_name(pending_stage_)));
            pending_stage_ = 0;
        }
        else if (stage == S3a || stage == S4g || (through_ >= S4g && stage >= S0 && stage <= S7))
        {
            if (kind != In) throw record_.error("OUT without matching IN");
            pending_stage_ = stage;
            pending_frame_ = record_.frame;
            pending_group_ = record_.group;
        }
    }

    void read_exact(void* bytes, size_t size)
    {
        if (size && !input_.read(static_cast<char*>(bytes), size))
            throw std::runtime_error("truncated trace header");
    }

    uint32_t read_u32()
    {
        std::array<uint8_t, 4> bytes;
        read_exact(bytes.data(), bytes.size());
        return u32(bytes.data());
    }

    uint8_t read_u8()
    {
        uint8_t byte;
        read_exact(&byte, 1);
        return byte;
    }

    std::string read_string()
    {
        const uint32_t size = read_u32();
        if (end_ - input_.tellg() < size) throw std::runtime_error("truncated trace header string");
        std::string value(size, '\0');
        if (size) read_exact(&value[0], size);
        return value;
    }

    std::string read_digest()
    {
        std::array<uint8_t, SHA256_DIGEST_LENGTH> bytes;
        read_exact(bytes.data(), bytes.size());
        return hex(bytes.data(), bytes.size());
    }

    void read_header()
    {
        std::array<char, 8> magic;
        read_exact(magic.data(), magic.size());
        if (std::string(magic.data(), magic.size()) != std::string("PLTRACE\0", 8) || read_u32() != 6)
            throw std::runtime_error("bad PLTRACE v6 header");
        header_.mode = read_u8();
        header_.writer = read_u8();
        if (header_.mode != 0 || header_.writer != 0)
            throw std::runtime_error("replay requires a full B trace");
        header_.commit = read_string();
        const uint8_t dirty = read_u8();
        if (dirty > 1) throw std::runtime_error("invalid trace dirty flag");
        header_.dirty = dirty;
        header_.build = read_string();
        header_.compiler = read_string();
        header_.image = read_string();
        header_.threads = read_string();
        header_.cpu = read_string();
        header_.config_sha256 = read_digest();
        header_.input_sha256 = read_digest();
        header_.interval = read_u32();
        header_.first = read_u32();
        header_.validate();
    }

    void read_terminal(uint32_t size)
    {
        if (record_.kind != Event || record_.frame != trace::NONE ||
            record_.group != trace::NONE || size != 5)
            throw record_.error("invalid trace terminal framing");
        std::array<uint8_t, 5> payload;
        if (!input_.read(reinterpret_cast<char*>(payload.data()), payload.size()))
            throw record_.error("truncated trace terminal payload");
        if (payload[0] != 0 || record_.call == trace::NONE)
            throw record_.error("replay requires a normally completed trace");
        if (u32(payload.data() + 1) != count_) throw record_.error("trace terminal count mismatch");
        if (input_.peek() != std::char_traits<char>::eof() || input_.bad())
            throw record_.error("bytes after trace terminal");
    }
};

template<class Message, class Callback>
void deliver(Message msg, uint32_t sequence, Callback callback)
{
    msg->header.seq = sequence;
    callback(msg);
}

using AcceptedImus = std::vector<sensor_msgs::Imu::Ptr>;

AcceptedImus::const_iterator find_imu(const AcceptedImus& accepted, uint32_t rec, const Record& at)
{
    const auto it = std::lower_bound(accepted.begin(), accepted.end(), rec,
        [](const sensor_msgs::Imu::Ptr& msg, uint32_t value) {
            return trace::rec_from_seq(msg->header.seq) < value;
        });
    if (it == accepted.end() || trace::rec_from_seq((*it)->header.seq) != rec)
        throw at.error("queue references an IMU that has not been accepted: rec=" + std::to_string(rec));
    return it;
}

class RecordedFrontend
{
public:
    void remember(const Record& record)
    {
        PayloadReader input(record);
        if (record.stage == S1a)
        {
            const uint32_t rec = input.integer();
            const auto type = input.byte();
            const auto result = input.byte();
            if (type != 0 || result != 0) return;
            sensor_msgs::Imu::Ptr imu(new sensor_msgs::Imu());
            imu->header.seq = rec + 1;
            imu->header.stamp.sec = input.integer();
            imu->header.stamp.nsec = input.integer();
            const V3D angular = input.vector();
            const V3D linear = input.vector();
            imu->angular_velocity.x = angular.x();
            imu->angular_velocity.y = angular.y();
            imu->angular_velocity.z = angular.z();
            imu->linear_acceleration.x = linear.x();
            imu->linear_acceleration.y = linear.y();
            imu->linear_acceleration.z = linear.z();
            input.finish();
            imus_.push_back(imu);
        }
        else if (record.stage == S2a)
        {
            const uint32_t rec = input.integer();
            PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
            input.cloud(*cloud);
            // Only nonempty scans enter the sync queue. S2a's source indices
            // have been compared and are unused by the voxel filter.
            if (!cloud->empty()) pending_lidar_.emplace_back(rec, std::move(cloud));
        }
        else if (record.stage == S1b)
        {
            const uint32_t rec = input.integer();
            input.integer(); // Trigger record
            input.real();    // LiDAR begin
            lidar_end_ = input.real();
            initializing_ = input.boolean();
            needs_init_ = initializing_;
            if (pending_lidar_.empty() || pending_lidar_.front().first != rec)
                throw record.error("LiDAR rec does not match the next recorded S2a cloud");
            frame_lidar_ = std::move(pending_lidar_.front().second);
            pending_lidar_.pop_front();
        }
        else if (record.stage == S3a && record.kind == Out)
        {
            // The last byte is imu_need_init_ in the matched S3a OUT.
            needs_init_ = record.payload.back() != 0;
        }
    }

    void restore_voxel_input(PointCloudXYZI& cloud)
    {
        if (needs_init_) cloud.clear();
        else cloud = std::move(*frame_lidar_);
        frame_lidar_.reset();
    }

    void remember_map_points(const Record& record, size_t point_count)
    {
        // S3c OUT has one PW per current point, then the created flag.
        // A completed insertion has no further accumulation frames.
        if (record.payload.at(point_count * 16))
        {
            map_points_.clear();
            return;
        }
        PayloadReader input(record);
        for (size_t i = 0; i < point_count; ++i)
            map_points_.push_back(input.world_point());
        input.boolean();
        input.finish();
    }

    bool initializing() const { return initializing_; }
    bool needs_init() const { return needs_init_; }
    double lidar_end() const { return lidar_end_; }
    const AcceptedImus& imus() const { return imus_; }
    const PointVector& map_points() const { return map_points_; }

private:
    AcceptedImus imus_;
    std::deque<std::pair<uint32_t, PointCloudXYZI::Ptr>> pending_lidar_;
    PointCloudXYZI::Ptr frame_lidar_;
    PointVector map_points_;
    double lidar_end_ = 0;
    bool initializing_ = false;
    bool needs_init_ = false;
};

void restore_queue(PayloadReader& input, const AcceptedImus& accepted, const Record& record)
{
    const uint32_t last = input.integer();
    const uint32_t next = input.integer();
    const uint32_t front = input.integer();
    const uint32_t count = input.integer();
    if ((front == trace::NONE) != (count == 0)) throw record.error("queue front/count mismatch");

    imu_last = last == trace::NONE ? sensor_msgs::Imu{} : **find_imu(accepted, last, record);
    imu_next = next == trace::NONE ? sensor_msgs::Imu{} : **find_imu(accepted, next, record);
    imu_deque.clear();
    if (count)
    {
        const auto begin = find_imu(accepted, front, record);
        if (count > static_cast<uint64_t>(accepted.end() - begin))
            throw record.error("queue extends beyond accepted IMUs");
        imu_deque.assign(begin, begin + count);
    }
}

void append_queue(trace::Bytes& bytes)
{
    bytes.u32(trace::rec_from_seq(imu_last.header.seq));
    bytes.u32(trace::rec_from_seq(imu_next.header.seq));
    bytes.u32(imu_deque.empty() ? trace::NONE : trace::rec_from_seq(imu_deque.front()->header.seq));
    bytes.u32(imu_deque.size());
}

void restore_frame(TraceReader& reference, uint32_t frame, const AcceptedImus& accepted,
                   bool expect_imu_init)
{
    // The compared S1b already left the correct queue for a frame without groups.
    // Each S4g IN replaces the snapshot. Restore only the last one in the frame.
    Record last_group;
    bool seen_imu_init = false;
    while (reference.current().stage == S3a || reference.current().stage == S4g)
    {
        const auto& record = reference.current();
        if (record.frame != frame) throw record.error("state belongs to a different frame");
        if (record.stage == S3a)
        {
            if (!expect_imu_init || seen_imu_init || last_group.stage || record.group != trace::NONE ||
                record.payload.size() != 54 || record.payload.back() > 1)
                throw record.error("invalid S3a OUT initialization state");
            seen_imu_init = true;
            p_imu->imu_need_init_ = record.payload.back() != 0;
        }
        else
        {
            if (record.group == trace::NONE || record.payload.size() != 48)
                throw record.error("invalid S4g IN queue snapshot");
            last_group = record;
        }
        reference.advance();
    }
    if (expect_imu_init && !seen_imu_init)
        throw reference.current().error("missing S3a OUT for frame " + std::to_string(frame));
    if (!last_group.stage) return;

    PayloadReader input(last_group);
    input.skip(32);
    restore_queue(input, accepted, last_group);
}

const Record& stage_record(const TraceReader& reference, uint32_t frame, uint8_t stage,
                           uint8_t kind, uint32_t group = trace::NONE)
{
    const auto& record = reference.current();
    if (record.stage != stage || record.kind != kind || record.frame != frame || record.group != group)
        throw record.error("expected " + std::string(stage_name(stage)) + (kind == In ? " IN" : " OUT") + " for frame " +
                           std::to_string(frame));
    return record;
}

void replay_imu_initialization(const TraceReader& reference, uint32_t frame,
                               const AcceptedImus& recorded_imus)
{
    const auto& record = stage_record(reference, frame, S3a, In);
    PayloadReader input(record);
    const bool first = input.boolean();
    const uint32_t iterations = input.integer();
    const V3D mean_acc = input.vector();
    const V3D mean_gyr = input.vector();
    const uint32_t count = input.integer();
    const uint32_t limit = std::numeric_limits<int>::max();
    if (!iterations || iterations > limit || (!first && count > limit - iterations) ||
        !count || count >= limit || count != input.remaining() / 4)
        throw record.error("invalid IMU initialization counts");

    MeasureGroup measures;
    for (uint32_t i = 0; i < count; ++i)
        measures.imu.push_back(*find_imu(recorded_imus, input.integer(), record));
    input.finish();
    p_imu->restore_initialization(first, static_cast<int>(iterations), mean_acc, mean_gyr);
    // Process writes the actual S3a IN/OUT to the replay observer.
    p_imu->Process(measures, feats_undistort);
}

void replay_attitude(const TraceReader& reference, uint32_t frame)
{
    const auto& record = stage_record(reference, frame, S3b, In);
    PayloadReader input(record);
    p_imu->mean_acc = input.vector();
    G_m_s2 = input.real();
    input.state(kf_output.x_);
    // The covariance itself is the initial P; the input records its hash.
    input.integer();
    input.integer();
    input.finish();
    auto initial_covariance = get_P_init_output();
    kf_output.change_P(initial_covariance);
    g_trace->record(S3b, In, frame, trace::NONE,
        trace::payload_s3b_in(p_imu->mean_acc, G_m_s2, kf_output.x_, kf_output.get_P()));
    uint8_t branch;
    init_attitude(&branch);
    g_trace->record(S3b, Out, frame, trace::NONE,
        trace::payload_s3b_out(branch, kf_output.x_, kf_output.get_P(), true));
}

class ReplayOutput : public MappingOutput
{
    void odometry(const nav_msgs::Odometry&) override {}
    void path(const nav_msgs::Path&) override {}
    void cloud_registered(const sensor_msgs::PointCloud2&) override {}
    void cloud_registered_body(const sensor_msgs::PointCloud2&) override {}
    void laser_map(const sensor_msgs::PointCloud2&) override {}
};

void replay_initial_map(const TraceReader& reference, uint32_t frame, const PointVector& recorded_points,
                        MappingOutput& output)
{
    const auto& record = stage_record(reference, frame, S3c, In);
    PayloadReader input(record);
    input.state(kf_output.x_);
    input.cloud(*feats_undistort);
    if (input.integer() != recorded_points.size())
        throw record.error("initial map accumulation count differs");
    input.finish();
    init_feats_world->points = recorded_points;
    g_trace->record(S3c, In, frame, trace::NONE,
        trace::payload_s3c_in(kf_output.x_, *feats_undistort, init_feats_world->size()));
    const uint32_t first_pid = ivox_->next_pid();
    trace::EvictedCells evicted;
    init_map_frame(output, &evicted);
    g_trace->record(S3c, Out, frame, trace::NONE,
        trace::payload_s3c_out(*feats_down_world, init_map, first_pid,
            init_map ? ivox_->next_pid() - first_pid : 0, evicted,
            init_map ? trace::hash_map(*ivox_) : 0));
}

bool replay_frontend_frame(const TraceReader& reference, uint32_t frame, RecordedFrontend& recorded,
                           bool expect_imu_init, MappingOutput& output)
{
    if (expect_imu_init) replay_imu_initialization(reference, frame, recorded.imus());

    recorded.restore_voxel_input(*feats_undistort);
    std::vector<uint32_t> assignment;
    g_trace->record(S2b, In, frame, trace::NONE, trace::payload_s2b_in(*feats_undistort));
    downsample_frame(&assignment);
    g_trace->record(S2b, Out, frame, trace::NONE,
        trace::payload_s2b_out(*feats_down_body, time_seq, assignment));

    if (recorded.initializing())
    {
        if (recorded.needs_init()) return false;
        replay_attitude(reference, frame);
    }
    if (init_map) return true;
    replay_initial_map(reference, frame, recorded.map_points(), output);
    return false;
}

Covariance covariance_probe()
{
    Covariance result;
    for (int row = 0; row < result.rows(); ++row)
    {
        result(row, row) = row + 1;
        for (int column = 0; column < row; ++column)
            result(row, column) = result(column, row) = (row * result.cols() + column + 1) / 32768.0;
    }
    return result;
}

class RecordedPrediction
{
public:
    RecordedPrediction(const state_output& initial, bool use_chain) : state_(initial), use_chain_(use_chain) {}

    void remember(const Record& record)
    {
        PayloadReader input(record);
        if (record.stage == S1b && record.frame == 0)
        {
            input.skip(25); // LiDAR/trigger recs, LiDAR times, and initialization flag
            if (!input.boolean()) throw record.error("missing initial gravity norm");
            gravity_norm_ = input.real();
        }
        else if (record.stage == S3b && record.kind == Out)
        {
            input.byte();
            input.state(state_);
            input.covariance(covariance_);
            have_covariance_ = true;
        }
        else if (record.kind == Out && record.stage >= S4i && record.stage <= S4g)
        {
            input.skip(record.stage == S6 ? 54 : 16);
            if (record.stage == S4i || record.stage == S4g) input.state(state_);
            else
            {
                read_state_and_hashes(input);
                input.covariance(covariance_);
                have_covariance_ = true;
            }
        }
    }

    void remember_lidar_update(PayloadReader& input, bool selected)
    {
        read_state_and_hashes(input);
        input.boolean(); // State nonfinite flag
        covariance_bad_ = input.boolean();
        have_covariance_ = selected;
        if (selected) input.covariance(covariance_);
    }

    void restore_state() { kf_output.change_x(state_); }

    void restore_covariance()
    {
        if (have_covariance_) kf_output.change_P(covariance_);
        else if (!use_chain_) kf_output.change_P(probe_);
    }

    bool chaining() const { return use_chain_ && !have_covariance_; }

    bool compare(const TraceReader& reference, uint8_t stage, uint8_t kind, uint32_t frame,
                 uint32_t group, const trace::Bytes& actual) const
    {
        if (use_chain_ || have_covariance_ || (stage != S4i && stage != S4g))
        {
            reference.compare(stage, kind, frame, group, actual);
            return false;
        }

        // When S7 omits P, compare the state and times normally and check that
        // S4 preserves the probe bitwise. The recorded P hash and flag must
        // agree with the preceding recorded update.
        const size_t hash_offset = kind == In ? 8 : 16 + StateBytes + 8;
        if (u64(actual.data.data() + hash_offset) != probe_hash_ ||
            (kind == Out && (actual.data.back() ||
             std::memcmp(kf_output.get_P().data(), probe_.data(), CovarianceBytes) != 0)))
            throw reference.current().error("state prediction changed the covariance probe");
        trace::Bytes normalized = actual;
        trace::Bytes hash;
        hash.H(covariance_hash_);
        std::copy(hash.data.begin(), hash.data.end(), normalized.data.begin() + hash_offset);
        if (kind == Out) normalized.data.back() = covariance_bad_;
        reference.compare(stage, kind, frame, group, normalized);
        return true;
    }

    double gravity_norm() const { return gravity_norm_; }

private:
    void read_state_and_hashes(PayloadReader& input)
    {
        input.state(state_);
        input.hash(); // The next stage compares the hash of the restored state.
        covariance_hash_ = input.hash();
    }

    state_output state_;
    Covariance covariance_;
    Covariance probe_ = covariance_probe();
    const uint64_t probe_hash_ = trace::hash_cov(probe_);
    uint64_t covariance_hash_ = 0;
    double gravity_norm_ = 0;
    bool covariance_bad_ = false;
    bool have_covariance_ = false;
    const bool use_chain_;
};

void replay_group_begin(TraceReader& reference, uint32_t frame, uint32_t group,
                        const AcceptedImus& imus, trace::Writer* output_writer)
{
    const auto& record = stage_record(reference, frame, S0, In, group);
    PayloadReader input(record);
    is_first_frame = input.boolean();
    idx = static_cast<int32_t>(input.integer());
    if (input.integer() != group) throw record.error("S0 k/group mismatch");
    k = group;
    time_current = input.real();
    time_predict_last_const = input.real();
    time_update_last = input.real();
    restore_queue(input, imus, record);
    input.finish();
    // An exhausted queue cannot supply the first-frame preparation loop.
    if (is_first_frame && imu_deque.empty() && time_current > imu_next.header.stamp.toSec())
        throw record.error("missing IMU queue for first group");
    if (output_writer)
    {
        trace::Bytes inlet;
        inlet.data = record.payload;
        output_writer->record(S0, In, frame, group, inlet);
    }
    reference.advance();

    bool imu_upda_cov = false;
    group_begin(imu_upda_cov);
    if (!imu_deque.empty()) advance_imu_queue();
    trace::Bytes result;
    append_queue(result);
    result.f64(time_predict_last_const);
    result.f64(time_update_last);
    g_trace->record(S0, Out, frame, group, result);
}

void replay_imu_update(TraceReader& reference, uint32_t frame, uint32_t group,
                       RecordedPrediction& recorded)
{
    const auto& record = stage_record(reference, frame, S6, In, group);
    PayloadReader input(record);
    input.skip(16); // Verify state and covariance hashes through the observer.
    angvel_avr = input.vector();
    acc_avr = input.vector();
    input.finish();
    recorded.restore_state();
    recorded.restore_covariance();
    G_m_s2 = recorded.gravity_norm();

    trace::Bytes inlet;
    inlet.H(trace::hash_state(kf_output.x_));
    inlet.H(trace::hash_cov(kf_output.get_P()));
    inlet.V3(angvel_avr);
    inlet.V3(acc_avr);
    g_trace->record(S6, In, frame, group, inlet);
    bool saturation[6];
    Eigen::Matrix<double, 6, 1> residual;
    kf_output.update_iterated_dyn_share_IMU(saturation, &residual);
    trace::Bytes result;
    for (bool saturated : saturation) result.B(saturated);
    for (int i = 0; i < residual.size(); ++i) result.f64(residual[i]);
    trace::append_state_cov(result, kf_output.x_, kf_output.get_P(), true, true);
    g_trace->record(S6, Out, frame, group, result);
}

void replay_to_imu(TraceReader& reference, uint32_t frame, uint32_t group,
                   const AcceptedImus& imus, RecordedPrediction& recorded)
{
    const auto& record = stage_record(reference, frame, S4i, In, group);
    PayloadReader input(record);
    input.skip(16);
    time_predict_last_const = input.real();
    imu_next = **find_imu(imus, input.integer(), record);
    input.real(); // The shared prediction writes the time from the restored message.
    input.finish();
    recorded.restore_state();
    recorded.restore_covariance();
    predict_state_to_imu();

    if (reference.current().stage != S5) return;

    const auto& covariance_record = stage_record(reference, frame, S5, In, group);
    PayloadReader covariance_input(covariance_record);
    covariance_input.skip(16);
    Covariance covariance;
    covariance_input.covariance(covariance);
    imu_next = **find_imu(imus, covariance_input.integer(), covariance_record);
    covariance_input.real();
    time_update_last = covariance_input.real();
    covariance_input.finish();
    recorded.restore_state();
    kf_output.change_P(covariance);
    if (!predict_cov_to_imu()) throw covariance_record.error("recorded S5 does not predict covariance");
    replay_imu_update(reference, frame, group, recorded);
}

void replay_to_group(TraceReader& reference, uint32_t frame, uint32_t group,
                     const AcceptedImus& imus, RecordedPrediction& recorded)
{
    const auto& record = stage_record(reference, frame, S4g, In, group);
    PayloadReader input(record);
    input.skip(16);
    time_predict_last_const = input.real();
    time_current = input.real();
    restore_queue(input, imus, record);
    input.finish();
    recorded.restore_state();
    recorded.restore_covariance();
    predict_state_to_group();
}

void remember_lidar_result(const Record& outlet, uint32_t points, bool selected,
                           RecordedPrediction& recorded, PointType* world = nullptr)
{
    PayloadReader result(outlet);
    if (result.boolean() != selected) throw outlet.error("S7 covariance selection differs from IN");
    result.skip(6); // valid, branch, effective point count
    for (uint32_t i = 0; i < points; ++i)
    {
        result.skip(12); // PQ
        const uint8_t neighbors = result.byte();
        if (neighbors > 5) throw outlet.error("invalid S7 neighbor count");
        result.skip(neighbors * 12); // NEAR identifiers and distances
        if (result.boolean()) result.skip(8); // next candidate distance
        if (result.boolean()) result.skip(8); // outside candidate distance
        if (result.boolean())
        {
            const bool plane = result.boolean();
            result.skip(20); // plane coefficients and residual
            if (plane) result.skip(4); // pd2
        }
        result.boolean(); // accepted
    }
    if (world)
        for (uint32_t i = 0; i < points; ++i) world[i] = result.world_point();
    else result.skip(points * size_t{16}); // PW
    recorded.remember_lidar_update(result, selected);
    if (selected)
    {
        const size_t residual_rows = result.integer();
        result.skip(residual_rows * 8);
        const size_t jacobian_rows = result.integer();
        result.skip(jacobian_rows * 12 * 8);
    }
    result.finish();
}

void read_lidar_update(TraceReader& reference, uint32_t frame, uint32_t group,
                       uint32_t points, RecordedPrediction& recorded)
{
    const auto& inlet = stage_record(reference, frame, S7, In, group);
    PayloadReader input(inlet);
    input.skip(20); // s7 and the state and covariance hashes
    const bool selected = input.boolean();
    if (selected) input.skip(CovarianceBytes);
    input.skip(8); // idx and k
    if (input.integer() != points) throw inlet.error("S7 point count differs from S2b group size");
    input.skip(8); // point hash
    if (input.boolean()) input.skip(8); // map hash
    input.finish();
    reference.advance();
    remember_lidar_result(stage_record(reference, frame, S7, Out, group), points, selected, recorded);
    reference.advance();
}

void prepare_lidar_groups(const Record& record)
{
    // S2b OUT has already been checked byte for byte before restoring its points.
    PayloadReader input(record);
    input.cloud(*feats_down_body);
    const size_t points = feats_down_body->size();
    if (points == 0) throw record.error("empty S2b output requires BL-017 stop before S0");
    if (points > sizeof(point_selected_surf) / sizeof(point_selected_surf[0]))
        throw record.error("too many LiDAR points for the observation model");
    const size_t groups = input.integer();
    time_seq.resize(groups);
    for (auto& count : time_seq) count = input.integer();
    feats_down_world->resize(points);
    Nearest_Points.resize(points);
    pbody_list.resize(points);
    crossmat_list.resize(points);
    effct_feat_num = 0;
    for (size_t i = 0; i < points; ++i)
    {
        const auto& point = feats_down_body->points[i];
        pbody_list[i] = V3D(point.x, point.y, point.z);
        if (!extrinsic_est_en)
        {
            const V3D in_imu = Lidar_R_wrt_IMU * pbody_list[i] + Lidar_T_wrt_IMU;
            crossmat_list[i] << SKEW_SYM_MATRX(in_imu);
        }
    }
}

void replay_lidar_update(TraceReader& reference, uint32_t frame, uint32_t group,
                         int first_point, RecordedPrediction& recorded, bool write_mode)
{
    const auto& record = stage_record(reference, frame, S7, In, group);
    PayloadReader input(record);
    input.skip(20);
    const bool selected = input.boolean();
    if (selected)
    {
        Covariance covariance;
        input.covariance(covariance);
        kf_output.change_P(covariance);
    }
    else recorded.restore_covariance();
    const uint32_t point_count = time_seq[group];
    if (input.integer() != static_cast<uint32_t>(first_point - 1) || input.integer() != group ||
        input.integer() != point_count)
        throw record.error("S7 group range differs from S2b OUT");
    idx = first_point - 1;
    k = group;
    recorded.restore_state();

    const uint32_t sequence = g_trace->next_s7();
    trace::Bytes inlet, covariance, points;
    covariance.data.reserve(CovarianceBytes);
    covariance.COV(kf_output.get_P());
    inlet.u32(sequence);
    inlet.H(trace::hash_state(kf_output.x_));
    inlet.H(trace::xxhash64(covariance.data.data(), covariance.data.size()));
    inlet.B(selected);
    if (selected) inlet.data.insert(inlet.data.end(), covariance.data.begin(), covariance.data.end());
    inlet.u32(idx);
    inlet.u32(group);
    inlet.u32(point_count);
    for (uint32_t i = 0; i < point_count; ++i) points.PL(feats_down_body->points[first_point + i]);
    inlet.H(trace::xxhash64(points.data.data(), points.data.size()));
    const bool first = group == 0;
    inlet.B(first);
    if (first) inlet.H(trace::hash_map(*ivox_));
    g_trace->record(S7, In, frame, group, inlet);

    trace::S7Observation observation;
    uint8_t branch = 2;
    Eigen::MatrixXd residual, jacobian;
    trace_s7_observation = &observation;
    const bool valid = kf_output.update_iterated_dyn_share_modified(&branch, &residual, &jacobian);
    trace_s7_observation = nullptr;
    if (valid) transform_group_points();
    const bool keep = write_mode ? selected
        : g_trace->s7_thinning().select(sequence, first, group + 1 == time_seq.size(),
            valid, branch, valid ? 0 : trace::s7_failure(observation.points));

    trace::Bytes result;
    result.B(keep);
    result.B(valid);
    result.u8(branch);
    result.u32(observation.effective);
    for (const auto& point : observation.points) trace::append_s7_point(result, point);
    for (uint32_t i = 0; i < point_count; ++i) result.PW(feats_down_world->points[first_point + i]);
    covariance.data.clear();
    covariance.COV(kf_output.get_P());
    result.STATE(kf_output.x_);
    result.H(trace::hash_state(kf_output.x_));
    result.H(trace::xxhash64(covariance.data.data(), covariance.data.size()));
    trace::append_state_cov(result, kf_output.x_, kf_output.get_P(), false, false);
    if (keep)
    {
        result.data.insert(result.data.end(), covariance.data.begin(), covariance.data.end());
        result.Z(residual);
        result.HX(jacobian);
    }
    g_trace->record(S7, Out, frame, group, result);
}

void replay_frame_output(uint32_t frame, double frame_end,
                         RecordedPrediction& recorded, MappingOutput& output)
{
    lidar_end_time = frame_end;
    recorded.restore_state();
    publish_odometry(output);

    const bool called = feats_down_body->size() > 4;
    g_trace->record(S8, In, frame, trace::NONE,
        trace::payload_s8_in(called, feats_down_world->points, Nearest_Points,
                             trace_nearest_pids, trace_nearest_values));
    if (!called) return;
    const uint32_t first_pid = ivox_->next_pid();
    std::vector<uint32_t> inserted;
    trace::EvictedCells evicted;
    MapIncremental(&inserted, &evicted);
    // Once matched, this insertion is also the recorded map history for S7
    // in the next frame, including iVox's own eviction and LRU order.
    g_trace->record(S8, Out, frame, trace::NONE,
        trace::payload_s8_out(inserted, first_pid, evicted, trace::hash_map(*ivox_)));
}

void replay_groups(TraceReader& reference, uint32_t frame, const AcceptedImus& imus,
                   RecordedPrediction& recorded, bool full, trace::Writer* output_writer)
{
    int first_point = 0;
    for (uint32_t group = 0; group < time_seq.size(); ++group)
    {
        replay_group_begin(reference, frame, group, imus, output_writer);
        while (reference.current().stage == S4i)
            replay_to_imu(reference, frame, group, imus, recorded);
        replay_to_group(reference, frame, group, imus, recorded);
        if (full) replay_lidar_update(reference, frame, group, first_point, recorded, output_writer != nullptr);
        else read_lidar_update(reference, frame, group, time_seq[group], recorded);
        first_point += time_seq[group];
    }
}

void replay(const std::string& plin, const std::string& config, TraceReader& reference,
            uint8_t through, const std::string& write_path)
{
    const bool through_s3c = through >= S3c;
    const bool through_s6 = through >= S4g;
    const bool full = through == S8;
    const auto& header = reference.header();
    const char* threads = std::getenv("OMP_NUM_THREADS");
    if (!threads || header.threads.empty() || header.threads[0] == '0' ||
        header.threads.find_first_not_of("0123456789") != std::string::npos || header.threads != threads)
        throw std::runtime_error("OMP_NUM_THREADS must be a positive decimal integer and match the trace");
    if (sha256(config) != header.config_sha256) throw std::runtime_error("config SHA256 mismatch");
    if (sha256(plin) != header.input_sha256) throw std::runtime_error("input SHA256 mismatch");

    YamlParamSource params(config);
    readParameters(params);
    if (cut_frame_init || con_frame || !imu_en || use_imu_as_input || !space_down_sample ||
        publish_odometry_without_downsample || (lidar_type != AVIA && lidar_type != OUST64))
        throw std::runtime_error("config is outside the supported trace mode");
    if (through_s6 && !prop_at_freq_of_imu)
        throw std::runtime_error("group replay requires prop_at_freq_of_imu=true");
    mapping_init();
    InputReader input(plin);
    AcceptedImus accepted;
    RecordedFrontend recorded;
    RecordedPrediction prediction(kf_output.x_, full);
    std::vector<uint32_t> source_indices;
    std::array<uint32_t, S8 + 1> counts{};
    std::array<uint32_t, S4g + 1> probe_counts{};
    std::array<uint32_t, S7 + 1> chain_counts{};
    uint32_t map_inputs = 0;
    ReplayOutput output;
    std::unique_ptr<trace::Writer> output_writer;
    if (!write_path.empty())
    {
        trace::Header out_header = header;
        out_header.dirty = true;
        output_writer.reset(new trace::Writer(write_path, out_header));
    }
    p_pre->source_indices = &source_indices;
    reference.advance();
    g_trace.reset(new trace::Writer(header, [&](uint8_t stage, uint8_t kind, uint32_t frame,
                                               uint32_t group, const trace::Bytes& bytes) {
        if (stage > through) return;
        bool used_probe = false;
        if (output_writer)
        {
            const auto& expected = reference.current();
            if (expected.stage != stage || expected.kind != kind ||
                expected.frame != frame || expected.group != group)
                throw expected.error("replay write record identity differs from reference");
            output_writer->record(stage, kind, frame, group, bytes);
        }
        else if (through_s6) used_probe = prediction.compare(reference, stage, kind, frame, group, bytes);
        else reference.compare(stage, kind, frame, group, bytes);
        if (through_s3c && stage <= S3c) recorded.remember(reference.current());
        if (full && init_map && stage == S2b && kind == Out) prepare_lidar_groups(reference.current());
        if (through_s6 && (stage == S1b || stage >= S3b)) prediction.remember(reference.current());
        if (stage == S8 && kind == In) ++map_inputs;
        if (kind == Out || stage == S9)
        {
            ++counts[stage];
            if (used_probe) ++probe_counts[stage];
            if (((stage == S4i || stage == S4g) && prediction.chaining()) ||
                (stage == S7 && reference.current().payload.front() == 0)) ++chain_counts[stage];
            if (stage == S3c)
                recorded.remember_map_points(reference.current(), feats_down_world->size());
            if (stage == S7)
            {
                // Feed S8 the recorded world points. The matched S7 neighbor
                // IDs identify the points just resolved in the rebuilt map.
                remember_lidar_result(reference.current(), time_seq[group],
                    reference.current().payload.front() != 0,
                    prediction, feats_down_world->points.data() + idx + 1);
            }
        }
        reference.advance();
    }));

    InputRecord record;
    uint32_t rec = 0, frames = 0;
    while (input.next(record))
    {
        g_trace->check_identifier(rec);
        g_trace->set_last_rec(rec);
        const uint32_t seq = rec + 1;
        if (record.kind == InputRecord::IMU)
        {
            const auto queue_size = imu_deque.size();
            deliver(to_imu(record), seq, imu_cbk);
            if (imu_deque.size() > queue_size) accepted.push_back(imu_deque.back());
        }
        else if (p_pre->lidar_type == AVIA)
            deliver(to_livox(record), seq, livox_pcl_cbk);
        else
            deliver(to_pointcloud2(record), seq, standard_pcl_cbk);
        ++rec;

        while (sync_packages(Measures))
        {
            if (frames == 0) first_frame_init();
            record_synced_frame(frames == 0);
            const bool expect_imu_init = p_imu->imu_need_init_ && !Measures.imu.empty();
            const bool has_groups = through_s3c &&
                replay_frontend_frame(reference, frames, recorded, expect_imu_init, output);
            if (through_s6 && has_groups)
            {
                replay_groups(reference, frames, recorded.imus(), prediction, full, output_writer.get());
                if (full) replay_frame_output(frames, recorded.lidar_end(), prediction, output);
            }
            if (!through_s6) restore_frame(reference, frames, accepted, !through_s3c && expect_imu_init);
            ++frames;
        }
    }
    if (reference.current().stage != Terminal)
        throw reference.current().error("replay ended before the recorded event");
    const char* verb = output_writer ? "written" : "matched";
    if (output_writer) output_writer->finish(0);
    g_trace->finish();
    g_trace.reset();
    p_pre->source_indices = nullptr;
    std::cout << "S1a=" << rec << " S1b=" << frames << ' ' << verb << '\n';
    if (through_s3c)
    {
        for (uint8_t stage = S2a; stage <= S3c; ++stage)
            std::cout << stage_name(stage) << '=' << counts[stage] << ' ';
        std::cout << verb << '\n';
    }
    if (through_s6)
    {
        for (uint8_t stage = S0; stage <= S4g; ++stage)
            std::cout << stage_name(stage) << '=' << counts[stage] - probe_counts[stage] << ' ';
        std::cout << (full ? std::string(verb) + "\n" : "matched with recorded inputs\n");
        if (!full)
            std::cout << "S4i=" << probe_counts[S4i] << " S4g=" << probe_counts[S4g]
                      << " checked with covariance probe and recorded hash/flag\n";
    }
    if (full)
    {
        std::cout << "S7=" << counts[S7] << " S8 IN=" << map_inputs << " S8 OUT=" << counts[S8]
                  << " S9=" << counts[S9] << ' ' << verb << '\n';
        std::cout << "S7 with recorded covariance=" << counts[S7] - chain_counts[S7]
                  << " S4i=" << chain_counts[S4i] << " S4g=" << chain_counts[S4g]
                  << " S7=" << chain_counts[S7] << ' ' << verb << " with chained covariance\n";
    }
}
} // namespace

int main(int argc, char** argv)
{
    uint8_t through = S1b;
    std::string write_path;
    bool ok = argc >= 4;
    for (int i = 4; ok && i < argc; ++i)
    {
        const std::string option(argv[i]);
        if (option == "--through-s3c" && through == S1b) through = S3c;
        else if (option == "--through-s6" && through == S1b) through = S4g;
        else if (option == "--through-s9" && through == S1b) through = S8;
        else if (option == "--write" && write_path.empty() && i + 1 < argc)
        {
            write_path = argv[++i];
            if (write_path.empty()) ok = false;
        }
        else ok = false;
    }
    if (!write_path.empty() && through != S8) ok = false;
    if (!ok)
    {
        std::cerr << "usage: pointlio_trace_replay <input.plin> <config.yaml> <trace.bin> [--through-s3c|--through-s6|--through-s9] [--write <out.bin>]\n"
                  << "Trace format: python3 -B tests/trace/trace_format.py check <trace.bin>\n"
                  << "Stage connections: python3 -B tests/trace/compare_trace.py j2 <trace.bin> --config <config.yaml>\n";
        return 2;
    }
    try
    {
        TraceReader reference(argv[3], through);
        replay(argv[1], argv[2], reference, through, write_path);
    }
    catch (const std::exception& error)
    {
        std::cerr << "pointlio_trace_replay: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
