// Replay S1a/S1b and optionally S2a through S3c from a PLIN and a full B trace.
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

namespace {
constexpr uint8_t S1a = 1, S1b = 2, S2a = 3, S2b = 4, S3a = 5, S3b = 6, S3c = 7,
                  S4g = 12, S9 = 14, Terminal = 255;
constexpr uint8_t In = 1, Out = 2, Event = 3;

uint32_t u32(const uint8_t* value)
{
    return uint32_t(value[0]) | (uint32_t(value[1]) << 8) |
           (uint32_t(value[2]) << 16) | (uint32_t(value[3]) << 24);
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
    uint8_t byte() { return *take(1); }
    bool boolean()
    {
        const uint8_t value = byte();
        if (value > 1) throw record_.error("invalid boolean");
        return value != 0;
    }
    double real()
    {
        const auto* bytes = take(8);
        const uint64_t bits = uint64_t(u32(bytes)) | (uint64_t(u32(bytes + 4)) << 32);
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
    TraceReader(const std::string& path, bool through_s3c) :
        input_(path, std::ios::binary), through_s3c_(through_s3c)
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
            const bool frontend = through_s3c_ && record_.stage >= S2a && record_.stage <= S3c;
            if (frontend || record_.stage == S1a || record_.stage == S1b ||
                (record_.stage == S3a && record_.kind == Out) ||
                (record_.stage == S4g && record_.kind == In))
            {
                if (frontend ? end_ - input_.tellg() < size : size > 82)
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
    const bool through_s3c_;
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
        else if (stage == S3a || stage == S4g)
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
            input.real();    // LiDAR end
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
    const AcceptedImus& imus() const { return imus_; }
    const PointVector& map_points() const { return map_points_; }

private:
    AcceptedImus imus_;
    std::deque<std::pair<uint32_t, PointCloudXYZI::Ptr>> pending_lidar_;
    PointCloudXYZI::Ptr frame_lidar_;
    PointVector map_points_;
    bool initializing_ = false;
    bool needs_init_ = false;
};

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

    const auto* queue = last_group.payload.data() + 32;
    const uint32_t last = u32(queue);
    const uint32_t next = u32(queue + 4);
    const uint32_t front = u32(queue + 8);
    const uint32_t count = u32(queue + 12);
    if ((front == trace::NONE) != (count == 0)) throw last_group.error("queue front/count mismatch");

    imu_last = last == trace::NONE ? sensor_msgs::Imu{} : **find_imu(accepted, last, last_group);
    imu_next = next == trace::NONE ? sensor_msgs::Imu{} : **find_imu(accepted, next, last_group);
    imu_deque.clear();
    if (count)
    {
        const auto begin = find_imu(accepted, front, last_group);
        if (count > static_cast<uint64_t>(accepted.end() - begin))
            throw last_group.error("queue extends beyond accepted IMUs");
        imu_deque.assign(begin, begin + count);
    }
}

const Record& stage_input(const TraceReader& reference, uint32_t frame, uint8_t stage)
{
    const auto& record = reference.current();
    if (record.stage != stage || record.kind != In ||
        record.frame != frame || record.group != trace::NONE)
        throw record.error("expected " + std::string(stage_name(stage)) + " IN for frame " +
                           std::to_string(frame));
    return record;
}

void replay_imu_initialization(const TraceReader& reference, uint32_t frame,
                               const AcceptedImus& recorded_imus)
{
    const auto& record = stage_input(reference, frame, S3a);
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
    const auto& record = stage_input(reference, frame, S3b);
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
    const auto& record = stage_input(reference, frame, S3c);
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

void replay_frontend_frame(const TraceReader& reference, uint32_t frame, RecordedFrontend& recorded,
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
        if (recorded.needs_init()) return;
        replay_attitude(reference, frame);
    }
    if (!init_map) replay_initial_map(reference, frame, recorded.map_points(), output);
}

void replay(const std::string& plin, const std::string& config, TraceReader& reference, bool through_s3c)
{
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
    mapping_init();
    InputReader input(plin);
    AcceptedImus accepted;
    RecordedFrontend recorded;
    std::vector<uint32_t> source_indices;
    std::array<uint32_t, S3c + 1> frontend_counts{};
    ReplayOutput output;
    p_pre->source_indices = &source_indices;
    reference.advance();
    g_trace.reset(new trace::Writer(header, [&](uint8_t stage, uint8_t kind, uint32_t frame,
                                               uint32_t group, const trace::Bytes& bytes) {
        const bool frontend = through_s3c && stage >= S2a && stage <= S3c;
        if (stage != S1a && stage != S1b && !frontend) return;
        reference.compare(stage, kind, frame, group, bytes);
        if (through_s3c) recorded.remember(reference.current());
        if (frontend && kind == Out)
        {
            ++frontend_counts[stage];
            if (stage == S3c)
                recorded.remember_map_points(reference.current(), feats_down_world->size());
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
            if (through_s3c) replay_frontend_frame(reference, frames, recorded, expect_imu_init, output);
            restore_frame(reference, frames, accepted, !through_s3c && expect_imu_init);
            ++frames;
        }
    }
    if (reference.current().stage != Terminal)
        throw reference.current().error("replay ended before the recorded event");
    g_trace->finish();
    g_trace.reset();
    p_pre->source_indices = nullptr;
    std::cout << "S1a=" << rec << " S1b=" << frames << " matched\n";
    if (through_s3c)
    {
        for (uint8_t stage = S2a; stage <= S3c; ++stage)
            std::cout << stage_name(stage) << '=' << frontend_counts[stage] << ' ';
        std::cout << "matched\n";
    }
}
} // namespace

int main(int argc, char** argv)
{
    const bool through_s3c = argc == 5 && std::string(argv[4]) == "--through-s3c";
    if (argc != 4 && !through_s3c)
    {
        std::cerr << "usage: pointlio_trace_replay <input.plin> <config.yaml> <trace.bin> [--through-s3c]\n";
        return 2;
    }
    try
    {
        TraceReader reference(argv[3], through_s3c);
        replay(argv[1], argv[2], reference, through_s3c);
    }
    catch (const std::exception& error)
    {
        std::cerr << "pointlio_trace_replay: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
