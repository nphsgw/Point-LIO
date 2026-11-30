// Replay S1a/S1b from a PLIN and a normally completed full B trace.
#include <algorithm>
#include <array>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <openssl/sha.h>

#include "harness_input.h"
#include "li_initialization.h"
#include "mapping_core.h"
#include "trace.h"
#include "yaml_params.h"

namespace {
constexpr uint8_t S1a = 1, S1b = 2, S3a = 5, S4g = 12, Terminal = 255;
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

class TraceReader
{
public:
    explicit TraceReader(const std::string& path) : input_(path, std::ios::binary)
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
            if (record_.stage == S1a || record_.stage == S1b ||
                (record_.stage == S3a && record_.kind == Out) ||
                (record_.stage == S4g && record_.kind == In))
            {
                if (size > 82) throw record_.error("invalid replay payload length");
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

    void compare(uint8_t stage, uint8_t kind, uint32_t frame, uint32_t group, const trace::Bytes& actual)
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
        advance();
    }

private:
    std::ifstream input_;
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
        const bool event_stage = stage == S1a || stage == S1b || stage == 14 || stage == Terminal;
        if (event_stage ? kind != Event : (stage == 3 ? kind != Out : kind != In && kind != Out))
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

void restore_frame(TraceReader& reference, uint32_t frame, const AcceptedImus& accepted)
{
    // The compared S1b already left the correct queue for a frame without groups.
    // Each S4g IN replaces the snapshot. Restore only the last one in the frame.
    const bool expect_imu_init = p_imu->imu_need_init_ && !Measures.imu.empty();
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

void replay(const std::string& plin, const std::string& config, TraceReader& reference)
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
    std::vector<uint32_t> source_indices;
    p_pre->source_indices = &source_indices;
    reference.advance();
    g_trace.reset(new trace::Writer(header, [&](uint8_t stage, uint8_t kind, uint32_t frame,
                                               uint32_t group, const trace::Bytes& bytes) {
        if (stage == S1a || stage == S1b) reference.compare(stage, kind, frame, group, bytes);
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
            restore_frame(reference, frames, accepted);
            ++frames;
        }
    }
    if (reference.current().stage != Terminal)
        throw reference.current().error("replay ended before the recorded event");
    g_trace->finish();
    g_trace.reset();
    p_pre->source_indices = nullptr;
    std::cout << "S1a=" << rec << " S1b=" << frames << " matched\n";
}
} // namespace

int main(int argc, char** argv)
{
    if (argc != 4)
    {
        std::cerr << "usage: pointlio_trace_replay <input.plin> <config.yaml> <trace.bin>\n";
        return 2;
    }
    try
    {
        TraceReader reference(argv[3]);
        replay(argv[1], argv[2], reference);
    }
    catch (const std::exception& error)
    {
        std::cerr << "pointlio_trace_replay: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
