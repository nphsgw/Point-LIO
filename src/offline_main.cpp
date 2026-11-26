// pointlio_offline: ハーネスの入力ファイルを読み、ROS を使わずに最後まで処理して、結果をファイルに書く。
// 使い方: pointlio_offline <入力ファイル> <正準設定 YAML> <出力ディレクトリ> [--dump-params <ファイル>] [--trace <full|divergence> <ファイル> --trace-... metadata]
//
// 送り込み(ハーネスのプラン §3.4): レコードを記録順に1件ずつ、ROS ノードと同じコールバックに渡し、
// 渡すたびに sync_packages が true を返す限り process_measures を呼ぶ。入力が尽きた時点で処理できないフレームは処理しない。
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <map>
#include <cstdlib>
#include "trace.h"
#include "harness_input.h"
#include "li_initialization.h"
#include "mapping_core.h"
#include "offline_output.h"
#include "yaml_params.h"

int main(int argc, char **argv)
{
    trace::Header trace_header;
    std::string trace_file, dump_file;
    try
    {
        if (argc < 4) throw std::invalid_argument("missing positional arguments");
        std::map<std::string,std::string> options;
        for (int i=4;i<argc;++i)
        {
            std::string key=argv[i];
            if (options.count(key)) throw std::invalid_argument("duplicate option: "+key);
            if (key=="--trace-no-thin") { options[key]="1"; continue; }
            if (key!="--dump-params" && key!="--trace" && key!="--trace-commit" && key!="--trace-dirty" &&
                key!="--trace-build" && key!="--trace-compiler" && key!="--trace-image" && key!="--trace-threads" &&
                key!="--trace-cpu" && key!="--trace-config-sha256" && key!="--trace-input-sha256")
                throw std::invalid_argument("unknown option: "+key);
            if (++i>=argc) throw std::invalid_argument("missing value: "+key);
            options[key]=argv[i];
            if (key=="--trace") {
                if (++i>=argc) throw std::invalid_argument("missing trace file");
                trace_file=argv[i];
                if (trace_file.empty()) throw std::invalid_argument("empty trace path");
            }
        }
        if (options.count("--dump-params")) {
            dump_file=options.at("--dump-params");
            if(dump_file.empty()) throw std::invalid_argument("empty --dump-params path");
        }
        if (!options.count("--trace")) {
            for (const auto& kv:options) if (kv.first!="--dump-params") throw std::invalid_argument("trace option without --trace");
        } else {
            auto required=[&](const std::string& name) {
                auto it=options.find("--trace-"+name);
                if(it==options.end()) throw std::invalid_argument("missing --trace-"+name);
                return it->second;
            };
            auto mode=options.at("--trace");
            if(mode!="full" && mode!="divergence") throw std::invalid_argument("invalid trace mode");
            trace_header.mode=mode=="full"?0:1;
            trace_header.commit=required("commit");
            auto dirty=required("dirty");
            if(dirty!="0" && dirty!="1") throw std::invalid_argument("invalid trace dirty flag");
            trace_header.dirty=dirty=="1";
            trace_header.build=required("build"); trace_header.compiler=required("compiler");
            trace_header.image=required("image"); trace_header.threads=required("threads"); trace_header.cpu=required("cpu");
            trace_header.config_sha256=required("config-sha256"); trace_header.input_sha256=required("input-sha256");
            if(options.count("--trace-no-thin")) trace_header.interval=1;
            trace_header.validate();
        }
    }
    catch (const std::invalid_argument& e)
    {
        std::cerr << "pointlio_offline: " << e.what() << "\nusage: pointlio_offline <input> <config.yaml> <out_dir> [--dump-params <file>] [--trace <full|divergence> <file> --trace-... metadata]" << std::endl;
        return 2;
    }
    if (!trace_file.empty()) {
        const char* threads=std::getenv("OMP_NUM_THREADS");
        const std::string value=threads ? threads : "";
        const bool valid=!value.empty() && value[0]>='1' && value[0]<='9' &&
                         value.find_first_not_of("0123456789")==std::string::npos;
        if(!valid || trace_header.threads!=value) {
            std::cerr << "pointlio_offline: OMP_NUM_THREADS must be a positive decimal integer and match --trace-threads" << std::endl;
            return 4;
        }
    }
    try
    {
        if (!trace_file.empty()) g_trace.reset(new trace::Writer(trace_file,trace_header));
        YamlParamSource params(argv[2]);
        readParameters(params);
        if (!dump_file.empty())
        {
            std::ofstream f(dump_file);
            dump_parameters(f);
            if (!f)
                throw std::runtime_error(std::string("cannot write ") + dump_file);
        }
        // Log/ への書き出し(runtime_pos_log)は ROS ノードだけが行う
        if (runtime_pos_log)
            throw std::runtime_error("runtime_pos_log_enable must be false");
        // 地図は /cloud_registered と同じ点を累積する。scan_publish_en が偽だと publish_frame_world が点を渡さない
        if (!scan_pub_en)
            throw std::runtime_error("publish/scan_publish_en must be true");
        if (cut_frame_init || con_frame)
            throw std::runtime_error("cut_frame and con_frame are not supported");
        if (g_trace)
        {
            if (!space_down_sample)
                throw std::runtime_error("trace requires space_down_sample=true");
            if (!imu_en)
                throw std::runtime_error("trace requires imu_en=true");
            if (use_imu_as_input)
                throw std::runtime_error("trace requires use_imu_as_input=false");
            if (publish_odometry_without_downsample)
                throw std::runtime_error("trace requires publish_odometry_without_downsample=false");
            if (lidar_type != AVIA && lidar_type != OUST64)
                throw std::runtime_error("trace requires lidar_type=AVIA or OUST64");
        }

        cout << "lidar_type: " << lidar_type << endl;
        mapping_init();

        InputReader reader(argv[1]);
        FileOutput out(argv[3]);
        InputRecord rec;
        size_t n_imu = 0, n_lidar = 0;
        uint32_t record_index=0;
        std::vector<uint32_t> source_indices;
        if (g_trace) if (g_trace->full()) p_pre->source_indices=&source_indices;
        while (reader.next(rec))
        {
            if (g_trace) { g_trace->check_identifier(record_index); g_trace->set_last_rec(record_index); }
            if (rec.kind == InputRecord::IMU)
            {
                auto msg=to_imu(rec);
                msg->header.seq=record_index+1;
                imu_cbk(msg);
                n_imu++;
            }
            else if (p_pre->lidar_type == AVIA) // ROS ノードの購読と同じ選び方
            {
                auto msg=to_livox(rec);
                msg->header.seq=record_index+1;
                livox_pcl_cbk(msg);
                n_lidar++;
            }
            else
            {
                auto msg=to_pointcloud2(rec);
                msg->header.seq=record_index+1;
                standard_pcl_cbk(msg);
                n_lidar++;
            }
            ++record_index;
            while (sync_packages(Measures))
                process_measures(out);
        }
        mapping_finish();
        out.close();
        if (g_trace) g_trace->finish();
        std::cout << "records imu=" << n_imu << " lidar=" << n_lidar << " odometry=" << out.odometry_count()
                  << " cloud_frames=" << out.cloud_frame_count() << std::endl;
    }
    catch (const trace::WriteError &e)
    {
        std::cerr << "pointlio_offline: " << e.what() << std::endl;
        return 3;
    }
    catch (const trace::RangeError &e)
    {
        std::cerr << "pointlio_offline: " << e.what() << " reason=" << int(e.reason) << std::endl;
        return 5;
    }
    catch (const std::exception &e)
    {
        std::cerr << "pointlio_offline: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}
