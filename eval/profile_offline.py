#!/usr/bin/env python3
"""Instrument an unpacked A-v1 copy and measure the file-driven executable."""
import argparse
import json
import math
from pathlib import Path
import resource
import subprocess
import time


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'expected one A-v1 source anchor: {old!r}')
    return source.replace(old, new)


def instrument(repo):
    if (repo / '.git').exists():
        raise ValueError('instrumentation requires an exported A-v1 snapshot')
    core_path = repo / 'src/laserMapping.cpp'
    main_path = repo / 'src/offline_main.cpp'
    core = replace_once(core_path.read_text(), '#include <nav_msgs/Odometry.h>',
                        '#include <nav_msgs/Odometry.h>\n#include <tuple>\n#include <vector>')
    core = replace_once(core, 'const float MOV_THRESHOLD',
                        'std::size_t profile_frame_number;\n'
                        'double profile_lidar_seconds, profile_sync_seconds;\n'
                        'std::vector<std::tuple<std::size_t, double, double, double>> profile_frames;\n\n'
                        'const float MOV_THRESHOLD')
    core = replace_once(core, '            /******* Publish odometry downsample *******/',
                        '            if (!publish_odometry_without_downsample)\n'
                        '                profile_frames.emplace_back(profile_frame_number, profile_lidar_seconds,\n'
                        '                                            profile_sync_seconds, omp_get_wtime() - t0);\n'
                        '            /******* Publish odometry downsample *******/')
    main = replace_once(main_path.read_text(), '#include <cstring>',
                        '#include <cstring>\n#include <deque>\n#include <iomanip>\n#include <omp.h>\n#include <tuple>\n#include <utility>\n#include <vector>')
    main = replace_once(main, 'int main(int argc, char **argv)',
                        'extern std::size_t profile_frame_number;\n'
                        'extern double profile_lidar_seconds, profile_sync_seconds;\n'
                        'extern std::vector<std::tuple<std::size_t, double, double, double>> profile_frames;\n\n'
                        'int main(int argc, char **argv)')
    main = replace_once(main, '        while (reader.next(rec))\n        {',
                        '        std::deque<std::pair<double, double>> lidar_times;\n'
                        '        while (reader.next(rec))\n        {\n'
                        '            const std::size_t queued_before = lidar_buffer.size();')
    main = replace_once(main, '            while (sync_packages(Measures))\n                process_measures(out);',
                        '''            if (lidar_buffer.size() != queued_before)
            {
                if (lidar_buffer.size() != queued_before + 1)
                    throw std::runtime_error("profile: expected one queued LiDAR frame");
                lidar_times.emplace_back(s_plot11[scan_count], 0.0);
            }
            for (;;)
            {
                const bool pending = !lidar_times.empty();
                const double started = pending ? omp_get_wtime() : 0.0;
                const bool ready = sync_packages(Measures);
                if (pending)
                    lidar_times.front().second += omp_get_wtime() - started;
                if (!ready) break;
                if (!pending)
                    throw std::runtime_error("profile: missing LiDAR preprocessing time");
                ++profile_frame_number;
                profile_lidar_seconds = lidar_times.front().first;
                profile_sync_seconds = lidar_times.front().second;
                lidar_times.pop_front();
                process_measures(out);
            }''')
    main = replace_once(main, '        out.close();', '''        out.close();
        std::ofstream profile(std::string(argv[3]) + "/profile-frames.tsv");
        profile << "synced_frames\\t" << profile_frame_number << '\\n';
        profile << std::setprecision(17);
        for (const auto& frame : profile_frames)
            profile << std::get<0>(frame) << '\\t' << std::get<1>(frame) << '\\t'
                    << std::get<2>(frame) << '\\t' << std::get<3>(frame) << '\\n';
        profile.close();
        if (!profile || profile_frames.size() != out.odometry_count())
            throw std::runtime_error("profile: frame count or output error");''')
    core_path.write_text(core)
    main_path.write_text(main)


def frame_summary(path, expected_frames):
    lines = iter(path.read_text().splitlines())
    label, _, count = next(lines, '').partition('\t')
    if label != 'synced_frames' or not count.isdecimal():
        raise ValueError('expected synchronized frame count')
    synchronized_frames = int(count)
    samples = []
    frame_count = previous = 0
    for line in lines:
        index, *durations = line.split()
        frame = int(index)
        if frame <= previous:
            raise ValueError('profile frame indices must be strictly increasing')
        if len(durations) != 3:
            raise ValueError('expected preprocessing, synchronization and core durations')
        times = tuple(map(float, durations))
        if not all(math.isfinite(value) and value >= 0 for value in times):
            raise ValueError('frame times must be finite and nonnegative')
        if frame > 10:
            if frame != 11 + len(samples) or frame > synchronized_frames:
                raise ValueError('missing or invalid synchronized frame after warmup')
            samples.append(1000 * math.fsum(times))
        previous = frame
        frame_count += 1
    if frame_count != expected_frames or not samples:
        raise ValueError('frame count must match the odometry and include samples after warmup')
    if 10 + len(samples) != synchronized_frames:
        raise ValueError('missing synchronized frame after warmup')
    times = sorted(samples)
    result = {'frames': frame_count, 'synced_frames': synchronized_frames,
              'measured_frames': len(times)}
    for quantile in (50, 95, 99):
        position = (len(times) - 1) * quantile / 100
        lower, upper = math.floor(position), math.ceil(position)
        result[f'frame_ms_p{quantile}'] = times[lower] + (position-lower)*(times[upper]-times[lower])
    return result


def measure(binary, input_path, config, output, mode, min_khz, max_khz):
    output.mkdir()
    started = time.monotonic()
    with (output / 'run.log').open('wb') as log:
        subprocess.run([str(binary), str(input_path), str(config), str(output),
                        '--dump-params', str(output / 'params.txt')], stdout=log,
                       stderr=subprocess.STDOUT, check=True)
    elapsed = time.monotonic() - started
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    with (output / 'traj.tum').open() as trajectory:
        expected_frames = sum(bool(line.strip()) for line in trajectory)
    result = frame_summary(output / 'profile-frames.tsv', expected_frames)
    result.update(wall_s=elapsed, max_rss_kib=usage.ru_maxrss,
                  cpu_percent=100 * (usage.ru_utime + usage.ru_stime) / elapsed,
                  mode=mode, min_khz=min_khz, max_khz=max_khz)
    (output / 'performance.json').write_text(json.dumps(result, allow_nan=False) + '\n')
    print(json.dumps(result, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='action', required=True)
    prepare = subparsers.add_parser('instrument')
    prepare.add_argument('snapshot', type=Path)
    run = subparsers.add_parser('measure')
    for name in ('binary', 'input', 'config', 'output'):
        run.add_argument(name, type=Path)
    run.add_argument('--mode', choices=('pilot', 'fixed'), required=True)
    run.add_argument('--min-khz', type=int, required=True)
    run.add_argument('--max-khz', type=int, required=True)
    args = parser.parse_args()
    try:
        if args.action == 'instrument':
            instrument(args.snapshot)
        else:
            measure(args.binary, args.input, args.config, args.output, args.mode, args.min_khz, args.max_khz)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'profile: {error}\n')


if __name__ == '__main__':
    main()
