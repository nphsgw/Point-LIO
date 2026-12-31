#!/usr/bin/env python3
"""Instrument an exported benchmark copy and measure the file-driven executable."""
import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import resource
import subprocess
import time


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'expected one snapshot source anchor: {old!r}')
    return source.replace(old, new)


def instrument(repo):
    if (repo / '.git').exists():
        raise ValueError('instrumentation requires an exported snapshot')
    core_path = repo / 'src/laserMapping.cpp'
    main_path = repo / 'src/offline_main.cpp'
    if "profile-frames.tsv" in main_path.read_text():
        raise ValueError("already instrumented")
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
    main = replace_once(main_path.read_text(), '#include <fstream>',
                        '#include <fstream>\n#include <deque>\n#include <iomanip>\n#include <omp.h>\n#include <tuple>\n#include <utility>\n#include <vector>')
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


@contextmanager
def fixed_frequency(directory, khz):
    """Temporarily narrow a single cpufreq policy, restoring both limits."""
    low, high = (directory / ('scaling_' + side + '_freq') for side in ('min', 'max'))
    minimum, maximum = int(low.read_text()), int(high.read_text())
    if not minimum <= khz <= maximum:
        raise ValueError('target outside current CPU limits')
    def check(lo, hi):
        if (int(low.read_text()), int(high.read_text())) != (lo, hi):
            raise RuntimeError('CPU policy did not retain requested limits')
    try:
        high.write_text(str(khz))
        low.write_text(str(khz))
        check(khz, khz)
        yield
        check(khz, khz)
    finally:
        try:
            low.write_text(str(minimum))
        finally:
            high.write_text(str(maximum))
        check(minimum, maximum)


def instrument_rust(repo):
    """Apply only to an exported C-v1 tree. Capture each scan's pending sync calls."""
    if (repo / '.git').exists():
        raise ValueError('instrumentation requires a snapshot')
    src = repo / 'rust/pointlio-event-loop/src'
    front = (src / 'front.rs').read_text()
    lib = (src / 'lib.rs').read_text()
    if 'profile-frames.tsv' in lib:
        raise ValueError('already instrumented')
    front = replace_once(front, 'pub struct Front {', '''pub struct Front {
    pub core_start: Option<std::time::Instant>,
    pub times: VecDeque<(f64, f64)>,
    pub profile_rows: Vec<(u32, f64, f64, f64)>,''')
    front = replace_once(front, '            scans: VecDeque::new(),',
                         '            scans: VecDeque::new(), times: VecDeque::new(), core_start: None, profile_rows: vec![],')
    # As in C++, exclude deserialization. Each branch returns a preprocessed scan.
    front = replace_once(front, 'let out = if self.avia {', 'let start; let out = if self.avia {')
    for sensor in ['avia', 'ouster']:
        call = 'pointlio_preprocess::lidar::preprocess_' + sensor
        front = replace_once(front, call, 'start = std::time::Instant::now(); ' + call)
    front = replace_once(front, 'ev.extend([1, 0]);',
                         'self.times.push_back((start.elapsed().as_secs_f64(), 0.)); ev.extend([1, 0]);')
    lib = replace_once(lib, '        if !frame.ready {', '''        let (prep, sync) = front.times.pop_front().unwrap();
        let core = front.core_start.take().unwrap();
        if !frame.ready {''')
    lib = replace_once(lib, '        out.write(self.number,', '''        front.profile_rows.push((self.number + 1, prep, sync, core.elapsed().as_secs_f64()));
        out.write(self.number,''')
    lib = replace_once(lib, '''        while let Some(frame) = front.synchronize(rec, driver.number, tr)? {
            driver.frame(&mut front, frame, tr, out)?;''', '''        loop {
            let started = std::time::Instant::now();
            let result = front.synchronize(rec, driver.number, tr)?;
            if let Some(t) = front.times.front_mut() { t.1 += front.core_start.unwrap_or_else(std::time::Instant::now).duration_since(started).as_secs_f64(); }
            let Some(frame) = result else { break; };
            driver.frame(&mut front, frame, tr, out)?;''')
    # synchronize() also does IMU processing and downsampling. These belong
    # to the core in C++, so split at the S1b boundary and retain elapsed time.
    front = replace_once(front, 'let initializing = init && !self.samples.is_empty();',
                         'self.core_start = Some(std::time::Instant::now()); let initializing = init && !self.samples.is_empty();')
    lib = replace_once(lib, '    out.finish()?;', '''    out.finish()?;
    use std::io::Write;
    let mut file = std::io::BufWriter::new(std::fs::File::create("/out/profile-frames.tsv")?);
    writeln!(file, "synced_frames\\t{}", driver.number)?;
    for (i, prep, sync, core) in front.profile_rows {
        writeln!(file, "{i}\\t{prep}\\t{sync}\\t{core}")?;
    }
    file.flush()?;''')
    (src / 'front.rs').write_text(front)
    (src / 'lib.rs').write_text(lib)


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


def measure(binary, input_path, config, output, mode, min_khz, max_khz, rust_sensor=None, track_child=False):
    if output != Path('/out') or not output.is_dir() or any(output.iterdir()):
        output.mkdir()
    started = time.monotonic()
    with (output / 'run.log').open('wb') as log:
        command = ([str(binary), rust_sensor, 'off', '0'] if rust_sensor else
                   [str(binary), str(input_path), str(config), str(output),
                        '--dump-params', str(output / 'params.txt')])
        with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT) as proc:
            if track_child:
                (output / 'child.started').touch()
            code = proc.wait()
            if track_child:
                (output / 'child.exit').write_text(str(code))
            if code:
                raise subprocess.CalledProcessError(code, command)
    elapsed = time.monotonic() - started
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    try:
        with (output / 'traj.tum').open() as trajectory:
            expected_frames = sum(bool(line.strip()) for line in trajectory)
        result = frame_summary(output / 'profile-frames.tsv', expected_frames)
    except (OSError, ValueError) as error:
        if not track_child:
            raise
        result = dict(timing_error=str(error))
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
    subparsers.add_parser("instrument-rust").add_argument("snapshot", type=Path)
    run = subparsers.add_parser('measure')
    for name in ('binary', 'input', 'config', 'output'):
        run.add_argument(name, type=Path)
    run.add_argument('--mode', choices=('pilot', 'fixed', 'variable'), required=True)
    run.add_argument('--min-khz', type=int, required=True)
    run.add_argument('--max-khz', type=int, required=True)
    run.add_argument('--rust-sensor')
    run.add_argument('--track-child', action='store_true')
    args = parser.parse_args()
    try:
        if args.action == 'instrument-rust':
            instrument_rust(args.snapshot)
        elif args.action == 'instrument':
            instrument(args.snapshot)
        else:
            measure(args.binary, args.input, args.config, args.output, args.mode, args.min_khz, args.max_khz, args.rust_sensor, args.track_child)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'profile: {error}\n')


if __name__ == '__main__':
    main()
