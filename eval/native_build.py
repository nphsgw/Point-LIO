"""Build isolated development-only variants of frozen D; never update the checkout."""
import argparse
import difflib
import hashlib
import os
from pathlib import Path
import shlex
import shutil
import subprocess as sp

import phase4_clock as clock
from profile_offline import instrument_rust, replace_once

D = 'bd90fd93f77a599da974ed4ef1fe98f9d3ae8d12'
IMAGE = 'sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5'
CONFIG = {'avia-quick-shack': clock.AVIA_CONFIG,
          'ouster-nc-quad-easy': '4ce3eca9ebf9fb1115882c710cdd3b472331ff25007ccf304c073a55ac642026'}
HOST = ('N', 'T', 'L', 'TL')
ROOT = Path(__file__).resolve().parents[1]
FLAGS = ['--release', '--locked', '--offline']


def external(path):
    if not path.is_absolute() or ROOT in (path.resolve(), *path.resolve().parents):
        raise ValueError('absolute external directory required')
    return path.resolve()


def new_output(path):
    path = external(path)
    path.mkdir()
    return path


def sha(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def hashes(root, names):
    return {name: sha(root/name) for name in names}


def verify(root, manifest):
    if not manifest or hashes(root, manifest) != manifest:
        raise ValueError(f'file mismatch in {root}')


def verify_variant(folder, variant, manifest):
    required = {'baseline','timed'}
    if variant == 'D0':
        required.add('build.sha256')
    elif variant in ('P', *HOST):
        required.update({'build.log','paths.patch','instrumentation.patch'})
    else:
        raise ValueError('unknown variant')
    if set(manifest) != required:
        raise ValueError(f'incomplete or unexpected build manifest: {variant}')
    verify(folder,manifest)


def validate(sensor, data, config):
    if sensor not in CONFIG or sha(config) != CONFIG[sensor]:
        raise ValueError('unexpected config or sensor')
    [expected] = [line.split()[0] for line in Path('eval/phase4.sha256').read_text().splitlines()
                  if line.endswith('  '+sensor+'.plin')]
    if sha(data) != expected:
        raise ValueError('unexpected input')
    return expected


def paths(main):
    main = replace_once(main, 'let dir = Path::new("/out");', '''
    let output = env::var_os("NATIVE_OUTPUT").unwrap_or_else(|| "/out".into());
    let dir = Path::new(&output);''')
    return replace_once(main, 'BufReader::new(File::open("/input")?),',
                        'BufReader::new(File::open(env::var_os("NATIVE_INPUT").unwrap_or_else(|| "/input".into()))?),')


def diff(path, old):
    return ''.join(difflib.unified_diff(old.splitlines(True), path.read_text().splitlines(True),
                                        fromfile=path.name, tofile=path.name))


def environment(folder, variant):
    tool = Path.home()/'.rustup/toolchains/1.99.0-x86_64-unknown-linux-gnu/bin'
    env = dict(PATH=f'{tool}:/usr/bin:/bin', HOME=str(folder), CARGO_HOME=str(folder/'cargo'),
               CARGO_TARGET_DIR=str(folder/'target'), OMP_NUM_THREADS='1', LC_ALL='C')
    if 'T' in variant:
        env['RUSTFLAGS'] = '-C target-cpu=native'
    if 'L' in variant:
        env['CARGO_PROFILE_RELEASE_LTO'] = 'thin'
    return env


def components(folder, work, env):
    with (folder/'tests.log').open('wb') as log:
        def run(*cmd, cwd=work):
            sp.run(cmd, check=True, cwd=cwd, env=env, stdout=log, stderr=sp.STDOUT)
        run('cargo', 'test', *FLAGS)
        for part in ('math', 'preprocess', 'ivox', 'estimator'):
            ref = ROOT/'golden'/part
            run('sha256sum', '--quiet', '-c', 'SHA256SUMS', cwd=ref)
            out = new_output(folder/part)
            if part == 'estimator':
                example = work/'pointlio-estimator/examples/replay/components.rs'
                example.write_text(example.read_text().replace('"/out/', '"./'))
                run('cargo', 'build', *FLAGS, '--example', 'replay')
                run(folder/'target/release/examples/replay', 'components', '0', cwd=out)
                comparator = 'trace/compare_estimator_components.py'
            else:
                run('cargo', 'run', *FLAGS, '--bin', part+'_golden', '--', ref, out)
                comparator = f'{part}/compare_{part}_golden.py'
            run('python3', '-B', ROOT/'tests'/comparator, ref, out)


def isolated(work):
    for parent in (work,*work.parents):
        for name in ('config','config.toml'):
            path = parent/'.cargo'/name
            if path.exists():
                raise ValueError(f'unexpected Cargo settings: {path}')


def check_flags(variant, log):
    cmds = [shlex.split(s.rstrip(chr(96)).split('rustc --crate-name ',1)[1])
            for s in log.splitlines() if 'rustc --crate-name ' in s]
    if len(cmds) != 8:
        raise ValueError(f'{variant}: expected 8 rustc commands, got {len(cmds)}')
    for tokens in cmds:
        flags = []
        args = iter(tokens)
        for t in args:
            if t.startswith('-C'):
                flags.append(t[2:] or next(args))
        expected = ['opt-level=3']
        if 'T' in variant:
            expected.append('target-cpu=native')
        if 'L' in variant:
            expected.append('lto=thin' if 'bin' in tokens else 'linker-plugin-lto')
        for flag in flags:
            if flag.startswith(('metadata=', 'extra-filename=', 'strip=')) or flag == 'embed-bitcode=no':
                continue
            if flag not in expected:
                raise ValueError(f'unexpected compiler option: {flag}')
            expected.remove(flag)
        if expected:
            raise ValueError(f'missing compiler options: {expected}')


def build(root, variant, maths=False):
    folder = new_output(root/variant)
    src = new_output(folder/'source')
    archive = sp.check_output(['git', 'archive', D, 'rust', 'golden'])
    if maths:
        archive = sp.check_output(['git', 'archive', D, 'rust', 'eval/config/canonical'])
    sp.run(['tar', '-xf', '-', '-C', src], input=archive, check=True)
    if maths:
        from maths_calibration import prepare
        prepare(src, folder, "C")
        verify(folder, {"config/ncd-maths-hard.yaml": clock.MATHS_CONFIG,
                        "calibration.patch": clock.RUST_PATCH})
    work = src/'rust'
    code = work/'pointlio-event-loop/src'
    main = code/'main.rs'
    original = main.read_text()
    main.write_text(paths(original))
    (folder/'paths.patch').write_text(diff(main, original))
    env = environment(folder, variant)
    prefix = []
    target = folder/'target'
    if variant == 'P':
        prefix = ['docker', 'run', '--rm', '--network', 'none', '--user', f'{os.getuid()}:{os.getgid()}',
                  '-e', 'OMP_NUM_THREADS=1', '-e', 'CARGO_TARGET_DIR=/build/target',
                  '-v', f'{folder}:/build', '-w', '/build/source/rust', IMAGE]
        env = None
    else:
        isolated(work)
        if not maths:
            components(folder, work, env)
        # Use a fresh target so all compiler invocations appear in the log.
        env['CARGO_TARGET_DIR'] = str(folder/'build')
        target = folder/'build'
    with (folder/'build.log').open('wb') as log:
        def run(*args):
            sp.run([*prefix, *args], cwd=work, env=env, stdout=log, stderr=sp.STDOUT, check=True)
        run('rustc', '-vV')
        run('cargo', '-V')
        run('ld', '--version')
        for kind in ('baseline', 'timed'):
            if kind == 'timed':
                files = {p: p.read_text() for p in (code/'lib.rs', code/'front.rs')}
                instrument_rust(src)
                lib = code/'lib.rs'
                lib.write_text(replace_once(lib.read_text(), '"/out/profile-frames.tsv"',
                    'std::path::PathBuf::from(std::env::var_os("NATIVE_OUTPUT").unwrap_or_else(|| "/out".into())).join("profile-frames.tsv")'))
                (folder/'instrumentation.patch').write_text(''.join(diff(p, s) for p,s in files.items()))
            run('cargo', 'build', '-vv', *FLAGS, '-p', 'pointlio-event-loop')
            shutil.copy2(target/'release/pointlio-event-loop', folder/kind)
            run('ldd', '/build/'+kind if prefix else folder/kind)
    log = (folder/'build.log').read_text()
    if not log.startswith('rustc 1.99.0 '):
        raise ValueError('wrong rustc')
    check_flags(variant, log)
    return hashes(folder, ['paths.patch','instrumentation.patch','build.log','baseline','timed'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = new_output(parser.parse_args().root)
    sp.run(['bash', 'eval/build_phase4.sh', 'D@'+D, root/'D0'], check=True)
    clock.verify_build(root/'D0', 'D', IMAGE, None, D)
    manifests = {'D0': hashes(root/'D0', ['build.sha256','baseline','timed'])}
    for variant in ('P', *HOST):
        print('building', variant, flush=True)
        manifests[variant] = build(root, variant)
    clock.dump(root/'builds.json', manifests)


if __name__ == '__main__':
    main()
