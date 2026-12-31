use pointlio_event_loop::{
    output::{Output, replay_s9},
    run,
    trace::Trace,
};
use std::{
    env,
    fs::File,
    io::{self, BufReader},
    path::Path,
};
fn main() -> std::process::ExitCode {
    match execute() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            std::process::ExitCode::from(pointlio_event_loop::trace::exit_code(&e))
        }
    }
}
fn execute() -> io::Result<()> {
    let args: Vec<_> = env::args().skip(1).collect();
    if args.len() == 1 && args[0] == "s9" {
        return replay_s9(Path::new("/input"), Path::new("/out/s9.bin"));
    }
    let [id, mode, dense, metadata @ ..] = args.as_slice() else {
        return Err(io::Error::other("use rust/run_event_loop.sh"));
    };
    let avia = match id.as_str() {
        "avia-quick-shack" => true,
        "ouster-nc-quad-easy" => false,
        _ => return Err(io::Error::other("unknown dataset")),
    };
    let dir = Path::new("/out");
    let mut tr = Trace::new(dir, mode, metadata, dense == "1")?;
    let mut out = Output::new(dir)?;
    run(
        BufReader::new(File::open("/input")?),
        avia,
        &mut tr,
        &mut out,
    )
}
