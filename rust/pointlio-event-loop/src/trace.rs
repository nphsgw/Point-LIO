//! Sequential PLTRACE v6 writer. Divergence mode retains the full call index.
use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
};

pub struct Trace {
    file: Option<BufWriter<File>>,
    full: bool,
    dense: bool,
    call: u32,
    count: u32,
    closed: bool,
}

fn length(n: usize) -> io::Result<u32> {
    u32::try_from(n).map_err(|_| io::Error::other("trace field exceeds u32"))
}

fn header(meta: &[String], full: bool, dense: bool) -> io::Result<Vec<u8>> {
    let invalid = || io::Error::other("invalid v6 trace metadata");
    let [commit, dirty, compiler, image, cpu, config, input] = meta else {
        return Err(invalid());
    };
    let hex = |s: &str, n| {
        s.len() == n
            && s.bytes()
                .all(|b| b.is_ascii_digit() || matches!(b, b'a'..=b'f'))
    };
    if !hex(commit, 40)
        || !matches!(dirty.as_str(), "0" | "1")
        || !image.strip_prefix("sha256:").is_some_and(|s| hex(s, 64))
    {
        return Err(invalid());
    }
    let mut out = b"PLTRACE\0".to_vec();
    out.extend(6u32.to_le_bytes());
    out.extend([u8::from(!full), 1]);
    for (i, text) in [commit.as_str(), "release", compiler, image, "1", cpu]
        .into_iter()
        .enumerate()
    {
        if text.ends_with('\n') {
            return Err(invalid());
        }
        out.extend(length(text.len())?.to_le_bytes());
        out.extend_from_slice(text.as_bytes());
        if i == 0 {
            out.push(u8::from(dirty == "1"))
        }
    }
    for digest in [config, input] {
        if !hex(digest, 64) {
            return Err(invalid());
        }
        for i in (0..64).step_by(2) {
            out.push(u8::from_str_radix(&digest[i..i + 2], 16).map_err(|_| invalid())?);
        }
    }
    out.extend(if dense { 1u32 } else { 64 }.to_le_bytes());
    out.extend(100u32.to_le_bytes());
    Ok(out)
}

impl Trace {
    pub fn new(dir: &Path, mode: &str, metadata: &[String], dense: bool) -> io::Result<Self> {
        let full = mode == "full";
        let file = match mode {
            "off" => None,
            "full" | "divergence" => {
                let bytes = header(metadata, full, dense)?;
                let mut file = File::create_new(dir.join("trace.bin")).map_err(write_error)?;
                file.write_all(&bytes).map_err(write_error)?;
                Some(BufWriter::new(file))
            }
            _ => return Err(io::Error::other("invalid trace mode")),
        };
        Ok(Self {
            file,
            full,
            dense,
            call: 0,
            count: 0,
            closed: false,
        })
    }
    pub fn enabled(&self) -> bool {
        self.file.is_some()
    }
    pub fn full(&self) -> bool {
        self.full
    }
    pub fn dense(&self) -> bool {
        self.dense
    }

    fn emit(
        &mut self,
        stage: u8,
        kind: u8,
        frame: u32,
        group: u32,
        payload: &[u8],
    ) -> io::Result<()> {
        if let Some(w) = &mut self.file {
            w.write_all(&[stage, kind]).map_err(write_error)?;
            for n in [self.call, frame, group, length(payload.len())?] {
                w.write_all(&n.to_le_bytes()).map_err(write_error)?;
            }
            w.write_all(payload).map_err(write_error)?;
        }
        Ok(())
    }

    pub fn record(
        &mut self,
        stage: u8,
        kind: u8,
        frame: u32,
        group: u32,
        payload: &[u8],
    ) -> io::Result<()> {
        if self.closed {
            return Err(io::Error::other("trace closed"));
        }
        if self.file.is_none() {
            return Ok(());
        }
        if self.call == u32::MAX {
            self.finish(2)?;
            return Err(io::Error::other("trace call overflow"));
        }
        if self.full {
            self.emit(stage, kind, frame, group, payload)?;
            self.count += 1;
        } else if kind == 2 && matches!(stage, 6 | 9..=13) {
            let flags = payload
                .last_chunk::<2>()
                .ok_or_else(|| io::Error::other("missing nonfinite flags"))?;
            self.emit(stage, kind, frame, group, flags)?;
            self.count += 1;
        }
        self.call += 1;
        Ok(())
    }

    pub fn finish(&mut self, reason: u8) -> io::Result<()> {
        if self.closed {
            return Err(io::Error::other("trace closed"));
        }
        self.closed = true;
        let overflow = self.call == u32::MAX && reason != 2;
        let mut end = [0; 5];
        end[0] = if overflow { 2 } else { reason };
        end[1..].copy_from_slice(&self.count.to_le_bytes());
        self.emit(255, 3, u32::MAX, u32::MAX, &end)?;
        if let Some(mut w) = self.file.take() {
            w.flush().map_err(write_error)?
        }
        if overflow {
            return Err(io::Error::other("trace call overflow"));
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn divergence_preserves_full_call_numbers() -> io::Result<()> {
        let dir = std::env::temp_dir().join(format!("divergence-{}", std::process::id()));
        std::fs::create_dir(&dir)?;
        let meta = [
            "a".repeat(40),
            "0".into(),
            "rustc".into(),
            format!("sha256:{}", "b".repeat(64)),
            "cpu".into(),
            "c".repeat(64),
            "d".repeat(64),
        ];
        let mut trace = Trace::new(&dir, "divergence", &meta, false)?;
        trace.record(1, 3, u32::MAX, u32::MAX, &[])?;
        trace.record(9, 2, 3, 4, &[25, 1, 0])?;
        trace.finish(1)?;
        let raw = std::fs::read(dir.join("trace.bin"))?;
        std::fs::remove_dir_all(dir)?;
        assert_eq!(&raw[..14], b"PLTRACE\0\x06\0\0\0\x01\x01");
        let tail = &raw[raw.len() - 43..];
        assert_eq!(
            &tail[..20],
            &[9, 2, 1, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0, 2, 0, 0, 0, 1, 0]
        );
        assert_eq!(&tail[20..26], &[255, 3, 2, 0, 0, 0]);
        assert_eq!(&tail[38..], &[1, 1, 0, 0, 0]);
        Ok(())
    }
}

#[derive(Debug)]
struct TraceWrite(io::Error);

impl std::fmt::Display for TraceWrite {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "trace write failed: {}", self.0)
    }
}
impl std::error::Error for TraceWrite {}
fn write_error(e: io::Error) -> io::Error {
    io::Error::other(TraceWrite(e))
}

pub fn exit_code(error: &io::Error) -> u8 {
    if error.get_ref().is_some_and(|e| e.is::<TraceWrite>()) {
        3
    } else {
        1
    }
}
impl Trace {
    pub(crate) fn pid_error(&mut self, error: pointlio_ivox::PidRangeError) -> io::Error {
        match self.finish(2) {
            Ok(()) => io::Error::other(format!("{error:?}")),
            Err(e) => e,
        }
    }
}

#[cfg(test)]
mod failures {
    use super::*;
    fn writer(file: File, full: bool) -> Trace {
        Trace {
            file: Some(BufWriter::new(file)),
            full,
            dense: false,
            call: 0,
            count: 0,
            closed: false,
        }
    }
    #[test]
    fn off_skips_initialization_scans() -> io::Result<()> {
        let mut driver = crate::Driver::new(true);
        let mut off = Trace::new(Path::new("."), "off", &[], false)?;
        let frame = crate::Frame {
            ready: true,
            begin: 0.,
            end: 0.,
            mean_acc: [0., 0., 9.81],
            raw: vec![],
            points: vec![],
            groups: vec![],
        };
        crate::SCANS.set(0);
        driver.initialize(&frame, &mut off)?;
        assert_eq!(crate::SCANS.get(), 0);
        Ok(())
    }
    #[test]
    fn diagnostic_scans_follow_trace_mode() -> io::Result<()> {
        let mut driver = crate::Driver::new(true);
        let mut off = Trace::new(Path::new("."), "off", &[], false)?;
        crate::SCANS.set(0);
        driver.outlet(9, 0, &mut off, vec![])?;
        assert_eq!(crate::SCANS.get(), 0);
        off.finish(0)?;
        assert!(driver.outlet(9, 0, &mut off, vec![]).is_err());

        for full in [false, true] {
            let path = std::env::temp_dir().join(format!("flags-{}-{full}", std::process::id()));
            let mut tr = writer(File::create_new(&path)?, full);
            crate::SCANS.set(0);
            driver.filter.x.pos[0] = f64::NAN;
            driver.outlet(9, 0, &mut tr, vec![])?;
            driver.filter.x.pos[0] = 0.;
            driver.filter.p[0][0] = f64::INFINITY;
            driver.outlet(9, 1, &mut tr, vec![])?;
            driver.filter.p[0][0] = 0.;
            assert_eq!(crate::SCANS.get(), 2);
            tr.finish(0)?;
            let raw = std::fs::read(&path)?;
            std::fs::remove_file(path)?;
            let mut rest = &raw[..];
            for expected in [[1, 0], [0, 1]] {
                let len = u32::from_le_bytes(rest[14..18].try_into().unwrap()) as usize;
                assert_eq!(&rest[16 + len..18 + len], &expected);
                rest = &rest[18 + len..];
            }
            assert_eq!(&rest[..6], &[255, 3, 2, 0, 0, 0]);
            assert_eq!(&rest[18..], &[0, 2, 0, 0, 0]);
        }
        Ok(())
    }
    #[test]
    fn trace_failure_is_distinct() {
        let mut tr = writer(File::create("/dev/full").unwrap(), true);
        assert_eq!(exit_code(&tr.finish(0).unwrap_err()), 3);
        assert_eq!(exit_code(&io::Error::other("ordinary output")), 1);
    }
    #[test]
    fn pid_limit_closes_trace() -> io::Result<()> {
        for full in [true, false] {
            let path = std::env::temp_dir().join(format!("pid-{}-{full}", std::process::id()));
            let mut tr = writer(File::create_new(&path)?, full);
            tr.record(7, 1, 0, u32::MAX, &[])?;
            let e = pointlio_ivox::check_pid_insertion(u32::MAX, 1).unwrap_err();
            assert_eq!(exit_code(&tr.pid_error(e)), 1);
            let raw = std::fs::read(&path)?;
            std::fs::remove_file(path)?;
            assert!(raw.len() >= 23);
            let tail = &raw[raw.len() - 23..];
            assert_eq!(&tail[..6], &[255, 3, 1, 0, 0, 0]);
            assert_eq!(&tail[18..], &[2, full as u8, 0, 0, 0]);
        }
        Ok(())
    }
}
