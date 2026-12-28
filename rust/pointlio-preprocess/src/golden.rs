//! PLPREG01 v1 little-endian file format (golden/preprocess/README.md).
use std::io;

pub const MAGIC: &[u8; 8] = b"PLPREG01";
pub const VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Component {
    pub name: &'static str,
    pub id: u32,
}

pub const COMPONENTS: [Component; 5] = [
    Component {
        name: "s2a_avia",
        id: 1,
    },
    Component {
        name: "s2a_ouster",
        id: 2,
    },
    Component {
        name: "s2b_downsample",
        id: 3,
    },
    Component {
        name: "s3a_imu_init",
        id: 4,
    },
    Component {
        name: "s3b_init_attitude",
        id: 5,
    },
];

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RawRecord {
    pub input: Vec<u8>,
    pub output: Vec<u8>,
}

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

pub fn decode(bytes: &[u8], component: Component) -> io::Result<Vec<RawRecord>> {
    if bytes.len() < 20 || &bytes[..8] != MAGIC {
        return Err(invalid("invalid or truncated PLPREG01 header"));
    }
    let read_u32 = |off: usize| u32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
    let version = read_u32(8);
    let comp_id = read_u32(12);
    let count = read_u32(16) as usize;
    if version != VERSION || comp_id != component.id || count == 0 {
        return Err(invalid("invalid PLPREG01 version, component id, or count"));
    }
    if count > (bytes.len() - 20) / 8 {
        return Err(invalid("PLPREG01 record count exceeds remaining bytes"));
    }
    let mut off = 20usize;
    let mut records = Vec::with_capacity(count);
    for _ in 0..count {
        let in_end_hdr = off
            .checked_add(4)
            .ok_or_else(|| invalid("record offset overflow"))?;
        if in_end_hdr > bytes.len() {
            return Err(invalid("truncated PLPREG01 input length"));
        }
        let in_len = read_u32(off) as usize;
        off = in_end_hdr;
        let in_end = off
            .checked_add(in_len)
            .ok_or_else(|| invalid("input length overflow"))?;
        if in_end > bytes.len() {
            return Err(invalid("truncated PLPREG01 input payload"));
        }
        let input = bytes[off..in_end].to_vec();
        off = in_end;

        let out_end_hdr = off
            .checked_add(4)
            .ok_or_else(|| invalid("record offset overflow"))?;
        if out_end_hdr > bytes.len() {
            return Err(invalid("truncated PLPREG01 output length"));
        }
        let out_len = read_u32(off) as usize;
        off = out_end_hdr;
        let out_end = off
            .checked_add(out_len)
            .ok_or_else(|| invalid("output length overflow"))?;
        if out_end > bytes.len() {
            return Err(invalid("truncated PLPREG01 output payload"));
        }
        let output = bytes[off..out_end].to_vec();
        off = out_end;
        records.push(RawRecord { input, output });
    }
    if off != bytes.len() {
        return Err(invalid("trailing bytes in PLPREG01 file"));
    }
    Ok(records)
}

pub fn encode(records: &[RawRecord], component: Component) -> io::Result<Vec<u8>> {
    if records.is_empty() {
        return Err(invalid("PLPREG01 record list must not be empty"));
    }
    let count = u32::try_from(records.len()).map_err(|_| invalid("too many records"))?;
    let mut bytes = Vec::new();
    bytes.extend_from_slice(MAGIC);
    bytes.extend_from_slice(&VERSION.to_le_bytes());
    bytes.extend_from_slice(&component.id.to_le_bytes());
    bytes.extend_from_slice(&count.to_le_bytes());
    for rec in records {
        let in_len =
            u32::try_from(rec.input.len()).map_err(|_| invalid("input payload too large"))?;
        let out_len =
            u32::try_from(rec.output.len()).map_err(|_| invalid("output payload too large"))?;
        bytes.extend_from_slice(&in_len.to_le_bytes());
        bytes.extend_from_slice(&rec.input);
        bytes.extend_from_slice(&out_len.to_le_bytes());
        bytes.extend_from_slice(&rec.output);
    }
    Ok(bytes)
}
