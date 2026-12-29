//! Reader and writer for the PLIVXG01 v1 component golden format.

pub const MAGIC: &[u8; 8] = b"PLIVXG01";
pub const VERSION: u32 = 1;

pub const COMPONENTS: &[(u32, &str)] = &[
    (1, "ivox_add_lru"),
    (2, "ivox_knn"),
    (3, "point_body_to_world"),
    (4, "s3c_init_map"),
    (5, "s8_map_incremental"),
];

/// Raw input/output byte payloads for one golden test record.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RawRecord {
    pub input: Vec<u8>,
    pub output: Vec<u8>,
}

/// Decode a PLIVXG01 v1 component file with strict bounds checking (OOM-safe).
pub fn decode(data: &[u8], expected_id: u32) -> Result<Vec<RawRecord>, String> {
    let mut off = 0usize;
    let take = |off: &mut usize, n: usize| -> Result<&[u8], String> {
        let end = off
            .checked_add(n)
            .ok_or_else(|| "golden offset overflow".to_string())?;
        if end > data.len() {
            return Err(format!(
                "truncated golden file: need {n} bytes at offset {}, len {}",
                *off,
                data.len()
            ));
        }
        let slice = &data[*off..end];
        *off = end;
        Ok(slice)
    };
    let read_u32 = |off: &mut usize| -> Result<u32, String> {
        let b: [u8; 4] = take(off, 4)?.try_into().unwrap();
        Ok(u32::from_le_bytes(b))
    };

    if take(&mut off, 8)? != MAGIC {
        return Err("bad PLIVXG01 magic".into());
    }
    let ver = read_u32(&mut off)?;
    if ver != VERSION {
        return Err(format!("unsupported PLIVXG01 version: {ver}"));
    }
    let cid = read_u32(&mut off)?;
    if cid != expected_id {
        return Err(format!(
            "PLIVXG01 component id {cid} != expected {expected_id}"
        ));
    }
    let count = read_u32(&mut off)? as usize;
    // Each record carries at least 8 bytes (in_len + out_len), so count * 8 <= remaining.
    let rem = data.len() - off;
    if count > rem / 8 {
        return Err(format!(
            "PLIVXG01 record count {count} exceeds remaining bytes {rem}"
        ));
    }

    let mut records = Vec::with_capacity(count);
    for _ in 0..count {
        let in_len = read_u32(&mut off)? as usize;
        let input = take(&mut off, in_len)?.to_vec();
        let out_len = read_u32(&mut off)? as usize;
        let output = take(&mut off, out_len)?.to_vec();
        records.push(RawRecord { input, output });
    }
    if off != data.len() {
        return Err(format!(
            "trailing {} bytes in PLIVXG01 file",
            data.len() - off
        ));
    }
    Ok(records)
}

/// Encode records into a PLIVXG01 v1 component file.
pub fn encode(component_id: u32, records: &[RawRecord]) -> Result<Vec<u8>, String> {
    let count = u32::try_from(records.len()).map_err(|_| "record count exceeds u32".to_string())?;
    let mut cap = 20usize;
    for rec in records {
        cap = cap
            .checked_add(8)
            .and_then(|c| c.checked_add(rec.input.len()))
            .and_then(|c| c.checked_add(rec.output.len()))
            .ok_or_else(|| "encoded size overflow".to_string())?;
    }
    let mut out = Vec::with_capacity(cap);
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&VERSION.to_le_bytes());
    out.extend_from_slice(&component_id.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    for rec in records {
        let in_len = u32::try_from(rec.input.len()).map_err(|_| "input len exceeds u32")?;
        let out_len = u32::try_from(rec.output.len()).map_err(|_| "output len exceeds u32")?;
        out.extend_from_slice(&in_len.to_le_bytes());
        out.extend_from_slice(&rec.input);
        out.extend_from_slice(&out_len.to_le_bytes());
        out.extend_from_slice(&rec.output);
    }
    Ok(out)
}
