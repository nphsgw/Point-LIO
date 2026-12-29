//! xxHash64 (seed = 0) and canonical trace summary hashes (`src/trace.cpp`).

use crate::ivox::Ivox;
use crate::types::Point4;

const P1: u64 = 11_400_714_785_074_694_791;
const P2: u64 = 14_029_467_366_897_019_727;
const P3: u64 = 1_609_587_929_392_839_161;
const P4: u64 = 9_650_029_242_287_828_579;
const P5: u64 = 2_870_177_450_012_600_261;

#[inline]
fn round(acc: u64, v: u64) -> u64 {
    acc.wrapping_add(v.wrapping_mul(P2))
        .rotate_left(31)
        .wrapping_mul(P1)
}

#[inline]
fn merge(acc: u64, v: u64) -> u64 {
    (acc ^ round(0, v)).wrapping_mul(P1).wrapping_add(P4)
}

#[inline]
fn read_le_u64(data: &[u8], off: usize) -> u64 {
    let bytes: [u8; 8] = data[off..off + 8].try_into().unwrap();
    u64::from_le_bytes(bytes)
}

#[inline]
fn read_le_u32(data: &[u8], off: usize) -> u64 {
    let bytes: [u8; 4] = data[off..off + 4].try_into().unwrap();
    u32::from_le_bytes(bytes) as u64
}

/// xxHash64 with seed = 0 matching `trace::xxhash64` (`src/trace.cpp`).
pub fn xxhash64(data: &[u8]) -> u64 {
    let size = data.len();
    let mut i = 0usize;
    let mut h = if size >= 32 {
        let mut a = P1.wrapping_add(P2);
        let mut b = P2;
        let mut c = 0u64;
        let mut d = 0u64.wrapping_sub(P1);
        while size - i >= 32 {
            a = round(a, read_le_u64(data, i));
            b = round(b, read_le_u64(data, i + 8));
            c = round(c, read_le_u64(data, i + 16));
            d = round(d, read_le_u64(data, i + 24));
            i += 32;
        }
        let h0 = a
            .rotate_left(1)
            .wrapping_add(b.rotate_left(7))
            .wrapping_add(c.rotate_left(12))
            .wrapping_add(d.rotate_left(18));
        merge(merge(merge(merge(h0, a), b), c), d)
    } else {
        P5
    };
    h = h.wrapping_add(size as u64);
    while size - i >= 8 {
        h = (h ^ round(0, read_le_u64(data, i)))
            .rotate_left(27)
            .wrapping_mul(P1)
            .wrapping_add(P4);
        i += 8;
    }
    if size - i >= 4 {
        h = (h ^ read_le_u32(data, i).wrapping_mul(P1))
            .rotate_left(23)
            .wrapping_mul(P2)
            .wrapping_add(P3);
        i += 4;
    }
    while i < size {
        h = (h ^ (data[i] as u64).wrapping_mul(P5))
            .rotate_left(11)
            .wrapping_mul(P1);
        i += 1;
    }
    h ^= h >> 33;
    h = h.wrapping_mul(P2);
    h ^= h >> 29;
    h = h.wrapping_mul(P3);
    h ^ (h >> 32)
}

/// Canonical `trace::hash_map` over cells in LRU front-to-back order.
pub fn hash_map(ivox: &Ivox) -> u64 {
    let mut buf = Vec::with_capacity(ivox.num_valid_grids() * 16 + ivox.num_points() * 4);
    ivox.visit_cells_lru(|key, pids| {
        for k in key {
            buf.extend_from_slice(&k.to_le_bytes());
        }
        let count = u32::try_from(pids.len()).expect("cell size fits in u32");
        buf.extend_from_slice(&count.to_le_bytes());
        for &pid in pids {
            buf.extend_from_slice(&pid.to_le_bytes());
        }
    });
    xxhash64(&buf)
}

/// Canonical `trace::hash_points(points, true)` (`PW`: x, y, z, intensity f32 LE).
pub fn hash_points_pw(points: &[Point4]) -> u64 {
    let mut buf = Vec::with_capacity(points.len() * 16);
    for p in points {
        buf.extend_from_slice(&p.x.to_le_bytes());
        buf.extend_from_slice(&p.y.to_le_bytes());
        buf.extend_from_slice(&p.z.to_le_bytes());
        buf.extend_from_slice(&p.intensity.to_le_bytes());
    }
    xxhash64(&buf)
}

/// Canonical `trace::hash_near` (`u8(len)` + `u32[len]` LE per point; `len <= 5`).
pub fn hash_near(lists: &[Vec<u32>]) -> u64 {
    let mut buf = Vec::with_capacity(lists.len() * 21);
    for list in lists {
        assert!(
            list.len() <= 5,
            "NEAR list length exceeds 5: {}",
            list.len()
        );
        buf.push(list.len() as u8);
        for &pid in list {
            buf.extend_from_slice(&pid.to_le_bytes());
        }
    }
    xxhash64(&buf)
}
