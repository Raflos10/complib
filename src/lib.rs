mod error;
pub use error::{ComplibError, Result};

const WINDOW_SIZE: usize = 0x1000;
const THRESHOLD: usize = 2;
const MAX_DUP: usize = 0x112; // 274

#[derive(Clone, Copy, PartialEq)]
pub enum Version {
    Lzss,
    LzssRle,
}

struct LzState {
    buffer: Vec<u8>,
    max_match_len: usize,
}

impl LzState {
    pub fn new(version: Version) -> Self {
        let max_match_len = match version {
            Version::Lzss => 0x12,
            Version::LzssRle => 0x11,
        };
        Self {
            buffer: get_buffer(max_match_len - 1),
            max_match_len,
        }
    }
}

pub fn decode(version: Version, input: &[u8]) -> Result<Vec<u8>> {
    let mut result = vec![];
    let mut input_iter = input.iter().copied();
    let mut state = LzState::new(version);
    let mut flags: u16 = 0;
    let mut r = WINDOW_SIZE - state.max_match_len;

    loop {
        if flags & 0x100 == 0 {
            match input_iter.next() {
                Some(val) => flags = val as u16 | 0xff00,
                None => break,
            }
        }

        let bit = flags & 1;
        flags >>= 1;

        if bit == 0 {
            let low = input_iter.next().ok_or(ComplibError::BadInput)?;
            let high = input_iter.next().ok_or(ComplibError::BadInput)?;

            let distance = (low as usize) | (((high & 0xf0) as usize) << 4);
            let length = (high & 0x0f) as usize + THRESHOLD;

            if version == Version::LzssRle && length >= state.max_match_len {
                let repeat_byte: u8;
                let run_length: usize;

                if distance < 0x100 {
                    let extra = input_iter.next().ok_or(ComplibError::BadInput)?;
                    run_length = distance as usize + state.max_match_len + 1;
                    repeat_byte = extra;
                } else {
                    repeat_byte = (distance & 0xff) as u8;
                    run_length = (distance >> 8) as usize + THRESHOLD;
                }

                for _ in 0..=run_length {
                    result.push(repeat_byte);
                    state.buffer[r] = repeat_byte;
                    r = (r + 1) & (WINDOW_SIZE - 1);
                }
            } else {
                for i in 0..=length {
                    let val = state.buffer[(distance + i) & (WINDOW_SIZE - 1)];
                    result.push(val);
                    state.buffer[r] = val;
                    r = (r + 1) & (WINDOW_SIZE - 1);
                }
            }
        } else {
            let val = input_iter.next().ok_or(ComplibError::BadInput)?;
            result.push(val);
            state.buffer[r] = val;
            r = (r + 1) & (WINDOW_SIZE - 1);
        }
    }

    if input_iter.next().is_some() {
        return Err(ComplibError::BadInput);
    }

    Ok(result)
}

fn get_buffer(mirror_size: usize) -> Vec<u8> {
    let mut result = vec![];

    for n in 0..=255u8 {
        result.extend_from_slice(&[n, 0, n, 0, n, 0, n, 0]);
    }

    for n in 0..=255u8 {
        result.extend_from_slice(&[n, 0xFF, n, 0xFF, n, 0xFF, n]);
    }

    result.resize(WINDOW_SIZE, 0);

    let mirror = result[0..mirror_size].to_vec();
    result.extend_from_slice(&mirror);

    result
}
