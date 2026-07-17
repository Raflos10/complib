mod error;
pub use error::{ComplibError, Result};

const WINDOW_SIZE: usize = 0x1000;
const NIL: u16 = WINDOW_SIZE as u16;
const THRESHOLD: usize = 2;
const MATCH_LENGTH_OFFSET: usize = THRESHOLD + 1;
const MAX_DUP: usize = 0x112; // 274

const LENGTH_NIBBLE_MASK: usize = 0x0f;
const DISTANCE_HIGH_NIBBLE_MASK: usize = 0xf0;
const RLE_SHORT_MAX: usize = 0x12; // 18
const LZSS_RLE_MAX_MATCH: usize = 0x11; // 17
const RLE_MARKER: u8 = 0x0f;
const RLE_LENGTH_OFFSET: usize = 0x13; // max_match_len + 1 for V1

#[derive(Clone, Copy, PartialEq)]
pub enum Version {
    Lzss,
    LzssRle,
}

struct LzState {
    buffer: Vec<u8>,
    max_match_len: usize,

    child_left: [u16; WINDOW_SIZE + 1],
    child_right: [u16; WINDOW_SIZE + 257],
    parent: [u16; WINDOW_SIZE + 1],

    match_length: usize,
    match_position: usize,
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
            child_left: [NIL; WINDOW_SIZE + 1],
            child_right: [NIL; WINDOW_SIZE + 257],
            parent: [NIL; WINDOW_SIZE + 1],
            match_length: 0,
            match_position: 0,
        }
    }

    fn insert_node(&mut self, new_pos: usize) {
        let mut comparison = 1;
        let first_byte = self.buffer[new_pos] as usize;
        let mut candidate = WINDOW_SIZE + 1 + first_byte;

        self.child_left[new_pos] = NIL;
        self.child_right[new_pos] = NIL;
        self.match_length = 0;

        loop {
            if comparison >= 0 {
                if self.child_right[candidate] != NIL {
                    candidate = self.child_right[candidate] as usize;
                } else {
                    self.child_right[candidate] = new_pos as u16;
                    self.parent[new_pos] = candidate as u16;
                    return;
                }
            } else {
                if self.child_left[candidate] != NIL {
                    candidate = self.child_left[candidate] as usize;
                } else {
                    self.child_left[candidate] = new_pos as u16;
                    self.parent[new_pos] = candidate as u16;
                    return;
                }
            }

            let mut match_length = 1;
            while match_length < self.max_match_len {
                let key_byte = self.buffer[new_pos + match_length];
                let candidate_byte = self.buffer[candidate + match_length];
                if key_byte != candidate_byte {
                    comparison = key_byte as i32 - candidate_byte as i32;
                    break;
                }
                match_length += 1;
            }

            if match_length == self.max_match_len {
                comparison = 0;
            }

            if match_length > self.match_length {
                self.match_position = candidate;
                self.match_length = match_length;
                if self.match_length >= self.max_match_len {
                    break;
                }
            }
        }

        self.parent[new_pos] = self.parent[candidate];
        self.child_left[new_pos] = self.child_left[candidate];
        self.child_right[new_pos] = self.child_right[candidate];
        self.parent[self.child_left[candidate] as usize] = new_pos as u16;
        self.parent[self.child_right[candidate] as usize] = new_pos as u16;

        if self.child_right[self.parent[candidate] as usize] == candidate as u16 {
            self.child_right[self.parent[candidate] as usize] = new_pos as u16;
        } else {
            self.child_left[self.parent[candidate] as usize] = new_pos as u16;
        }

        self.parent[candidate] = NIL;
    }

    fn delete_node(&mut self, pos: usize) {
        if self.parent[pos] == NIL {
            return;
        }

        let replacement = if self.child_right[pos] == NIL {
            self.child_left[pos]
        } else if self.child_left[pos] == NIL {
            self.child_right[pos]
        } else {
            let mut candidate = self.child_left[pos];

            if self.child_right[candidate as usize] != NIL {
                while self.child_right[candidate as usize] != NIL {
                    candidate = self.child_right[candidate as usize];
                }

                self.child_right[self.parent[candidate as usize] as usize] =
                    self.child_left[candidate as usize];
                self.parent[self.child_left[candidate as usize] as usize] =
                    self.parent[candidate as usize];
                self.child_left[candidate as usize] = self.child_left[pos];
                self.parent[self.child_left[pos] as usize] = candidate;
            }
            self.child_right[candidate as usize] = self.child_right[pos];
            self.parent[self.child_right[pos] as usize] = candidate;

            candidate
        };

        self.parent[replacement as usize] = self.parent[pos];

        if self.child_right[self.parent[pos] as usize] == pos as u16 {
            self.child_right[self.parent[pos] as usize] = replacement;
        } else {
            self.child_left[self.parent[pos] as usize] = replacement;
        }

        self.parent[pos] = NIL;
    }
}

pub fn decode(version: Version, input: &[u8]) -> Result<Vec<u8>> {
    let mut result = vec![];
    let mut input_iter = input.iter().copied();
    let mut state = LzState::new(version);
    let mut flags: u16 = 0;
    let mut write_pos = WINDOW_SIZE - state.max_match_len;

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
            let low = match input_iter.next() {
                Some(val) => val,
                None => break,
            };
            let high = match input_iter.next() {
                Some(val) => val,
                None => break,
            };

            let distance = (low as usize) | (((high & 0xf0) as usize) << 4);
            let length = (high & 0x0f) as usize + THRESHOLD;

            if version == Version::LzssRle && length >= state.max_match_len {
                let repeat_byte: u8;
                let run_length: usize;

                if distance < 0x100 {
                    let extra = match input_iter.next() {
                        Some(val) => val,
                        None => break,
                    };
                    run_length = distance + state.max_match_len + 1;
                    repeat_byte = extra;
                } else {
                    repeat_byte = (distance & 0xff) as u8;
                    run_length = (distance >> 8) + THRESHOLD;
                }

                for _ in 0..=run_length {
                    result.push(repeat_byte);
                    state.buffer[write_pos] = repeat_byte;
                    write_pos = (write_pos + 1) & (WINDOW_SIZE - 1);
                }
            } else {
                for i in 0..=length {
                    let val = state.buffer[(distance + i) & (WINDOW_SIZE - 1)];
                    result.push(val);
                    state.buffer[write_pos] = val;
                    write_pos = (write_pos + 1) & (WINDOW_SIZE - 1);
                }
            }
        } else {
            let val = match input_iter.next() {
                Some(val) => val,
                None => break,
            };
            result.push(val);
            state.buffer[write_pos] = val;
            write_pos = (write_pos + 1) & (WINDOW_SIZE - 1);
        }
    }

    if input_iter.next().is_some() {
        return Err(ComplibError::BadInput);
    }

    Ok(result)
}

pub fn encode(version: Version, input: &[u8]) -> Result<Vec<u8>> {
    let mut result = vec![];
    let mut state = LzState::new(version);
    let mut read_pos = 0;
    let mut write_pos = WINDOW_SIZE - state.max_match_len;
    let mut delete_pos = 0;
    let mut last_match_length = 0;

    // RLE variables
    let mut run_start_pos = 0;
    let mut run_end_pos = 0;
    let mut dup_match_length = 0;

    // packet buffer variables
    // let mut packet_buffer = [0u8; 1 + 8 * 5];
    let mut packet = Vec::with_capacity(1 + 8 * 3);
    packet.push(0);
    let mut mask = 1u8;

    let mut remaining_len = 0;
    for i in 0..state.max_match_len {
        if read_pos < input.len() {
            state.buffer[write_pos + i] = input[read_pos];
            remaining_len += 1;
            read_pos += 1;
        } else {
            break;
        }
    }
    if remaining_len == 0 {
        return Ok(vec![]);
    }

    for i in 1..=state.max_match_len {
        state.insert_node(write_pos - i);
    }
    state.insert_node(write_pos);

    while remaining_len > 0 {
        if version == Version::LzssRle {
            if run_end_pos <= run_start_pos {
                run_end_pos = run_start_pos + 1;
                while run_end_pos < input.len() && input[run_start_pos] == input[run_end_pos] {
                    run_end_pos += 1;
                }
            }

            dup_match_length = run_end_pos - run_start_pos;
        }

        state.match_length = state.match_length.min(remaining_len);

        if version == Version::LzssRle {
            dup_match_length = dup_match_length.min(MAX_DUP);
        }

        if version == Version::LzssRle
            && dup_match_length > MATCH_LENGTH_OFFSET
            && dup_match_length >= state.match_length
        {
            if dup_match_length >= remaining_len {
                dup_match_length = dup_match_length.saturating_sub(1);
            }
        } else {
            if state.match_length >= remaining_len {
                state.match_length = state.match_length.saturating_sub(1);
            }
        }

        if version == Version::LzssRle
            && dup_match_length > MATCH_LENGTH_OFFSET
            && dup_match_length >= state.match_length
        {
            state.match_length = dup_match_length;
            state.match_position = write_pos;

            if state.match_length <= RLE_SHORT_MAX {
                packet.push(state.buffer[write_pos]);
                let encoded_len = (state.match_length - MATCH_LENGTH_OFFSET) & LENGTH_NIBBLE_MASK;
                packet.push(RLE_MARKER | (encoded_len << 4) as u8);
            } else {
                packet.push((state.match_length - RLE_LENGTH_OFFSET) as u8);
                packet.push(RLE_MARKER);
                packet.push(state.buffer[write_pos]);
            }
        } else if state.match_length > THRESHOLD {
            packet.push(state.match_position as u8);

            let encoded_len = (state.match_length - MATCH_LENGTH_OFFSET) & LENGTH_NIBBLE_MASK;
            let high_distance_bits = (state.match_position >> 4) & DISTANCE_HIGH_NIBBLE_MASK;
            packet.push((high_distance_bits | encoded_len) as u8);
        } else {
            packet[0] |= mask;
            state.match_length = 1;
            packet.push(state.buffer[write_pos]);
        }

        mask <<= 1;
        if mask == 0 {
            result.extend_from_slice(&packet);
            packet.clear();
            packet.push(0);
            mask = 1;
        }

        last_match_length = state.match_length;
        let mut processed_count = 0;
        while processed_count < last_match_length && read_pos < input.len() {
            state.delete_node(delete_pos);
            state.buffer[delete_pos] = input[read_pos];

            if delete_pos < state.max_match_len - 1 {
                state.buffer[delete_pos + WINDOW_SIZE] = input[read_pos];
            }

            delete_pos = (delete_pos + 1) & (WINDOW_SIZE - 1);
            write_pos = (write_pos + 1) & (WINDOW_SIZE - 1);
            state.insert_node(write_pos);

            read_pos += 1;
            run_start_pos += 1;
            processed_count += 1;
        }

        while processed_count < last_match_length {
            state.delete_node(delete_pos);
            delete_pos = (delete_pos + 1) & (WINDOW_SIZE - 1);
            write_pos = (write_pos + 1) & (WINDOW_SIZE - 1);
            run_start_pos += 1;

            remaining_len -= 1;
            if remaining_len > 0 {
                state.insert_node(write_pos);
            }

            processed_count += 1;
        }
    }

    if packet.len() > 1 {
        result.extend_from_slice(&packet);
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
