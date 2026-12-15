//! Sub-GHz OOK/ASK & 2-FSK pulse-width extractor and protocol decoders.
//!
//! Decodes:
//! - EV1527 / PT2262 / Princeton 24-bit fixed-code remotes (addr + button).
//! - Nexus / Rubicson / Digoo 36-bit PPM weather sensors (channel, temp °C, humidity %, battery).
//! - Generic OOK/FSK timing summary + compact 64-point waveform preview for the UI inspector.

use crate::cc1101::SubMod;

pub const WAVEFORM_LEN: usize = 64;

#[derive(Debug, Clone)]
pub struct DecodedBurst {
    pub proto_name: String,
    pub detail: String,
    pub hex_sig: String,
    pub short_us: u32,
    pub long_us: u32,
    pub pulses: u32,
    /// Compact 0/1 waveform sample for on-screen pulse visualizer.
    pub waveform: [u8; WAVEFORM_LEN],
}

/// Extract run-length `(is_high, duration_us)` pulses from raw RXFIFO bytes.
pub fn extract_pulses(raw: &[u8], bit_us: u32) -> Vec<(bool, u32)> {
    let mut pulses = Vec::new();
    let mut cur_val: Option<bool> = None;
    let mut cur_bits: u32 = 0;

    for &b in raw {
        for shift in (0..8).rev() {
            let bit = ((b >> shift) & 1) != 0;
            match cur_val {
                None => {
                    cur_val = Some(bit);
                    cur_bits = 1;
                }
                Some(v) if v == bit => {
                    cur_bits = cur_bits.saturating_add(1);
                }
                Some(v) => {
                    pulses.push((v, cur_bits * bit_us));
                    cur_val = Some(bit);
                    cur_bits = 1;
                }
            }
        }
    }
    if let Some(v) = cur_val
        && cur_bits > 0
    {
        pulses.push((v, cur_bits * bit_us));
    }
    pulses
}

/// Build a 64-sample 0/1 waveform preview starting at the first active burst transition.
pub fn build_waveform(raw: &[u8]) -> [u8; WAVEFORM_LEN] {
    let mut out = [0u8; WAVEFORM_LEN];
    let total_bits = raw.len() * 8;
    if total_bits == 0 {
        return out;
    }

    // Find first rising edge so we center the preview on the actual signal.
    let mut start_bit = 0usize;
    for i in 0..total_bits {
        let bit = (raw[i / 8] >> (7 - (i % 8))) & 1;
        if bit == 1 {
            start_bit = i.saturating_sub(2);
            break;
        }
    }

    let span = (total_bits - start_bit).min(256).max(WAVEFORM_LEN);
    for (k, slot) in out.iter_mut().enumerate() {
        let idx = start_bit + (k * span) / WAVEFORM_LEN;
        if idx < total_bits {
            *slot = (raw[idx / 8] >> (7 - (idx % 8))) & 1;
        }
    }
    out
}

pub fn decode_burst(freq_hz: u32, m: SubMod, raw: &[u8], bit_us: u32) -> DecodedBurst {
    let pulses = extract_pulses(raw, bit_us);
    let waveform = build_waveform(raw);

    // Compute short & long pulse statistics from high/low durations in [100..2800] us.
    let mut durs: Vec<u32> = pulses
        .iter()
        .map(|&(_, d)| d)
        .filter(|&d| (100..=2800).contains(&d))
        .collect();
    durs.sort_unstable();
    let (short_us, long_us) = if durs.len() >= 4 {
        (durs[durs.len() / 5], durs[(durs.len() * 4) / 5])
    } else if let Some(&d) = durs.first() {
        (d, d)
    } else {
        (0, 0)
    };

    // Stable fallback FNV-1a signature
    let mut sig: u32 = 0x811c_9dc5;
    for &b in raw {
        if b != 0x00 && b != 0xFF {
            sig ^= b as u32;
            sig = sig.wrapping_mul(0x0100_0193);
        }
    }
    let fallback_hex = format!("{:06X}", sig & 0x00FF_FFFF);

    if m == SubMod::Ook {
        // 1. Try Nexus / Rubicson 36-bit PPM Weather Sensor first (distinctive 36-bit PPM).
        if let Some(w) = decode_nexus_weather(&pulses) {
            return DecodedBurst {
                proto_name: "Nexus Weather".into(),
                detail: w.detail,
                hex_sig: w.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                waveform,
            };
        }

        // 2. Try EV1527 / PT2262 / Princeton 24-bit PWM fixed-code remote.
        if let Some(ev) = decode_ev1527(&pulses) {
            return DecodedBurst {
                proto_name: "EV1527 24b".into(),
                detail: format!("Addr {:05X} · Btn {:X}", ev >> 4, ev & 0xF),
                hex_sig: format!("{ev:06X}"),
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                waveform,
            };
        }
    }

    let proto_name = match m {
        SubMod::Ook => {
            if pulses.len() >= 70 {
                "Weather/OOK".into()
            } else if pulses.len() >= 20 {
                "Keyfob/OOK".into()
            } else {
                "CW/Carrier".into()
            }
        }
        SubMod::Fsk2 => {
            if (868_000_000..=870_000_000).contains(&freq_hz) {
                "868 FSK/Sensor".into()
            } else if (446_000_000..=446_200_000).contains(&freq_hz) {
                "PMR446 Carrier".into()
            } else {
                "2-FSK Burst".into()
            }
        }
    };

    let detail = if short_us > 0 {
        format!("{}p · {}/{}us", pulses.len(), short_us, long_us)
    } else {
        format!("{} pulses", pulses.len())
    };

    DecodedBurst {
        proto_name,
        detail,
        hex_sig: fallback_hex,
        short_us,
        long_us,
        pulses: pulses.len() as u32,
        waveform,
    }
}

/// Decode EV1527 / PT2262 24-bit PWM frames:
/// Sync: short HIGH + long LOW (>= 3500 us) followed by 24 (HIGH, LOW) pairs
/// where `0` = short HIGH / long LOW (H < L) and `1` = long HIGH / short LOW (H > L).
fn decode_ev1527(pulses: &[(bool, u32)]) -> Option<u32> {
    if pulses.len() < 50 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(48) {
        // Look for sync gap: LOW >= 3200 us right before the first HIGH bit.
        let (is_hi, dur) = pulses[start];
        if is_hi || dur < 3_200 {
            continue;
        }
        let mut code = 0u32;
        let mut ok = true;
        for bit_i in 0..24 {
            let idx = start + 1 + bit_i * 2;
            if idx + 1 >= pulses.len() {
                ok = false;
                break;
            }
            let (h_flag, h_dur) = pulses[idx];
            let (l_flag, l_dur) = pulses[idx + 1];
            if !h_flag || l_flag {
                ok = false;
                break;
            }
            let ratio_ok = (h_dur >= 150 && l_dur >= 150)
                && (h_dur <= 2_500 && l_dur <= 2_500)
                && (h_dur * 2 <= l_dur * 3 || l_dur * 2 <= h_dur * 3);
            if !ratio_ok || h_dur.abs_diff(l_dur) < 200 {
                ok = false;
                break;
            }
            code <<= 1;
            if h_dur > l_dur {
                code |= 1;
            }
        }
        if ok && code != 0 && code != 0x00FF_FFFF {
            return Some(code);
        }
    }
    None
}

struct WeatherDecoded {
    detail: String,
    hex_sig: String,
}

/// Decode Nexus / Rubicson / Digoo 36-bit PPM temperature & humidity sensors:
/// Sync: LOW >= 3200 us, followed by 36 pulses of constant ~500 us HIGH +
/// `0` (~900–1400 us LOW) or `1` (~1700–2500 us LOW).
/// Bit layout (36 bits MSB-first):
/// - [35..28]: 8-bit sensor ID
/// - [27]: battery OK (1=OK, 0=LOW)
/// - [26]: 0
/// - [25..24]: channel (0..2 -> Ch 1..3)
/// - [23..12]: signed 12-bit temp in 0.1 °C
/// - [11..8]: fixed 0b1111 marker
/// - [7..0]: 8-bit humidity % (0..100)
fn decode_nexus_weather(pulses: &[(bool, u32)]) -> Option<WeatherDecoded> {
    if pulses.len() < 73 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(72) {
        let (is_hi, dur) = pulses[start];
        if is_hi || dur < 3_200 {
            continue;
        }
        let mut bits: u64 = 0;
        let mut ok = true;
        for bit_i in 0..36 {
            let idx = start + 1 + bit_i * 2;
            if idx + 1 >= pulses.len() {
                ok = false;
                break;
            }
            let (h_flag, h_dur) = pulses[idx];
            let (l_flag, l_dur) = pulses[idx + 1];
            if !h_flag || l_flag || !(250..=850).contains(&h_dur) {
                ok = false;
                break;
            }
            bits <<= 1;
            if (750..=1_450).contains(&l_dur) {
                // bit 0
            } else if (1_650..=2_600).contains(&l_dur) {
                bits |= 1;
            } else {
                ok = false;
                break;
            }
        }
        if !ok {
            continue;
        }

        let marker = ((bits >> 8) & 0xF) as u8;
        let humidity = (bits & 0xFF) as u8;
        let raw_temp = ((bits >> 12) & 0xFFF) as i16;
        // Sign-extend 12-bit two's complement
        let signed_temp = if (raw_temp & 0x800) != 0 {
            raw_temp | !0x0FFF
        } else {
            raw_temp
        };
        let temp_c = signed_temp as f32 * 0.1;

        // Sanity bounds validate Nexus frame reliably (marker 0xF, realistic temp & humidity).
        if marker == 0xF && (-45.0..=65.0).contains(&temp_c) && humidity <= 100 {
            let id = ((bits >> 28) & 0xFF) as u8;
            let batt = ((bits >> 27) & 1) != 0;
            let ch = (((bits >> 24) & 0x03) + 1) as u8;
            let batt_s = if batt { "" } else { " LOWBAT" };
            return Some(WeatherDecoded {
                detail: format!("Ch{ch} {temp_c:.1}C {humidity}%{batt_s}"),
                hex_sig: format!("{id:02X}{:04X}", (bits >> 12) & 0xFFFF),
            });
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_bits(out: &mut Vec<u8>, acc: &mut u8, cnt: &mut u8, val: bool, n: usize) {
        for _ in 0..n {
            *acc = (*acc << 1) | (val as u8);
            *cnt += 1;
            if *cnt == 8 {
                out.push(*acc);
                *acc = 0;
                *cnt = 0;
            }
        }
    }

    #[test]
    fn decodes_ev1527_24bit_remote() {
        // bit_us = 100 us -> sync LOW 6000 us (60 bits), then 24 bits: 0=(3H,9L), 1=(9H,3L)
        let target: u32 = 0xA4F209;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 60); // 6 ms sync
        for i in (0..24).rev() {
            let b = ((target >> i) & 1) != 0;
            if b {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 9);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 3);
            } else {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 9);
            }
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "EV1527 24b");
        assert_eq!(d.hex_sig, "A4F209");
        assert_eq!(d.detail, "Addr A4F20 · Btn 9");
    }

    #[test]
    fn decodes_nexus_weather_sensor() {
        // ID=0x42, batt=1, ch=0 (Ch1), temp=+21.4 C (214 = 0x0D6), marker=0xF, hum=48% (0x30)
        let frame: u64 = (0x42u64 << 28) | (1u64 << 27) | (0u64 << 24) | (214u64 << 12) | (0xFu64 << 8) | 48u64;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 40); // 4 ms sync
        for i in (0..36).rev() {
            let b = ((frame >> i) & 1) != 0;
            push_bits(&mut raw, &mut acc, &mut cnt, true, 5); // 500 us high
            push_bits(&mut raw, &mut acc, &mut cnt, false, if b { 20 } else { 10 }); // 2000 / 1000 us low
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "Nexus Weather");
        assert_eq!(d.detail, "Ch1 21.4C 48%");
    }
}
