//! Sub-GHz OOK/ASK & 2-FSK pulse-width extractor, interest scorer, and protocol decoders.
//!
//! Decodes:
//! - **KeeLoq 66-bit** rolling-code remotes (plaintext 28-bit serial + 4-bit button + encrypted hopping code).
//! - **KlikAanKlikUit / Nexa / Intertechno** 32-bit AC smart-home remotes (26-bit ID, group, ON/OFF, unit).
//! - **Nexus / Rubicson / Digoo** 36-bit PPM weather sensors (channel, temp °C, humidity %, battery).
//! - **Prologue / Alecto** 36-bit PPM weather sensors (type, ID, channel, temp °C, humidity %, battery).
//! - **EV1527 / PT2262 / Princeton** 24-bit fixed-code remotes (addr + button + PT2262 tristate hint).
//! - **Came 12-bit** & **Nice FLO 12-bit** fixed-code gate/garage remotes.
//! - Generic OOK/FSK timing summary + trimmed raw burst hex + signed Flipper `.sub` RAW timings.

use crate::cc1101::SubMod;

pub const WAVEFORM_LEN: usize = 64;

#[derive(Debug, Clone)]
pub struct DecodedBurst {
    pub proto_name: String,
    pub detail: String,
    /// Real decoded payload hex (or trimmed active burst bytes when unknown protocol).
    pub hex_sig: String,
    pub short_us: u32,
    pub long_us: u32,
    pub pulses: u32,
    /// Interest score (0..=100): high for decoded or cleanly modulated packets, low for RFI/CW.
    pub interest_score: u8,
    /// True when the capture looks like an unmodulated RFI/CW spike (< 8 OOK pulses).
    pub is_noise: bool,
    /// Compact 0/1 waveform sample for on-screen pulse visualizer.
    pub waveform: [u8; WAVEFORM_LEN],
    /// Signed microsecond pulse durations (+HIGH, -LOW) for Flipper `.sub` RAW export & Signal Lab.
    pub raw_pulses_us: Vec<i32>,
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

/// Convert `(is_high, duration_us)` pulses into signed Flipper `.sub` RAW timings (`+HIGH`, `-LOW`),
/// trimming leading/trailing idle silence.
pub fn to_signed_raw_us(pulses: &[(bool, u32)]) -> Vec<i32> {
    let first_hi = pulses.iter().position(|&(h, _)| h).unwrap_or(0);
    let last_hi = pulses.iter().rposition(|&(h, _)| h).unwrap_or(0);
    if pulses.is_empty() || last_hi < first_hi {
        return Vec::new();
    }
    let slice = &pulses[first_hi..=(last_hi + 1).min(pulses.len() - 1)];
    slice
        .iter()
        .map(|&(h, d)| {
            let clamped = d.min(120_000) as i32;
            if h { clamped } else { -clamped }
        })
        .collect()
}

/// Build a 64-sample 0/1 waveform preview starting at the first active burst transition.
pub fn build_waveform(raw: &[u8]) -> [u8; WAVEFORM_LEN] {
    let mut out = [0u8; WAVEFORM_LEN];
    let total_bits = raw.len() * 8;
    if total_bits == 0 {
        return out;
    }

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

fn extract_raw_hex(raw: &[u8]) -> String {
    let start = raw
        .iter()
        .position(|&b| b != 0x00 && b != 0xFF)
        .unwrap_or(0);
    let end = raw
        .iter()
        .rposition(|&b| b != 0x00 && b != 0xFF)
        .map(|i| i + 1)
        .unwrap_or(raw.len().min(4));
    let slice = if end > start {
        &raw[start..end.min(start + 16)]
    } else {
        &raw[..raw.len().min(4)]
    };
    let mut s = String::with_capacity(slice.len() * 2);
    for &b in slice {
        use std::fmt::Write;
        let _ = write!(&mut s, "{b:02X}");
    }
    if s.is_empty() { "0000".into() } else { s }
}

pub fn decode_burst(freq_hz: u32, m: SubMod, raw: &[u8], bit_us: u32) -> DecodedBurst {
    let pulses = extract_pulses(raw, bit_us);
    let waveform = build_waveform(raw);
    let raw_pulses_us = to_signed_raw_us(&pulses);

    let mut durs: Vec<u32> = pulses
        .iter()
        .map(|&(_, d)| d)
        .filter(|&d| (100..=4500).contains(&d))
        .collect();
    durs.sort_unstable();
    let (short_us, long_us) = if durs.len() >= 4 {
        (durs[durs.len() / 5], durs[(durs.len() * 4) / 5])
    } else if let Some(&d) = durs.first() {
        (d, d)
    } else {
        (0, 0)
    };

    if m == SubMod::Ook {
        // 1. KeeLoq 66-bit rolling code
        if let Some(kl) = decode_keeloq(&pulses) {
            return DecodedBurst {
                proto_name: "KeeLoq 66b [ENC]".into(),
                detail: kl.detail,
                hex_sig: kl.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 100,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }

        // 2. KlikAanKlikUit / Nexa / Intertechno 32-bit AC remote
        if let Some(kk) = decode_kaku_nexa(&pulses) {
            return DecodedBurst {
                proto_name: "KaKu/Nexa 32b".into(),
                detail: kk.detail,
                hex_sig: kk.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 98,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }

        // 3. Nexus / Rubicson / Digoo 36-bit PPM Weather Sensor
        if let Some(w) = decode_nexus_weather(&pulses) {
            return DecodedBurst {
                proto_name: "Nexus Weather".into(),
                detail: w.detail,
                hex_sig: w.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 96,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }

        // 4. Prologue / Alecto 36-bit PPM Weather Sensor
        if let Some(p) = decode_prologue_weather(&pulses) {
            return DecodedBurst {
                proto_name: "Prologue Weather".into(),
                detail: p.detail,
                hex_sig: p.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 96,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }

        // 5. EV1527 / PT2262 / Princeton 24-bit PWM fixed-code remote
        if let Some(ev) = decode_ev1527(&pulses) {
            let tri = pt2262_tristate_hint(ev);
            let detail = if let Some(t) = tri {
                format!("Addr {:05X} · Btn {:X} ({t})", ev >> 4, ev & 0xF)
            } else {
                format!("Addr {:05X} · Btn {:X}", ev >> 4, ev & 0xF)
            };
            return DecodedBurst {
                proto_name: "EV1527 24b".into(),
                detail,
                hex_sig: format!("{ev:06X}"),
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 94,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }

        // 6. Came 12-bit / Nice FLO 12-bit gate remote
        if let Some(c12) = decode_came_12bit(&pulses) {
            return DecodedBurst {
                proto_name: c12.proto.into(),
                detail: c12.detail,
                hex_sig: c12.hex_sig,
                short_us,
                long_us,
                pulses: pulses.len() as u32,
                interest_score: 90,
                is_noise: false,
                waveform,
                raw_pulses_us,
            };
        }
    }

    let is_noise = m == SubMod::Ook && (pulses.len() < 8 || short_us == 0);
    let interest_score = if is_noise {
        5
    } else if pulses.len() >= 60 {
        80
    } else if pulses.len() >= 24 {
        68
    } else if pulses.len() >= 12 {
        48
    } else {
        25
    };

    let proto_name = match m {
        SubMod::Ook => {
            if pulses.len() >= 70 {
                "Weather/OOK".into()
            } else if pulses.len() >= 20 {
                "Keyfob/OOK".into()
            } else if pulses.len() >= 8 {
                "Short OOK".into()
            } else {
                "CW/Carrier".into()
            }
        }
        SubMod::Fsk2 => {
            if (868_000_000..=870_000_000).contains(&freq_hz) {
                "868 FSK/Sensor".into()
            } else if (446_000_000..=446_200_000).contains(&freq_hz) {
                "PMR446 Carrier".into()
            } else if (433_850_000..=434_000_000).contains(&freq_hz) && pulses.len() >= 30 {
                "433 FSK/TPMS?".into()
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
        hex_sig: extract_raw_hex(raw),
        short_us,
        long_us,
        pulses: pulses.len() as u32,
        interest_score,
        is_noise,
        waveform,
        raw_pulses_us,
    }
}

struct ProtoDecoded {
    detail: String,
    hex_sig: String,
}

struct NamedProtoDecoded {
    proto: &'static str,
    detail: String,
    hex_sig: String,
}

/// If a 24-bit EV1527 code is valid PT2262 tristate (only 00='0', 11='1', 01='F'), return its 12-trit string.
fn pt2262_tristate_hint(code: u32) -> Option<String> {
    let mut s = String::with_capacity(12);
    for i in (0..12).rev() {
        match (code >> (i * 2)) & 0x3 {
            0b00 => s.push('0'),
            0b11 => s.push('1'),
            0b01 => s.push('F'),
            _ => return None,
        }
    }
    Some(s)
}

/// Decode EV1527 / PT2262 24-bit PWM frames.
fn decode_ev1527(pulses: &[(bool, u32)]) -> Option<u32> {
    if pulses.len() < 50 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(48) {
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

/// Decode Came 12-bit (~320/640 us) or Nice FLO 12-bit (~700/1400 us) gate remotes:
/// Sync LOW >= 7000 us + start pulse + 12 inverted PWM (LOW, HIGH) pairs.
fn decode_came_12bit(pulses: &[(bool, u32)]) -> Option<NamedProtoDecoded> {
    if pulses.len() < 28 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(26) {
        let (is_hi, dur) = pulses[start];
        if is_hi || dur < 7_000 {
            continue;
        }
        // Start pilot pulse (HIGH ~250..900 us)
        let (p_hi, p_dur) = pulses[start + 1];
        if !p_hi || !(200..=950).contains(&p_dur) {
            continue;
        }
        let mut code = 0u16;
        let mut ok = true;
        let mut te_sum = 0u32;
        for bit_i in 0..12 {
            let idx = start + 2 + bit_i * 2;
            if idx + 1 >= pulses.len() {
                ok = false;
                break;
            }
            let (lf, ld) = pulses[idx];
            let (hf, hd) = pulses[idx + 1];
            if lf || !hf || ld < 200 || hd < 200 || ld > 2_000 || hd > 2_000 {
                ok = false;
                break;
            }
            let (mn, mx) = (ld.min(hd), ld.max(hd));
            if mx * 10 < mn * 15 || mx > mn * 3 {
                ok = false;
                break;
            }
            te_sum += mn;
            code <<= 1;
            if hd > ld {
                code |= 1;
            }
        }
        if ok && code != 0 && code != 0x0FFF {
            let avg_te = te_sum / 12;
            let proto = if avg_te >= 550 {
                "Nice FLO 12b"
            } else {
                "Came 12b"
            };
            return Some(NamedProtoDecoded {
                proto,
                detail: format!("Code {:03X} · Te~{avg_te}us", code),
                hex_sig: format!("{code:03X}"),
            });
        }
    }
    None
}

/// Decode KlikAanKlikUit / Nexa / Intertechno AC 32-bit Manchester-PPM frames.
fn decode_kaku_nexa(pulses: &[(bool, u32)]) -> Option<ProtoDecoded> {
    if pulses.len() < 130 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(129) {
        let (is_hi, dur) = pulses[start];
        if is_hi || !(2_000..=3_400).contains(&dur) {
            continue;
        }
        let mut bits: u32 = 0;
        let mut ok = true;
        for bit_i in 0..32 {
            let idx = start + 1 + bit_i * 4;
            if idx + 3 >= pulses.len() {
                ok = false;
                break;
            }
            let (h1, hd1) = pulses[idx];
            let (l1, ld1) = pulses[idx + 1];
            let (h2, hd2) = pulses[idx + 2];
            let (l2, ld2) = pulses[idx + 3];
            if !h1 || l1 || !h2 || l2 || !(150..=550).contains(&hd1) || !(150..=550).contains(&hd2) {
                ok = false;
                break;
            }
            let short1 = (150..=600).contains(&ld1);
            let long1 = (900..=1_750).contains(&ld1);
            let short2 = (150..=600).contains(&ld2);
            let long2 = (900..=1_750).contains(&ld2);
            bits <<= 1;
            if short1 && long2 {
                // bit 0
            } else if long1 && short2 {
                bits |= 1;
            } else {
                ok = false;
                break;
            }
        }
        if ok && bits != 0 && bits != u32::MAX {
            let id = bits >> 6;
            let group = ((bits >> 5) & 1) != 0;
            let on = ((bits >> 4) & 1) != 0;
            let unit = (bits & 0xF) + 1;
            let cmd = if on { "ON" } else { "OFF" };
            let grp = if group { " GRP" } else { "" };
            return Some(ProtoDecoded {
                detail: format!("ID:{id:07X} U{unit} {cmd}{grp}"),
                hex_sig: format!("{bits:08X}"),
            });
        }
    }
    None
}

/// Decode KeeLoq 66-bit rolling-code header + plaintext serial/button (HCS301/HCS200).
fn decode_keeloq(pulses: &[(bool, u32)]) -> Option<ProtoDecoded> {
    if pulses.len() < 134 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(132) {
        let (is_hi, dur) = pulses[start];
        if is_hi || !(2_500..=5_500).contains(&dur) {
            continue;
        }
        let mut hop: u32 = 0;
        let mut fix: u64 = 0;
        let mut ok = true;
        for bit_i in 0..66 {
            let idx = start + 1 + bit_i * 2;
            if idx + 1 >= pulses.len() {
                ok = false;
                break;
            }
            let (hf, hd) = pulses[idx];
            let (lf, ld) = pulses[idx + 1];
            if !hf || lf || hd < 200 || ld < 200 || hd > 1_400 || ld > 1_400 {
                ok = false;
                break;
            }
            if hd.abs_diff(ld) < 180 {
                ok = false;
                break;
            }
            let bit = if hd < ld { 1u64 } else { 0u64 };
            if bit_i < 32 {
                hop |= (bit as u32) << bit_i;
            } else {
                fix |= bit << (bit_i - 32);
            }
        }
        if ok && hop != 0 {
            let serial = (fix & 0x0FFF_FFFF) as u32;
            let btn = ((fix >> 28) & 0xF) as u8;
            let vlow = ((fix >> 32) & 1) != 0;
            let bat = if vlow { " LOWBAT" } else { "" };
            return Some(ProtoDecoded {
                detail: format!("SN:{serial:07X} Btn:{btn:X} Hop:{hop:08X}{bat}"),
                hex_sig: format!("{serial:07X}{btn:X}{hop:08X}"),
            });
        }
    }
    None
}

/// Decode Nexus / Rubicson / Digoo 36-bit PPM weather sensors.
fn decode_nexus_weather(pulses: &[(bool, u32)]) -> Option<ProtoDecoded> {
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
        let signed_temp = if (raw_temp & 0x800) != 0 {
            raw_temp | !0x0FFF
        } else {
            raw_temp
        };
        let temp_c = signed_temp as f32 * 0.1;

        if marker == 0xF && (-45.0..=65.0).contains(&temp_c) && humidity <= 100 {
            let id = ((bits >> 28) & 0xFF) as u8;
            let batt = ((bits >> 27) & 1) != 0;
            let ch = (((bits >> 24) & 0x03) + 1) as u8;
            let batt_s = if batt { "" } else { " LOWBAT" };
            return Some(ProtoDecoded {
                detail: format!("ID:{id:02X} Ch{ch} {temp_c:.1}C {humidity}%{batt_s}"),
                hex_sig: format!("{bits:09X}"),
            });
        }
    }
    None
}

/// Decode Prologue / Alecto 36-bit PPM weather sensors.
fn decode_prologue_weather(pulses: &[(bool, u32)]) -> Option<ProtoDecoded> {
    if pulses.len() < 73 {
        return None;
    }
    for start in 0..pulses.len().saturating_sub(72) {
        let (is_hi, dur) = pulses[start];
        if is_hi || dur < 6_500 {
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
            if (1_500..=2_550).contains(&l_dur) {
                // bit 0
            } else if (3_200..=4_700).contains(&l_dur) {
                bits |= 1;
            } else {
                ok = false;
                break;
            }
        }
        if !ok {
            continue;
        }
        let ptype = ((bits >> 32) & 0xF) as u8;
        let id = ((bits >> 24) & 0xFF) as u8;
        let batt = ((bits >> 23) & 1) != 0;
        let ch = (((bits >> 20) & 0x03) + 1) as u8;
        let raw_temp = ((bits >> 8) & 0xFFF) as i16;
        let signed_temp = if (raw_temp & 0x800) != 0 {
            raw_temp | !0x0FFF
        } else {
            raw_temp
        };
        let temp_c = signed_temp as f32 * 0.1;
        let hum = (bits & 0xFF) as u8;
        if (ptype == 0x5 || ptype == 0x9) && (-45.0..=65.0).contains(&temp_c) && hum <= 100 {
            let batt_s = if batt { "" } else { " LOWBAT" };
            return Some(ProtoDecoded {
                detail: format!("ID:{id:02X} Ch{ch} {temp_c:.1}C {hum}%{batt_s}"),
                hex_sig: format!("{bits:09X}"),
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
        let target: u32 = 0xA4F209;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 60);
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
        assert!(!d.is_noise);
        assert!(!d.raw_pulses_us.is_empty());
    }

    #[test]
    fn decodes_came_12bit_remote() {
        // Came 12-bit: 0x5A3, Te = 320 us (6 * 50us = 300 us, 12 * 50us = 600 us)
        let code: u16 = 0x5A3;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 6);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 180); // 9 ms sync at 50us/bit
        push_bits(&mut raw, &mut acc, &mut cnt, true, 6); // pilot
        for i in (0..12).rev() {
            let b = ((code >> i) & 1) != 0;
            if b {
                push_bits(&mut raw, &mut acc, &mut cnt, false, 6);
                push_bits(&mut raw, &mut acc, &mut cnt, true, 12);
            } else {
                push_bits(&mut raw, &mut acc, &mut cnt, false, 12);
                push_bits(&mut raw, &mut acc, &mut cnt, true, 6);
            }
        }
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 50);
        assert_eq!(d.proto_name, "Came 12b");
        assert_eq!(d.hex_sig, "5A3");
    }

    #[test]
    fn decodes_nexus_weather_sensor() {
        let frame: u64 =
            (0x42u64 << 28) | (1u64 << 27) | (0u64 << 24) | (214u64 << 12) | (0xFu64 << 8) | 48u64;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 40);
        for i in (0..36).rev() {
            let b = ((frame >> i) & 1) != 0;
            push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
            push_bits(&mut raw, &mut acc, &mut cnt, false, if b { 20 } else { 10 });
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "Nexus Weather");
        assert_eq!(d.detail, "ID:42 Ch1 21.4C 48%");
    }

    #[test]
    fn decodes_kaku_nexa_32bit_remote() {
        let frame: u32 = (0x0012_3456u32 << 6) | (0 << 5) | (1 << 4) | 1;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 26);
        for i in (0..32).rev() {
            let b = ((frame >> i) & 1) != 0;
            if b {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 13);
                push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 3);
            } else {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 13);
            }
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 3);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "KaKu/Nexa 32b");
        assert_eq!(d.detail, "ID:0123456 U2 ON");
    }

    #[test]
    fn decodes_keeloq_66bit_rolling_code() {
        let hop: u32 = 0xCAFE_BABE;
        let serial: u32 = 0x01A2_3B4C;
        let btn: u32 = 0x4;
        let fix: u64 = (serial as u64) | ((btn as u64) << 28);
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 4);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 40);
        for i in 0..66 {
            let b = if i < 32 {
                ((hop >> i) & 1) != 0
            } else {
                ((fix >> (i - 32)) & 1) != 0
            };
            if b {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 4);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 8);
            } else {
                push_bits(&mut raw, &mut acc, &mut cnt, true, 8);
                push_bits(&mut raw, &mut acc, &mut cnt, false, 4);
            }
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 4);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "KeeLoq 66b [ENC]");
        assert_eq!(d.detail, "SN:1A23B4C Btn:4 Hop:CAFEBABE");
    }

    #[test]
    fn decodes_prologue_weather_sensor() {
        let frame: u64 =
            (9u64 << 32) | (0x7Au64 << 24) | (1u64 << 23) | (1u64 << 20) | (185u64 << 8) | 62u64;
        let mut raw = Vec::new();
        let (mut acc, mut cnt) = (0u8, 0u8);
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 85);
        for i in (0..36).rev() {
            let b = ((frame >> i) & 1) != 0;
            push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
            push_bits(&mut raw, &mut acc, &mut cnt, false, if b { 40 } else { 20 });
        }
        push_bits(&mut raw, &mut acc, &mut cnt, true, 5);
        push_bits(&mut raw, &mut acc, &mut cnt, false, 16);

        let d = decode_burst(433_920_000, SubMod::Ook, &raw, 100);
        assert_eq!(d.proto_name, "Prologue Weather");
        assert_eq!(d.detail, "ID:7A Ch2 18.5C 62%");
    }
}
