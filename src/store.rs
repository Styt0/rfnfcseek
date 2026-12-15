//! Persistent Zone storage for Sub-GHz learned bursts + Saved NFC Tag Vault (with full hex dumps).

use crate::cc1101::BurstCapture;
use crate::st25r3916::NfcTagRead;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone)]
pub struct SubSignalEntry {
    pub band_id: String,
    pub freq_hz: u32,
    pub hits: u32,
    pub peak_rssi_dbm: f32,
    pub last_seen: u64,
    pub proto_hint: String,
    pub detail: String,
    pub hex_sig: String,
    pub skipped: bool,
    pub label: String,
    /// Packed 128-bit OOK waveform (32 hex chars) + pulse timing metadata for PC visualization.
    pub waveform_hex: String,
    pub pulses: u32,
    pub short_us: u32,
    pub long_us: u32,
}

#[derive(Debug, Clone)]
pub struct ZoneSummary {
    pub id: String,
    pub name: String,
    pub signal_count: usize,
}

#[derive(Debug, Clone)]
pub struct SubZone {
    pub id: String,
    pub name: String,
    pub signals: BTreeMap<(String, u32), SubSignalEntry>,
    pub dirty: bool,
}

impl SubZone {
    pub fn new(id: String, name: String) -> Self {
        Self {
            id,
            name,
            signals: BTreeMap::new(),
            dirty: true,
        }
    }

    pub fn record_burst(&mut self, band_id: &str, burst: &BurstCapture) {
        let now = unix_now();
        // Quantize to 25 kHz bins so slight XTAL drift stays on the same signal entry.
        let qfreq = ((burst.freq_hz + 12_500) / 25_000) * 25_000;
        let key = (band_id.to_string(), qfreq);
        let wf_hex = pack_waveform_hex(&burst.waveform);
        let entry = self.signals.entry(key).or_insert_with(|| SubSignalEntry {
            band_id: band_id.to_string(),
            freq_hz: burst.freq_hz,
            hits: 0,
            peak_rssi_dbm: burst.rssi_dbm,
            last_seen: now,
            proto_hint: burst.proto_hint.clone(),
            detail: burst.detail.clone(),
            hex_sig: burst.hex_sig.clone(),
            skipped: false,
            label: String::new(),
            waveform_hex: wf_hex.clone(),
            pulses: burst.pulses,
            short_us: burst.short_us,
            long_us: burst.long_us,
        });
        if entry.hits == 0 || now.saturating_sub(entry.last_seen) >= 2 {
            entry.hits = entry.hits.saturating_add(1);
        }
        if burst.rssi_dbm > entry.peak_rssi_dbm {
            entry.peak_rssi_dbm = burst.rssi_dbm;
        }
        entry.last_seen = now;
        entry.proto_hint = burst.proto_hint.clone();
        entry.detail = burst.detail.clone();
        entry.hex_sig = burst.hex_sig.clone();
        entry.waveform_hex = wf_hex;
        entry.pulses = burst.pulses;
        entry.short_us = burst.short_us;
        entry.long_us = burst.long_us;
        self.dirty = true;
    }

    pub fn sorted_signals(&self, band_id: &str) -> Vec<SubSignalEntry> {
        let mut v: Vec<_> = self
            .signals
            .iter()
            .filter(|((b, _), _)| b == band_id)
            .map(|(_, e)| e.clone())
            .collect();
        v.sort_by(|a, b| {
            a.skipped
                .cmp(&b.skipped)
                .then_with(|| b.hits.cmp(&a.hits))
                .then_with(|| b.last_seen.cmp(&a.last_seen))
        });
        v
    }

    pub fn toggle_skip(&mut self, band_id: &str, freq_hz: u32) -> bool {
        let qfreq = ((freq_hz + 12_500) / 25_000) * 25_000;
        if let Some(e) = self.signals.get_mut(&(band_id.to_string(), qfreq)) {
            e.skipped = !e.skipped;
            self.dirty = true;
            return e.skipped;
        }
        false
    }

    pub fn is_skipped(&self, band_id: &str, freq_hz: u32) -> bool {
        let qfreq = ((freq_hz + 12_500) / 25_000) * 25_000;
        self.signals
            .get(&(band_id.to_string(), qfreq))
            .is_some_and(|e| e.skipped)
    }

    pub fn band_count(&self, band_id: &str) -> usize {
        self.signals.keys().filter(|(b, _)| b == band_id).count()
    }
}

#[derive(Debug, Clone)]
pub struct SavedNfcTag {
    pub uid_hex: String,
    pub tag_type: String,
    pub atqa: String,
    pub sak: String,
    pub ndef_text: String,
    pub label: String,
    pub seen_count: u32,
    pub last_seen: u64,
    /// Full raw memory dump serialized as uppercase hex (e.g. Type 2 pages 0..N).
    pub dump_hex: String,
}

impl SavedNfcTag {
    pub fn dump_bytes(&self) -> Vec<u8> {
        decode_hex(&self.dump_hex)
    }
}

pub struct CapStore {
    zones_dir: PathBuf,
    captures_dir: PathBuf,
    nfc_path: PathBuf,
    events_path: PathBuf,
    live_spec_path: PathBuf,
    last_event_ts: BTreeMap<(String, u32), u64>,
    pub active_zone: SubZone,
    pub zones: Vec<ZoneSummary>,
    pub nfc_tags: Vec<SavedNfcTag>,
}

impl CapStore {
    pub fn open(data_dir: &Path, zone_id: &str) -> Self {
        let zones_dir = data_dir.join("zones");
        let captures_dir = data_dir.join("captures");
        let nfc_path = data_dir.join("nfc_tags.tsv");
        let events_path = data_dir.join("burst_events.tsv");
        let live_spec_path = data_dir.join("live_spec.json");
        let _ = fs::create_dir_all(&zones_dir);
        let _ = fs::create_dir_all(&captures_dir);

        // One-time migration from legacy `capseek` data folder if present and current is empty.
        Self::migrate_legacy_capseek(data_dir, &zones_dir, &nfc_path);

        let active_zone = Self::load_zone_file(&zones_dir, zone_id).unwrap_or_else(|| {
            let z = SubZone::new(zone_id.to_string(), "Home".to_string());
            let _ = Self::save_zone_file(&zones_dir, &z);
            z
        });
        let zones = Self::scan_zones(&zones_dir);
        let nfc_tags = Self::load_nfc_file(&nfc_path);
        Self {
            zones_dir,
            captures_dir,
            nfc_path,
            events_path,
            live_spec_path,
            last_event_ts: BTreeMap::new(),
            active_zone,
            zones,
            nfc_tags,
        }
    }

    /// Atomically publish latest live RSSI sweep snapshot for PC Log Studio Spectrum Analyzer.
    pub fn write_live_spectrum(
        &self,
        band_id: &str,
        band_name: &str,
        start_hz: u32,
        end_hz: u32,
        noise_dbm: f32,
        bins_dbm: &[f32],
        max_hold_dbm: &[f32],
        sweep_count: u32,
    ) {
        use std::fmt::Write;
        let mut s = String::with_capacity(1400);
        let _ = write!(
            s,
            "{{\"ts\":{},\"band_id\":\"{}\",\"band_name\":\"{}\",\"start_hz\":{},\"end_hz\":{},\"noise_dbm\":{:.1},\"sweep\":{},\"bins_dbm\":[",
            unix_now(),
            san(band_id),
            san(band_name),
            start_hz,
            end_hz,
            noise_dbm,
            sweep_count
        );
        for (i, &v) in bins_dbm.iter().enumerate() {
            if i > 0 {
                s.push(',');
            }
            let _ = write!(s, "{v:.1}");
        }
        s.push_str("],\"max_hold_dbm\":[");
        for (i, &v) in max_hold_dbm.iter().enumerate() {
            if i > 0 {
                s.push(',');
            }
            let _ = write!(s, "{v:.1}");
        }
        s.push_str("]}");
        let tmp = self.live_spec_path.with_extension("tmp");
        if fs::write(&tmp, s).is_ok() {
            let _ = fs::rename(tmp, &self.live_spec_path);
        }
    }

    /// Create a new Flipper-compatible SubGhz RAW `.sub` capture file path for Deep Capture.
    pub fn new_sub_capture_path(&self, freq_hz: u32) -> (PathBuf, String) {
        let now = unix_now();
        let mhz = freq_hz / 1_000_000;
        let khz = (freq_hz % 1_000_000) / 1_000;
        let fname = format!("{mhz}_{khz:03}MHz_{now}.sub");
        (self.captures_dir.join(&fname), fname)
    }

    pub fn list_sub_captures(&self) -> Vec<(String, u32, usize)> {
        let mut out = Vec::new();
        if let Ok(rd) = fs::read_dir(&self.captures_dir) {
            for ent in rd.flatten() {
                let p = ent.path();
                if p.extension().and_then(|s| s.to_str()) == Some("sub")
                    && let Some(name) = p.file_name().and_then(|s| s.to_str())
                {
                    let (fhz, cnt) = self.peek_sub_meta(&p);
                    out.push((name.to_string(), fhz, cnt));
                }
            }
        }
        out.sort_by(|a, b| b.0.cmp(&a.0));
        out
    }

    fn peek_sub_meta(&self, path: &Path) -> (u32, usize) {
        let mut fhz = 433_920_000u32;
        let mut cnt = 0usize;
        if let Ok(txt) = fs::read_to_string(path) {
            for line in txt.lines() {
                if let Some(rest) = line.strip_prefix("Frequency:") {
                    if let Ok(v) = rest.trim().parse::<u32>() {
                        fhz = v;
                    }
                } else if let Some(rest) = line.strip_prefix("RAW_Data:") {
                    cnt += rest.split_whitespace().count();
                }
            }
        }
        (fhz, cnt)
    }

    pub fn load_sub_capture(&self, filename: &str) -> Option<(u32, Vec<i32>)> {
        let path = self.captures_dir.join(filename);
        let txt = fs::read_to_string(path).ok()?;
        let mut fhz = 433_920_000u32;
        let mut pulses = Vec::new();
        for line in txt.lines() {
            if let Some(rest) = line.strip_prefix("Frequency:") {
                if let Ok(v) = rest.trim().parse::<u32>() {
                    fhz = v;
                }
            } else if let Some(rest) = line.strip_prefix("RAW_Data:") {
                for tok in rest.split_whitespace() {
                    if let Ok(v) = tok.parse::<i32>() {
                        pulses.push(v);
                    }
                }
            }
        }
        if pulses.is_empty() {
            None
        } else {
            Some((fhz, pulses))
        }
    }

    /// Append a captured RAW burst to a Flipper-compatible `.sub` file (`RAW_Data: +350 -1050 ...`).
    pub fn append_sub_capture(
        &self,
        path: &Path,
        freq_hz: u32,
        is_fsk: bool,
        narrow_bw: bool,
        burst: &BurstCapture,
    ) {
        if burst.raw_pulses_us.is_empty() {
            return;
        }
        let need_hdr = !path.exists();
        if let Ok(mut f) = fs::OpenOptions::new().create(true).append(true).open(path) {
            use std::io::Write;
            if need_hdr {
                let preset = match (is_fsk, narrow_bw) {
                    (false, true) => "FuriHalSubGhzPresetOok270Async",
                    (false, false) => "FuriHalSubGhzPresetOok650Async",
                    (true, _) => "FuriHalSubGhzPreset2FSKDev238Async",
                };
                let _ = writeln!(f, "Filetype: Flipper SubGhz RAW File");
                let _ = writeln!(f, "Version: 1");
                let _ = writeln!(f, "Frequency: {freq_hz}");
                let _ = writeln!(f, "Preset: {preset}");
                let _ = writeln!(f, "Protocol: RAW");
            }
            let now = unix_now();
            let _ = writeln!(
                f,
                "# ts={} rssi={:.1} proto={} hex={} detail={}",
                now,
                burst.rssi_dbm,
                san(&burst.proto_hint),
                san(&burst.hex_sig),
                san(&burst.detail)
            );
            for chunk in burst.raw_pulses_us.chunks(128) {
                let line: Vec<String> = chunk.iter().map(|v| v.to_string()).collect();
                let _ = writeln!(f, "RAW_Data: {}", line.join(" "));
            }
        }
    }

    /// Append a per-burst time-series observation for PC Proximity Radar & Stationary/Passing analysis.
    pub fn log_burst_event(&mut self, band_id: &str, burst: &BurstCapture) {
        let now = unix_now();
        let qfreq = ((burst.freq_hz + 12_500) / 25_000) * 25_000;
        let key = (band_id.to_string(), qfreq);
        if let Some(&prev) = self.last_event_ts.get(&key)
            && now.saturating_sub(prev) < 1
        {
            return;
        }
        self.last_event_ts.insert(key, now);

        let need_hdr = !self.events_path.exists();
        if let Ok(mut f) = fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.events_path)
        {
            use std::io::Write;
            if need_hdr {
                let _ = writeln!(
                    f,
                    "# ts\tzone\tband\tfreq_hz\trssi_dbm\tproto\thex_sig\tdetail\tpulses\tshort_us\tlong_us\twaveform_hex"
                );
            }
            let wf_hex = pack_waveform_hex(&burst.waveform);
            let _ = writeln!(
                f,
                "{}\t{}\t{}\t{}\t{:.1}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
                now,
                san(&self.active_zone.name),
                san(band_id),
                burst.freq_hz,
                burst.rssi_dbm,
                san(&burst.proto_hint),
                san(&burst.hex_sig),
                san(&burst.detail),
                burst.pulses,
                burst.short_us,
                burst.long_us,
                wf_hex,
            );
        }
    }

    fn migrate_legacy_capseek(data_dir: &Path, zones_dir: &Path, nfc_path: &Path) {
        let Some(parent) = data_dir.parent() else {
            return;
        };
        let legacy = parent.join("capseek");
        if !legacy.exists() || legacy == data_dir {
            return;
        }
        if !nfc_path.exists() {
            let old_nfc = legacy.join("nfc_tags.tsv");
            if old_nfc.exists() {
                let _ = fs::copy(&old_nfc, nfc_path);
            }
        }
        let has_zones = fs::read_dir(zones_dir)
            .map(|mut rd| rd.next().is_some())
            .unwrap_or(false);
        if !has_zones {
            let old_zones = legacy.join("zones");
            if let Ok(rd) = fs::read_dir(&old_zones) {
                for entry in rd.flatten() {
                    let p = entry.path();
                    if p.extension().and_then(|s| s.to_str()) == Some("tsv")
                        && let Some(name) = p.file_name()
                    {
                        let _ = fs::copy(&p, zones_dir.join(name));
                    }
                }
            }
        }
    }

    pub fn save_zone(&mut self) {
        if self.active_zone.dirty {
            let _ = Self::save_zone_file(&self.zones_dir, &self.active_zone);
            self.active_zone.dirty = false;
            self.zones = Self::scan_zones(&self.zones_dir);
        }
    }

    pub fn switch_zone(&mut self, id: &str) {
        self.save_zone();
        self.active_zone = Self::load_zone_file(&self.zones_dir, id)
            .unwrap_or_else(|| SubZone::new(id.to_string(), id.to_string()));
        self.zones = Self::scan_zones(&self.zones_dir);
    }

    pub fn create_zone(&mut self, name: &str) -> String {
        self.save_zone();
        let mut id = String::from("zone-1");
        for n in 1..=999 {
            let cand = format!("zone-{n}");
            if !self.zones.iter().any(|z| z.id == cand) {
                id = cand;
                break;
            }
        }
        let mut z = SubZone::new(id.clone(), name.to_string());
        let _ = Self::save_zone_file(&self.zones_dir, &z);
        z.dirty = false;
        self.active_zone = z;
        self.zones = Self::scan_zones(&self.zones_dir);
        id
    }

    pub fn rename_zone(&mut self, id: &str, name: &str) {
        let clean = name.trim();
        if clean.is_empty() {
            return;
        }
        if self.active_zone.id == id {
            self.active_zone.name = clean.to_string();
            self.active_zone.dirty = true;
            self.save_zone();
        } else if let Some(mut z) = Self::load_zone_file(&self.zones_dir, id) {
            z.name = clean.to_string();
            let _ = Self::save_zone_file(&self.zones_dir, &z);
            self.zones = Self::scan_zones(&self.zones_dir);
        }
    }

    pub fn delete_zone(&mut self, id: &str) -> bool {
        if self.active_zone.id == id {
            return false;
        }
        let _ = fs::remove_file(self.zones_dir.join(format!("{id}.tsv")));
        self.zones = Self::scan_zones(&self.zones_dir);
        true
    }

    pub fn record_nfc_tag(&mut self, tag: &NfcTagRead) -> bool {
        let now = unix_now();
        let dump_hex = encode_hex(&tag.dump_bytes);
        if let Some(existing) = self.nfc_tags.iter_mut().find(|t| t.uid_hex == tag.uid_hex) {
            if now.saturating_sub(existing.last_seen) >= 2 {
                existing.seen_count = existing.seen_count.saturating_add(1);
            }
            existing.last_seen = now;
            if !tag.tag_type.is_empty() {
                existing.tag_type = tag.tag_type.clone();
            }
            if !tag.ndef_text.is_empty() {
                existing.ndef_text = tag.ndef_text.clone();
            }
            if !dump_hex.is_empty() {
                existing.dump_hex = dump_hex;
            }
            let _ = self.save_nfc();
            return false;
        }
        self.nfc_tags.insert(
            0,
            SavedNfcTag {
                uid_hex: tag.uid_hex.clone(),
                tag_type: tag.tag_type.clone(),
                atqa: tag.atqa.clone(),
                sak: tag.sak.clone(),
                ndef_text: tag.ndef_text.clone(),
                label: String::new(),
                seen_count: 1,
                last_seen: now,
                dump_hex,
            },
        );
        let _ = self.save_nfc();
        true
    }

    pub fn rename_nfc_tag(&mut self, uid_hex: &str, label: &str) {
        if let Some(t) = self.nfc_tags.iter_mut().find(|t| t.uid_hex == uid_hex) {
            t.label = label.trim().to_string();
            let _ = self.save_nfc();
        }
    }

    pub fn delete_nfc_tag(&mut self, uid_hex: &str) {
        self.nfc_tags.retain(|t| t.uid_hex != uid_hex);
        let _ = self.save_nfc();
    }

    fn save_nfc(&self) -> std::io::Result<()> {
        let mut out = String::from("# uid\ttype\tatqa\tsak\tseen\tlast\tlabel\tndef\tdump_hex\n");
        for t in &self.nfc_tags {
            out.push_str(&format!(
                "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                san(&t.uid_hex),
                san(&t.tag_type),
                san(&t.atqa),
                san(&t.sak),
                t.seen_count,
                t.last_seen,
                san(&t.label),
                san(&t.ndef_text),
                san(&t.dump_hex),
            ));
        }
        let tmp = self.nfc_path.with_extension("tmp");
        fs::write(&tmp, out)?;
        fs::rename(tmp, &self.nfc_path)
    }

    fn load_nfc_file(path: &Path) -> Vec<SavedNfcTag> {
        let Ok(text) = fs::read_to_string(path) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for raw in text.lines() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let c: Vec<&str> = line.split('\t').collect();
            if c.len() < 6 {
                continue;
            }
            out.push(SavedNfcTag {
                uid_hex: c[0].to_string(),
                tag_type: c[1].to_string(),
                atqa: c[2].to_string(),
                sak: c[3].to_string(),
                seen_count: c[4].parse().unwrap_or(1),
                last_seen: c[5].parse().unwrap_or(0),
                label: c.get(6).copied().unwrap_or("").to_string(),
                ndef_text: c.get(7).copied().unwrap_or("").to_string(),
                dump_hex: c.get(8).copied().unwrap_or("").to_string(),
            });
        }
        out
    }

    fn scan_zones(dir: &Path) -> Vec<ZoneSummary> {
        let mut out = Vec::new();
        if let Ok(rd) = fs::read_dir(dir) {
            for e in rd.flatten() {
                let p = e.path();
                if p.extension().and_then(|s| s.to_str()) != Some("tsv") {
                    continue;
                }
                if let Some(stem) = p.file_stem().and_then(|s| s.to_str())
                    && let Some(z) = Self::load_zone_file(dir, stem)
                {
                    out.push(ZoneSummary {
                        id: z.id,
                        name: z.name,
                        signal_count: z.signals.len(),
                    });
                }
            }
        }
        out.sort_by(|a, b| a.id.cmp(&b.id));
        out
    }

    fn load_zone_file(dir: &Path, id: &str) -> Option<SubZone> {
        let text = fs::read_to_string(dir.join(format!("{id}.tsv"))).ok()?;
        let mut name = id.to_string();
        let mut signals = BTreeMap::new();
        for raw in text.lines() {
            let line = raw.trim();
            if line.is_empty() {
                continue;
            }
            if let Some(m) = line.strip_prefix('#') {
                if let Some(v) = m.trim().strip_prefix("name=") {
                    name = v.to_string();
                }
                continue;
            }
            let c: Vec<&str> = line.split('\t').collect();
            if c.len() < 7 {
                continue;
            }
            let Ok(freq_hz) = c[1].parse::<u32>() else {
                continue;
            };
            let band_id = c[0].to_string();
            let qfreq = ((freq_hz + 12_500) / 25_000) * 25_000;
            signals.insert(
                (band_id.clone(), qfreq),
                SubSignalEntry {
                    band_id,
                    freq_hz,
                    hits: c[2].parse().unwrap_or(1),
                    peak_rssi_dbm: c[3].parse().unwrap_or(-80.0),
                    last_seen: c[4].parse().unwrap_or(0),
                    proto_hint: c[5].to_string(),
                    hex_sig: c[6].to_string(),
                    skipped: c.get(7).copied().unwrap_or("0") == "1",
                    label: c.get(8).copied().unwrap_or("").to_string(),
                    detail: c.get(9).copied().unwrap_or("").to_string(),
                    waveform_hex: c.get(10).copied().unwrap_or("").to_string(),
                    pulses: c.get(11).and_then(|v| v.parse().ok()).unwrap_or(0),
                    short_us: c.get(12).and_then(|v| v.parse().ok()).unwrap_or(0),
                    long_us: c.get(13).and_then(|v| v.parse().ok()).unwrap_or(0),
                },
            );
        }
        Some(SubZone {
            id: id.to_string(),
            name,
            signals,
            dirty: false,
        })
    }

    fn save_zone_file(dir: &Path, z: &SubZone) -> std::io::Result<()> {
        fs::create_dir_all(dir)?;
        let mut out = format!("# name={}\n", san(&z.name));
        for e in z.signals.values() {
            out.push_str(&format!(
                "{}\t{}\t{}\t{:.1}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                san(&e.band_id),
                e.freq_hz,
                e.hits,
                e.peak_rssi_dbm,
                e.last_seen,
                san(&e.proto_hint),
                san(&e.hex_sig),
                if e.skipped { 1 } else { 0 },
                san(&e.label),
                san(&e.detail),
                san(&e.waveform_hex),
                e.pulses,
                e.short_us,
                e.long_us,
            ));
        }
        let target = dir.join(format!("{}.tsv", z.id));
        let tmp = dir.join(format!(".{}.tmp", z.id));
        fs::write(&tmp, out)?;
        fs::rename(tmp, target)
    }
}

fn pack_waveform_hex(wf: &[u8]) -> String {
    let mut bytes = [0u8; 16];
    for (i, &b) in wf.iter().take(128).enumerate() {
        if b != 0 {
            bytes[i / 8] |= 1 << (7 - (i % 8));
        }
    }
    encode_hex(&bytes)
}

pub fn encode_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write;
        let _ = write!(&mut s, "{b:02X}");
    }
    s
}

pub fn decode_hex(s: &str) -> Vec<u8> {
    let clean: String = s.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    let mut out = Vec::with_capacity(clean.len() / 2);
    for i in (0..clean.len().saturating_sub(1)).step_by(2) {
        if let Ok(v) = u8::from_str_radix(&clean[i..i + 2], 16) {
            out.push(v);
        }
    }
    out
}

fn san(s: &str) -> String {
    s.replace(['\t', '\r', '\n'], " ")
}

fn unix_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}
