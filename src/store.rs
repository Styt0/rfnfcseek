//! Persistent Zone storage for Sub-GHz learned bursts + Saved NFC Tag vault.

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
}

pub struct CapStore {
    zones_dir: PathBuf,
    nfc_path: PathBuf,
    pub active_zone: SubZone,
    pub zones: Vec<ZoneSummary>,
    pub nfc_tags: Vec<SavedNfcTag>,
}

impl CapStore {
    pub fn open(data_dir: &Path, zone_id: &str) -> Self {
        let zones_dir = data_dir.join("zones");
        let _ = fs::create_dir_all(&zones_dir);
        let nfc_path = data_dir.join("nfc_tags.tsv");
        let active_zone = Self::load_zone_file(&zones_dir, zone_id).unwrap_or_else(|| {
            let z = SubZone::new(zone_id.to_string(), "Home".to_string());
            let _ = Self::save_zone_file(&zones_dir, &z);
            z
        });
        let zones = Self::scan_zones(&zones_dir);
        let nfc_tags = Self::load_nfc_file(&nfc_path);
        Self {
            zones_dir,
            nfc_path,
            active_zone,
            zones,
            nfc_tags,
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
        if let Some(existing) = self.nfc_tags.iter_mut().find(|t| t.uid_hex == tag.uid_hex) {
            if now.saturating_sub(existing.last_seen) >= 2 {
                existing.seen_count = existing.seen_count.saturating_add(1);
            }
            existing.last_seen = now;
            if !tag.ndef_text.is_empty() {
                existing.ndef_text = tag.ndef_text.clone();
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
        let mut out = String::from("# uid\ttype\tatqa\tsak\tseen\tlast\tlabel\tndef\n");
        for t in &self.nfc_tags {
            out.push_str(&format!(
                "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                san(&t.uid_hex),
                san(&t.tag_type),
                san(&t.atqa),
                san(&t.sak),
                t.seen_count,
                t.last_seen,
                san(&t.label),
                san(&t.ndef_text),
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
                "{}\t{}\t{}\t{:.1}\t{}\t{}\t{}\t{}\t{}\t{}\n",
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
            ));
        }
        let target = dir.join(format!("{}.tsv", z.id));
        let tmp = dir.join(format!(".{}.tmp", z.id));
        fs::write(&tmp, out)?;
        fs::rename(tmp, target)
    }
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
