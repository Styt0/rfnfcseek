//! RfNfcSeek — Sub-GHz (CC1101) Monitor & Full NFC Suite (ST25R3916) for Cardputer Zero Cap.
//!
//! Built on Gh0st OS SDK v1 (`gh0st-app`):
//! - Sub-GHz CC1101 (`/dev/spidev0.1`): 433/868/315/915 ISM & PMR446 RSSI sweep + OOK/FSK burst
//!   decoder (EV1527, Nexus Weather), waveform inspector, and persistent location Zones.
//! - Full NFC Suite ST25R3916 (`/dev/spidev0.2`): ISO14443A 4/7/10-byte UID + deep Type 2 memory
//!   dump + NDEF URI/Text writer + Tag Copy + Magic Gen1A/Gen2 UID Clone + Hardware Card Emulation
//!   + Hex & ASCII Dump Inspector + persistent Tag Vault.
//! - Active-only lifecycle automatically powers down the Cap 5V rail when paused or in background.

mod cc1101;
mod decoder;
mod engine;
mod spi;
mod st25r3916;
mod store;

use cc1101::{BurstCapture, SUB_BANDS, SubMod};
use decoder::WAVEFORM_LEN;
use engine::{CapCmd, CapConfig, CapEngine, CapMode, CapStatus, CapTelemetry, SPECTRUM_BINS};
use gh0st_app::gfx::Rect;
use gh0st_app::prelude::*;
use st25r3916::{EmulateProfile, NfcOpRequest};
use std::sync::{Arc, Mutex};
use store::{CapStore, SavedNfcTag, SubSignalEntry, ZoneSummary};

const KEY_BAND_IDX: &str = "rfnfcseek.band_idx";
const KEY_THRESH: &str = "rfnfcseek.thresh_db";
const KEY_ZONE_ID: &str = "rfnfcseek.zone_id";
const KEY_AWAKE: &str = "rfnfcseek.awake";
const KEY_DEMO: &str = "rfnfcseek.demo";

// Main page commands
const CMD_SWITCH_MODE: u32 = 1;
const CMD_TOGGLE_SCAN: u32 = 2;
const CMD_OPEN_LOG: u32 = 3;
const CMD_BAND: u32 = 4;
const CMD_SUB_MOD: u32 = 5;
const CMD_ZONES: u32 = 6;
const CMD_NFC_VAULT: u32 = 7;
const CMD_SOURCE: u32 = 8;
const CMD_RECONNECT: u32 = 9;
const CMD_KEEP_AWAKE: u32 = 10;
const CMD_INSPECT_BURST: u32 = 11;
const CMD_DEEP_CAPTURE: u32 = 12;
const CMD_DEEP_DURATION: u32 = 13;
const CMD_DEEP_BW: u32 = 14;
const CMD_ANALYZER: u32 = 15;
const CMD_CLEAR_PEAKS: u32 = 16;
const CMD_TOGGLE_WFALL: u32 = 17;
const CMD_TOGGLE_MAXHOLD: u32 = 18;
const CMD_BASELINE: u32 = 19;
const CMD_DELTA_VIEW: u32 = 28;
const CMD_CAPTURES_TX: u32 = 29;
const CAP_TX_CONFIRM: u32 = 401;

const WFALL_ROWS: usize = 22;

#[inline]
fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    (((r as u16) >> 3) << 11) | (((g as u16) >> 2) << 5) | ((b as u16) >> 3)
}

/// Thermal RF colormap (0..100 -> deep navy -> cyan -> green -> yellow -> red).
fn thermal_color(val: u8) -> u16 {
    let v = val.min(100) as i32;
    let (r, g, b) = if v < 25 {
        (4, 10 + v * 3, 28 + v * 6)
    } else if v < 50 {
        let t = v - 25;
        (4, 85 + t * 6, 178 - t * 4)
    } else if v < 75 {
        let t = v - 50;
        (t * 10, 235, 78 - t * 3)
    } else {
        let t = v - 75;
        (250, (235 - t * 8).max(20), 0)
    };
    rgb565(r as u8, g as u8, b as u8)
}

// NFC Suite commands on main page
const CMD_NFC_WRITE_URI: u32 = 20;
const CMD_NFC_WRITE_TXT: u32 = 21;
const CMD_NFC_COPY: u32 = 22;
const CMD_NFC_CLONE_MAGIC: u32 = 23;
const CMD_NFC_EMULATE: u32 = 24;
const CMD_NFC_HEX: u32 = 25;
const CMD_NFC_ERASE: u32 = 26;
const CMD_NFC_CANCEL: u32 = 27;

// Sub-page commands
const LOG_SKIP: u32 = 101;
const LOG_CLEAR: u32 = 102;
const LOG_DEEP_REC: u32 = 103;
const NFC_RENAME: u32 = 201;
const NFC_DELETE: u32 = 202;
const DET_EMUL: u32 = 210;
const DET_COPY: u32 = 211;
const DET_CLONE: u32 = 212;
const DET_HEX: u32 = 213;
const ZN_NEW: u32 = 301;
const ZN_RENAME: u32 = 302;
const ZN_DELETE: u32 = 303;

#[derive(Debug, Clone)]
enum Pending {
    TuneSub(u32),
    DeepCaptureSub(u32),
    TxSub(u32, Vec<i32>, String),
    ZoneChanged,
    NfcOp(NfcOpRequest, String),
    NfcEmulate(EmulateProfile),
}

fn fmt_mhz(hz: u32) -> String {
    let m = hz / 1_000_000;
    let k = (hz % 1_000_000) / 1_000;
    format!("{m}.{k:03}")
}

struct RfNfcSeekPage {
    sim_mode: bool,
    mode: CapMode,
    scanning: bool,
    band_idx: usize,
    sub_mod: SubMod,
    freq_hz: u32,
    threshold_db: i32,
    deep_duration_s: u32,
    deep_narrow_bw: bool,
    analyzer_view: bool,
    show_max_hold: bool,
    show_waterfall: bool,
    marker_bin: usize,
    waterfall: Vec<[u8; SPECTRUM_BINS]>,
    baseline_dbm: Option<[f32; SPECTRUM_BINS]>,
    baseline_accum: [f32; SPECTRUM_BINS],
    baseline_left: u8,
    delta_view: bool,
    last_sweep_seen: u32,
    use_demo: bool,
    keep_awake: bool,
    zone_id: String,
    ctx_str: String,

    store: Option<Arc<Mutex<CapStore>>>,
    pending: Arc<Mutex<Option<Pending>>>,
    engine: Option<CapEngine>,
    timer: Option<Timer>,
    tel: CapTelemetry,
    last_seq: u64,
}

impl RfNfcSeekPage {
    fn new(sim_mode: bool) -> Self {
        let b = &SUB_BANDS[0];
        let cfg = CapConfig {
            demo: sim_mode,
            mode: CapMode::SubGhz,
            scanning: true,
            band_idx: 0,
            sub_mod: b.default_mod,
            freq_hz: b.default_hz,
            threshold_db: 14,
        };
        Self {
            sim_mode,
            mode: CapMode::SubGhz,
            scanning: true,
            band_idx: 0,
            sub_mod: b.default_mod,
            freq_hz: b.default_hz,
            threshold_db: 14,
            deep_duration_s: 120,
            deep_narrow_bw: false,
            analyzer_view: false,
            show_max_hold: true,
            show_waterfall: true,
            marker_bin: SPECTRUM_BINS / 2,
            waterfall: Vec::with_capacity(WFALL_ROWS),
            baseline_dbm: None,
            baseline_accum: [0.0; SPECTRUM_BINS],
            baseline_left: 0,
            delta_view: false,
            last_sweep_seen: 0,
            use_demo: sim_mode,
            keep_awake: false,
            zone_id: "zone-1".into(),
            ctx_str: b.name.into(),
            store: None,
            pending: Arc::new(Mutex::new(None)),
            engine: None,
            timer: None,
            tel: CapTelemetry::initial(&cfg, "Home"),
            last_seq: 0,
        }
    }

    fn marker_freq_hz(&self) -> u32 {
        let b = &SUB_BANDS[self.band_idx];
        let span = b.end_hz.saturating_sub(b.start_hz).max(1);
        b.start_hz
            + ((span as u64 * self.marker_bin.min(SPECTRUM_BINS - 1) as u64)
                / (SPECTRUM_BINS as u64 - 1)) as u32
    }

    fn refresh_ctx(&mut self) {
        self.ctx_str = match self.mode {
            CapMode::SubGhz => {
                if self.analyzer_view {
                    format!("RSSI Spec · {}", SUB_BANDS[self.band_idx].name)
                } else {
                    format!("{} · {}", self.tel.zone_name, SUB_BANDS[self.band_idx].name)
                }
            }
            CapMode::Nfc => match self.tel.status {
                CapStatus::NfcEmulating => "NFC Emulate".into(),
                CapStatus::NfcWriting => "NFC Write".into(),
                _ => "NFC 13.56 Suite".into(),
            },
        };
    }

    fn nfc_busy(&self) -> bool {
        matches!(self.tel.status, CapStatus::NfcWriting | CapStatus::NfcEmulating)
    }

    fn start_engine(&mut self, cx: &mut Cx) {
        if self.engine.is_some() {
            return;
        }
        let Some(store) = self.store.as_ref().cloned() else {
            return;
        };
        let zname = store
            .lock()
            .map(|s| s.active_zone.name.clone())
            .unwrap_or_else(|_| "Home".into());
        let cfg = CapConfig {
            demo: self.use_demo,
            mode: self.mode,
            scanning: self.scanning,
            band_idx: self.band_idx,
            sub_mod: self.sub_mod,
            freq_hz: self.freq_hz,
            threshold_db: self.threshold_db,
        };
        self.tel = CapTelemetry::initial(&cfg, &zname);
        self.refresh_ctx();
        self.engine = Some(CapEngine::start(cfg, store));
        if self.timer.is_none() {
            self.timer = Some(cx.every(90));
        }
    }

    fn stop_engine(&mut self, cx: &mut Cx) {
        if let Some(t) = self.timer.take() {
            cx.cancel(t);
        }
        if let Some(mut e) = self.engine.take() {
            e.shutdown();
        }
        if let Some(st) = self.store.as_ref()
            && let Ok(mut g) = st.lock()
        {
            g.save_zone();
        }
        self.tel.status = CapStatus::Paused;
    }

    fn save_settings(&self, cx: &mut Cx) {
        let s = cx.settings();
        s.set_str(KEY_BAND_IDX, &self.band_idx.to_string());
        s.set_str(KEY_THRESH, &self.threshold_db.to_string());
        s.set_str(KEY_ZONE_ID, &self.zone_id);
        s.set_bool(KEY_AWAKE, self.keep_awake);
        s.set_bool(KEY_DEMO, self.use_demo);
    }

    fn send(&self, cmd: CapCmd) {
        if let Some(e) = self.engine.as_ref() {
            e.send(cmd);
        }
    }
}

impl Page for RfNfcSeekPage {
    fn title(&self) -> &str {
        "RfNfcSeek"
    }

    fn icon(&self) -> &str {
        if self.mode == CapMode::Nfc {
            "nfc"
        } else {
            "radio"
        }
    }

    fn context(&self) -> Option<&str> {
        Some(&self.ctx_str)
    }

    fn status(&self) -> Option<(&str, Tone)> {
        match self.tel.status {
            CapStatus::Burst => Some(("BURST", Tone::Ok)),
            CapStatus::DeepCapture => Some(("REC", Tone::Critical)),
            CapStatus::TagFound => Some(("TAG", Tone::Ok)),
            CapStatus::NfcEmulating => Some(("EMUL", Tone::Ok)),
            CapStatus::NfcWriting => Some(("WRITE", Tone::Warning)),
            CapStatus::Scanning => Some(("MON", Tone::Info)),
            CapStatus::NfcPolling => Some(("NFC", Tone::Info)),
            CapStatus::Holding => Some(("HOLD", Tone::Warning)),
            CapStatus::Connecting => Some(("INIT", Tone::Info)),
            CapStatus::NoCap => Some(("NO CAP", Tone::Critical)),
            CapStatus::Paused => None,
        }
    }

    fn about(&self) -> &str {
        "Sub-GHz (CC1101) monitor & full NFC suite (ST25R3916: Read, Dump, Write, Copy, Magic Clone & Emulate). 5 switches Sub-GHz/NFC, 6 toggles Scan/Stop, 7 opens Log/Vault."
    }

    fn bars(&self) -> Bars {
        if self.mode == CapMode::SubGhz && self.analyzer_view {
            return Bars::top()
                .chip(5, Chip::new("radio", SUB_BANDS[self.band_idx].id).runs(CMD_BAND))
                .chip(6, Chip::new("rotate-ccw", "ClrPk").runs(CMD_CLEAR_PEAKS))
                .chip(
                    7,
                    Chip::new("layers", "Wfall")
                        .runs(CMD_TOGGLE_WFALL)
                        .on(self.show_waterfall),
                );
        }
        let mode_lbl = match self.mode {
            CapMode::SubGhz => "NFC",
            CapMode::Nfc => "SubGHz",
        };
        let (scan_lbl, scan_cmd, scan_on) = if self.mode == CapMode::Nfc && self.nfc_busy() {
            ("Stop", CMD_NFC_CANCEL, true)
        } else if self.mode == CapMode::SubGhz && self.tel.deep_active {
            ("Stop", CMD_DEEP_CAPTURE, true)
        } else {
            let lbl = match self.mode {
                CapMode::SubGhz => "Mon",
                CapMode::Nfc => "Poll",
            };
            (lbl, CMD_TOGGLE_SCAN, self.scanning)
        };
        let log_lbl = match self.mode {
            CapMode::SubGhz => "Log",
            CapMode::Nfc => "Vault",
        };
        Bars::top()
            .chip(5, Chip::new("repeat", mode_lbl).runs(CMD_SWITCH_MODE))
            .chip(6, Chip::new("radar", scan_lbl).runs(scan_cmd).on(scan_on))
            .chip(7, Chip::new("list", log_lbl).runs(CMD_OPEN_LOG))
    }

    fn commands(&self, c: &mut Commands) {
        let has_tag = self.tel.last_tag.is_some();
        let has_dump = self
            .tel
            .last_tag
            .as_ref()
            .is_some_and(|t| !t.dump_bytes.is_empty());

        c.group("RF + NFC Cap");
        c.add(Command::action(CMD_SWITCH_MODE, "Switch Sub-GHz / NFC").keys("m"));
        c.add(
            Command::action(CMD_INSPECT_BURST, "Inspect last burst")
                .keys("i")
                .opens()
                .enabled(self.tel.last_burst.is_some()),
        );
        c.add(Command::action(CMD_OPEN_LOG, "Sub-GHz signal log").keys("l").opens());
        c.add(Command::action(CMD_CAPTURES_TX, "Saved .sub Captures / TX").keys("r").opens());
        c.add(Command::action(CMD_NFC_VAULT, "NFC tag vault").keys("n").opens());
        c.add(Command::action(CMD_ZONES, "Sub-GHz zones").keys("o").opens());

        c.group("NFC Suite");
        c.add(Command::action(CMD_NFC_WRITE_URI, "Write NDEF URL").keys("w").opens());
        c.add(Command::action(CMD_NFC_WRITE_TXT, "Write NDEF Text").keys("t").opens());
        c.add(
            Command::action(CMD_NFC_COPY, "Copy last tag (NTAG)")
                .keys("c")
                .enabled(has_dump),
        );
        c.add(
            Command::action(CMD_NFC_CLONE_MAGIC, "Clone UID (Magic tag)")
                .keys("u")
                .enabled(has_tag),
        );
        c.add(
            Command::action(CMD_NFC_EMULATE, "Emulate last tag")
                .keys("e")
                .enabled(has_tag),
        );
        c.add(
            Command::action(CMD_NFC_HEX, "View NFC hex dump")
                .keys("x")
                .opens()
                .enabled(has_dump),
        );
        c.add(Command::action(CMD_NFC_ERASE, "Erase / format NTAG").keys("d").confirm());
        if self.nfc_busy() {
            c.add(Command::action(CMD_NFC_CANCEL, "Cancel NFC op / stop emul").keys("q"));
        }

        c.group("Sub-GHz Radio");
        c.add(Command::toggle(
            CMD_ANALYZER,
            "RSSI Spectrum Analyzer",
            self.analyzer_view,
        ).keys("a"));
        c.add(Command::action(CMD_CLEAR_PEAKS, "Clear Peak-Hold & Waterfall").keys("p"));
        c.add(Command::toggle(CMD_TOGGLE_WFALL, "Spectrum Waterfall", self.show_waterfall).keys("h"));
        c.add(Command::toggle(CMD_TOGGLE_MAXHOLD, "Max-Hold Trace", self.show_max_hold));
        c.add(Command::action(
            CMD_BASELINE,
            if self.baseline_dbm.is_some() {
                "Clear Baseline"
            } else {
                "Capture Baseline (4x)"
            },
        ).keys("b"));
        c.add(Command::toggle(
            CMD_DELTA_VIEW,
            "Delta Anomaly View (Live-Base)",
            self.delta_view,
        ).keys("v"));
        c.add(Command::action(
            CMD_DEEP_CAPTURE,
            if self.tel.deep_active {
                "Stop Deep Capture (.sub)"
            } else {
                "Focus & Deep Capture (.sub)"
            },
        ).keys("f"));
        c.add(Command::choice(
            CMD_DEEP_DURATION,
            "Capture Duration",
            match self.deep_duration_s {
                30 => "30 sec",
                300 => "5 min",
                _ => "2 min",
            },
        ).keys("y"));
        c.add(Command::choice(
            CMD_DEEP_BW,
            "Capture RX BW",
            if self.deep_narrow_bw { "116 kHz Narrow" } else { "203 kHz Wide" },
        ).keys("g"));
        c.add(Command::choice(CMD_BAND, "ISM Band", SUB_BANDS[self.band_idx].name).keys("b"));
        c.add(Command::choice(CMD_SUB_MOD, "Modulation", self.sub_mod.label()));

        c.group("System");
        c.add(Command::choice(
            CMD_SOURCE,
            "Hardware",
            if self.use_demo { "Demo Sim" } else { "Cap SPI" },
        ));
        c.add(Command::action(CMD_RECONNECT, "Reconnect Cap").keys("r"));
        c.add(Command::toggle(CMD_KEEP_AWAKE, "Keep screen on", self.keep_awake).keys("k"));
    }

    fn start(&mut self, cx: &mut Cx) {
        let s = cx.settings();
        if let Some(v) = s.get_str(KEY_BAND_IDX).and_then(|v| v.parse::<usize>().ok()) {
            self.band_idx = v.min(SUB_BANDS.len() - 1);
            self.freq_hz = SUB_BANDS[self.band_idx].default_hz;
            self.sub_mod = SUB_BANDS[self.band_idx].default_mod;
        }
        if let Some(v) = s.get_str(KEY_THRESH).and_then(|v| v.parse::<i32>().ok()) {
            self.threshold_db = v.clamp(6, 36);
        }
        if let Some(v) = s.get_str(KEY_ZONE_ID)
            && !v.is_empty()
        {
            self.zone_id = v.to_string();
        }
        self.keep_awake = s.get_bool(KEY_AWAKE).unwrap_or(false);
        if !self.sim_mode {
            self.use_demo = s.get_bool(KEY_DEMO).unwrap_or(false);
        }

        let store = CapStore::open(&cx.data_dir(), &self.zone_id);
        self.zone_id = store.active_zone.id.clone();
        self.store = Some(Arc::new(Mutex::new(store)));

        cx.keep_awake(self.keep_awake);
        self.start_engine(cx);
    }

    fn uncovered(&mut self, cx: &mut Cx) {
        let act = self.pending.lock().ok().and_then(|mut g| g.take());
        if let Some(st) = self.store.as_ref()
            && let Ok(g) = st.lock()
        {
            self.zone_id = g.active_zone.id.clone();
            self.tel.zone_name = g.active_zone.name.clone();
        }
        match act {
            Some(Pending::TuneSub(hz)) => {
                self.mode = CapMode::SubGhz;
                self.freq_hz = hz;
                self.scanning = false;
                self.send(CapCmd::SetMode(CapMode::SubGhz));
                self.send(CapCmd::TuneSub(hz));
            }
            Some(Pending::DeepCaptureSub(hz)) => {
                self.mode = CapMode::SubGhz;
                self.freq_hz = hz;
                self.scanning = false;
                self.send(CapCmd::StartDeepCapture {
                    freq_hz: hz,
                    duration_secs: self.deep_duration_s,
                    narrow_bw: self.deep_narrow_bw,
                });
            }
            Some(Pending::TxSub(hz, pulses, label)) => {
                self.mode = CapMode::SubGhz;
                self.freq_hz = hz;
                self.scanning = false;
                self.send(CapCmd::TxSubCapture {
                    freq_hz: hz,
                    pulses_us: pulses,
                    label,
                });
            }
            Some(Pending::ZoneChanged) => {
                self.save_settings(cx);
            }
            Some(Pending::NfcOp(op, label)) => {
                self.mode = CapMode::Nfc;
                self.scanning = true;
                self.send(CapCmd::NfcStartOp(op, label));
            }
            Some(Pending::NfcEmulate(profile)) => {
                self.mode = CapMode::Nfc;
                self.scanning = true;
                self.send(CapCmd::NfcStartEmulate(profile));
            }
            None => {}
        }
        self.refresh_ctx();
    }

    fn front(&mut self, in_front: bool, cx: &mut Cx) {
        if in_front {
            cx.keep_awake(self.keep_awake);
            self.start_engine(cx);
        } else {
            self.save_settings(cx);
            self.stop_engine(cx);
        }
    }

    fn stop(&mut self, cx: &mut Cx) {
        self.save_settings(cx);
        self.stop_engine(cx);
    }

    fn timer(&mut self, _: Timer, cx: &mut Cx) {
        if let Some(e) = self.engine.as_ref() {
            let snap = e.snapshot();
            if snap.seq != self.last_seq {
                self.last_seq = snap.seq;
                self.freq_hz = snap.freq_hz;
                self.scanning = snap.scanning;
                if snap.mode == CapMode::SubGhz
                    && snap.scanning
                    && snap.sweep_count != self.last_sweep_seen
                {
                    self.last_sweep_seen = snap.sweep_count;
                    if self.baseline_left > 0 {
                        for i in 0..SPECTRUM_BINS {
                            self.baseline_accum[i] += snap.spectrum_dbm[i];
                        }
                        self.baseline_left -= 1;
                        if self.baseline_left == 0 {
                            let mut base = [0.0f32; SPECTRUM_BINS];
                            for i in 0..SPECTRUM_BINS {
                                base[i] = self.baseline_accum[i] / 4.0;
                            }
                            self.baseline_dbm = Some(base);
                            cx.toast("Baseline ready (v=Delta)");
                        }
                    }
                    let row = if self.delta_view {
                        if let Some(base) = self.baseline_dbm.as_ref() {
                            let mut drow = [0u8; SPECTRUM_BINS];
                            for i in 0..SPECTRUM_BINS {
                                let d = (snap.spectrum_dbm[i] - base[i] - 1.5).max(0.0);
                                drow[i] = ((d / 28.0) * 100.0).clamp(0.0, 100.0) as u8;
                            }
                            drow
                        } else {
                            snap.spectrum
                        }
                    } else {
                        snap.spectrum
                    };
                    if self.waterfall.len() >= WFALL_ROWS {
                        self.waterfall.pop();
                    }
                    self.waterfall.insert(0, row);
                }
                self.tel = snap;
                self.refresh_ctx();
                cx.redraw();
            }
        }
    }

    fn command(&mut self, id: u32, step: Step, cx: &mut Cx) {
        match id {
            CMD_SWITCH_MODE => {
                self.mode = match self.mode {
                    CapMode::SubGhz => CapMode::Nfc,
                    CapMode::Nfc => CapMode::SubGhz,
                };
                self.scanning = true;
                self.refresh_ctx();
                self.send(CapCmd::SetMode(self.mode));
                self.send(CapCmd::SetScanning(true));
            }
            CMD_INSPECT_BURST => {
                if let Some(b) = self.tel.last_burst.clone() {
                    cx.push(BurstDetailPage { burst: b });
                }
            }
            CMD_TOGGLE_SCAN => {
                self.scanning = !self.scanning;
                self.send(CapCmd::SetScanning(self.scanning));
            }
            CMD_OPEN_LOG => {
                if let Some(st) = self.store.as_ref().cloned() {
                    match self.mode {
                        CapMode::SubGhz => cx.push(SubLogPage::new(
                            st,
                            Arc::clone(&self.pending),
                            self.band_idx,
                        )),
                        CapMode::Nfc => cx.push(NfcVaultPage::new(st, Arc::clone(&self.pending))),
                    }
                }
            }
            CMD_NFC_VAULT => {
                if let Some(st) = self.store.as_ref().cloned() {
                    cx.push(NfcVaultPage::new(st, Arc::clone(&self.pending)));
                }
            }
            CMD_ZONES => {
                if let Some(st) = self.store.as_ref().cloned() {
                    cx.push(ZonesPage::new(st, Arc::clone(&self.pending)));
                }
            }
            CMD_NFC_WRITE_URI => {
                let d = Dialog::text("Write NDEF URL", "https://cardputer.cc")
                    .value("https://")
                    .yes("write");
                cx.ask(CMD_NFC_WRITE_URI, d);
            }
            CMD_NFC_WRITE_TXT => {
                let d = Dialog::text("Write NDEF Text", "Hello from Cardputer Zero").yes("write");
                cx.ask(CMD_NFC_WRITE_TXT, d);
            }
            CMD_NFC_COPY => {
                if let Some(t) = self.tel.last_tag.clone() {
                    self.mode = CapMode::Nfc;
                    self.scanning = true;
                    let op = NfcOpRequest::CopyDump {
                        source_uid: t.uid_hex.clone(),
                        source_type: t.tag_type.clone(),
                        dump_bytes: t.dump_bytes,
                    };
                    self.send(CapCmd::NfcStartOp(op, format!("Copy {}", t.uid_hex)));
                    cx.toast("Hold blank NTAG near Cap…");
                }
            }
            CMD_NFC_CLONE_MAGIC => {
                if let Some(t) = self.tel.last_tag.clone() {
                    self.mode = CapMode::Nfc;
                    self.scanning = true;
                    let op = NfcOpRequest::CloneMagic {
                        uid_hex: t.uid_hex.clone(),
                        atqa: t.atqa.clone(),
                        sak: t.sak.clone(),
                        dump_bytes: t.dump_bytes,
                    };
                    self.send(CapCmd::NfcStartOp(op, format!("Magic Clone {}", t.uid_hex)));
                    cx.toast("Hold Magic tag near Cap…");
                }
            }
            CMD_NFC_EMULATE => {
                if let Some(t) = self.tel.last_tag.clone() {
                    self.mode = CapMode::Nfc;
                    self.scanning = true;
                    let prof = EmulateProfile {
                        uid_hex: t.uid_hex,
                        tag_type: t.tag_type,
                        atqa: t.atqa,
                        sak: t.sak,
                        ndef_text: t.ndef_text,
                        dump_bytes: t.dump_bytes,
                    };
                    self.send(CapCmd::NfcStartEmulate(prof));
                    cx.toast("Emulating card — hold to reader");
                }
            }
            CMD_NFC_HEX => {
                if let Some(t) = self.tel.last_tag.clone() {
                    cx.push(NfcHexPage::new(t.uid_hex, t.tag_type, t.dump_bytes));
                }
            }
            CMD_NFC_ERASE => {
                self.mode = CapMode::Nfc;
                self.scanning = true;
                self.send(CapCmd::NfcStartOp(
                    NfcOpRequest::EraseType2,
                    "Erase NTAG".into(),
                ));
                cx.toast("Hold target NTAG to erase…");
            }
            CMD_NFC_CANCEL => {
                self.send(CapCmd::NfcCancelOp);
                cx.toast("Stopped NFC operation");
            }
            CMD_DEEP_CAPTURE => {
                if self.tel.deep_active {
                    self.send(CapCmd::StopDeepCapture);
                    cx.toast("Deep Capture saved (.sub)");
                } else {
                    self.mode = CapMode::SubGhz;
                    self.scanning = false;
                    let target = self
                        .tel
                        .last_burst
                        .as_ref()
                        .map(|b| b.freq_hz)
                        .unwrap_or(self.freq_hz);
                    self.freq_hz = target;
                    self.send(CapCmd::StartDeepCapture {
                        freq_hz: target,
                        duration_secs: self.deep_duration_s,
                        narrow_bw: self.deep_narrow_bw,
                    });
                    cx.toast(&format!("REC {} MHz (50us .sub)", fmt_mhz(target)));
                }
            }
            CMD_DEEP_DURATION => {
                self.deep_duration_s = match self.deep_duration_s {
                    30 => 120,
                    120 => 300,
                    _ => 30,
                };
            }
            CMD_DEEP_BW => {
                self.deep_narrow_bw = !self.deep_narrow_bw;
                self.send(CapCmd::SetDeepNarrowBw(self.deep_narrow_bw));
            }
            CMD_ANALYZER => {
                self.analyzer_view = !self.analyzer_view;
                if self.analyzer_view {
                    self.mode = CapMode::SubGhz;
                    self.scanning = true;
                    self.send(CapCmd::SetMode(CapMode::SubGhz));
                    self.send(CapCmd::SetScanning(true));
                }
                self.refresh_ctx();
            }
            CMD_CLEAR_PEAKS => {
                self.waterfall.clear();
                self.send(CapCmd::ResetMaxHold);
                cx.toast("Max-Hold cleared");
            }
            CMD_TOGGLE_WFALL => {
                self.show_waterfall = !self.show_waterfall;
            }
            CMD_TOGGLE_MAXHOLD => {
                self.show_max_hold = !self.show_max_hold;
            }
            CMD_CAPTURES_TX => {
                if let Some(st) = self.store.as_ref().cloned() {
                    cx.push(CapturesTxPage::new(st, Arc::clone(&self.pending)));
                }
            }
            CMD_BASELINE => {
                if self.baseline_dbm.is_some() || self.baseline_left > 0 {
                    self.baseline_dbm = None;
                    self.baseline_left = 0;
                    self.delta_view = false;
                    cx.toast("Baseline cleared");
                } else {
                    self.baseline_accum = [0.0; SPECTRUM_BINS];
                    self.baseline_left = 4;
                    cx.toast("Capturing 4x baseline…");
                }
            }
            CMD_DELTA_VIEW => {
                if self.baseline_dbm.is_none() {
                    self.baseline_dbm = Some(self.tel.spectrum_dbm);
                    self.delta_view = true;
                    self.waterfall.clear();
                    cx.toast("Snap Baseline + Delta ON");
                } else {
                    self.delta_view = !self.delta_view;
                    self.waterfall.clear();
                }
            }
            CMD_BAND => {
                let len = SUB_BANDS.len();
                self.band_idx = match step {
                    Step::Prev => (self.band_idx + len - 1) % len,
                    _ => (self.band_idx + 1) % len,
                };
                self.freq_hz = SUB_BANDS[self.band_idx].default_hz;
                self.sub_mod = SUB_BANDS[self.band_idx].default_mod;
                self.waterfall.clear();
                self.baseline_dbm = None;
                self.baseline_left = 0;
                self.delta_view = false;
                self.refresh_ctx();
                self.send(CapCmd::SetBand(self.band_idx));
            }
            CMD_SUB_MOD => {
                self.sub_mod = match self.sub_mod {
                    SubMod::Ook => SubMod::Fsk2,
                    SubMod::Fsk2 => SubMod::Ook,
                };
                self.send(CapCmd::SetSubMod(self.sub_mod));
            }
            CMD_SOURCE => {
                self.use_demo = !self.use_demo;
                self.send(CapCmd::Reconnect(self.use_demo));
            }
            CMD_RECONNECT => {
                self.send(CapCmd::Reconnect(self.use_demo));
                cx.toast("Reconnecting Cap SPI…");
            }
            CMD_KEEP_AWAKE => {
                self.keep_awake = !self.keep_awake;
                cx.keep_awake(self.keep_awake);
            }
            _ => {}
        }
    }

    fn answer(&mut self, id: u32, answer: Answer, cx: &mut Cx) {
        if let Answer::Yes(val) = answer {
            let trimmed = val.trim().to_string();
            if trimmed.is_empty() {
                return;
            }
            match id {
                CMD_NFC_WRITE_URI => {
                    self.mode = CapMode::Nfc;
                    self.scanning = true;
                    self.send(CapCmd::NfcStartOp(
                        NfcOpRequest::WriteUri(trimmed.clone()),
                        format!("Write URL"),
                    ));
                    cx.toast("Hold target NTAG near Cap…");
                }
                CMD_NFC_WRITE_TXT => {
                    self.mode = CapMode::Nfc;
                    self.scanning = true;
                    self.send(CapCmd::NfcStartOp(
                        NfcOpRequest::WriteText(trimmed),
                        "Write Text".into(),
                    ));
                    cx.toast("Hold target NTAG near Cap…");
                }
                _ => {}
            }
        }
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        if self.mode == CapMode::SubGhz && self.analyzer_view {
            match key {
                Key::Left => {
                    self.marker_bin = self.marker_bin.saturating_sub(2);
                    cx.redraw();
                }
                Key::Right => {
                    self.marker_bin = (self.marker_bin + 2).min(SPECTRUM_BINS - 1);
                    cx.redraw();
                }
                Key::Up => {
                    // Jump marker directly to strongest peak bin!
                    self.marker_bin = self.tel.peak_bin.min(SPECTRUM_BINS - 1);
                    cx.redraw();
                }
                Key::Down => {
                    self.show_max_hold = !self.show_max_hold;
                    cx.redraw();
                }
                Key::Enter => {
                    // Lock & start Deep Capture (.sub) on the exact Marker frequency!
                    let mhz = self.marker_freq_hz();
                    self.analyzer_view = false;
                    self.freq_hz = mhz;
                    self.scanning = false;
                    self.send(CapCmd::StartDeepCapture {
                        freq_hz: mhz,
                        duration_secs: self.deep_duration_s,
                        narrow_bw: self.deep_narrow_bw,
                    });
                    cx.toast(&format!("REC {} MHz (50us .sub)", fmt_mhz(mhz)));
                }
                _ => {}
            }
            return;
        }
        if self.mode == CapMode::SubGhz {
            match key {
                Key::Left => self.send(CapCmd::StepSub(-1)),
                Key::Right => self.send(CapCmd::StepSub(1)),
                Key::Up => {
                    self.threshold_db = (self.threshold_db + 2).min(36);
                    self.send(CapCmd::SetThreshold(self.threshold_db));
                }
                Key::Down => {
                    self.threshold_db = (self.threshold_db - 2).max(6);
                    self.send(CapCmd::SetThreshold(self.threshold_db));
                }
                Key::Enter => {
                    if self.tel.deep_active {
                        self.send(CapCmd::StopDeepCapture);
                    } else {
                        self.scanning = !self.scanning;
                        self.send(CapCmd::SetScanning(self.scanning));
                    }
                }
                _ => {}
            }
        } else if key == Key::Enter {
            if self.nfc_busy() {
                self.send(CapCmd::NfcCancelOp);
            } else {
                self.scanning = !self.scanning;
                self.send(CapCmd::SetScanning(self.scanning));
            }
        }
    }

    fn draw(&self, ui: &mut Ui) {
        let t = *ui.theme();
        let (x, w) = ui.column();

        match self.mode {
            CapMode::SubGhz if self.analyzer_view => {
                // Dedicated Full-Screen RSSI Spectrum Analyzer + Baseline/Delta Anomaly + Marker + Thermal Waterfall!
                let band = &SUB_BANDS[self.band_idx];
                let mbin = self.marker_bin.min(SPECTRUM_BINS - 1);
                let m_hz = self.marker_freq_hz();
                let m_live = self.tel.spectrum_dbm[mbin];
                let m_peak = self.tel.max_hold_dbm[mbin];
                let delta_on = self.delta_view && self.baseline_dbm.is_some();

                // 1. Marker readout header (16 px)
                let r1 = ui.take(16);
                let hdr = if let Some(base) = self.baseline_dbm.as_ref() {
                    let dm = m_live - base[mbin];
                    let tag = if dm >= 6.0 { "NEW!" } else if delta_on { "DELTA" } else { "BASE" };
                    format!(
                        "{} {}MHz {:+.0}dB PK:{:.0} {}",
                        if delta_on { "dMKR" } else { "MKR" },
                        fmt_mhz(m_hz),
                        dm,
                        m_peak,
                        tag
                    )
                } else if self.baseline_left > 0 {
                    format!("CAPTURING BASELINE ({} left)…", self.baseline_left)
                } else {
                    format!(
                        "MKR {}MHz  {:.0}dBm  PK:{:.0}  FLR:{:.0}",
                        fmt_mhz(m_hz),
                        m_live,
                        m_peak,
                        self.tel.noise_dbm
                    )
                };
                let hdr_col = if self.baseline_dbm.is_some_and(|b| m_live - b[mbin] >= 6.0) {
                    t.c.tone(Tone::Critical)
                } else {
                    t.c.accent
                };
                t.f.small_bold.draw_elided(ui.canvas(), x, r1.y + 11, &hdr, w, hdr_col);

                // 2. Spectrum plot (54 px if waterfall on, 94 px if spectrum-only)
                let spec_h = if self.show_waterfall { 54 } else { 94 };
                let r2 = ui.take(spec_h);
                let sbox = Rect::new(x, r2.y + 1, w, r2.h - 2);
                ui.canvas().round_rect(sbox, 3, t.c.surface);

                let ix = sbox.x + 2;
                let iy = sbox.y + 2;
                let iw = (sbox.w - 4).max(1);
                let ih = (sbox.h - 4).max(1);

                // Y mapping: Absolute (-110..-35 dBm) or Delta (0..+36 dB)
                let val_to_y = |v: f32| -> i32 {
                    let norm = if delta_on {
                        (v / 36.0).clamp(0.0, 1.0)
                    } else {
                        ((v + 110.0) / 75.0).clamp(0.0, 1.0)
                    };
                    iy + ih - (norm * ih as f32) as i32
                };
                if delta_on {
                    for ref_d in [10.0f32, 20.0, 30.0] {
                        let gy = val_to_y(ref_d);
                        ui.canvas().fill(Rect::new(ix, gy, iw, 1), rgb565(32, 42, 58));
                    }
                    let ty = val_to_y(6.0);
                    ui.canvas().fill(Rect::new(ix, ty, iw, 1), rgb565(160, 48, 48));
                } else {
                    for ref_dbm in [-50.0f32, -75.0, -100.0] {
                        let gy = val_to_y(ref_dbm);
                        ui.canvas().fill(Rect::new(ix, gy, iw, 1), rgb565(32, 42, 58));
                    }
                    let flr_y = val_to_y(self.tel.noise_dbm);
                    ui.canvas().fill(Rect::new(ix, flr_y, iw, 1), rgb565(55, 72, 95));
                }

                // Live RSSI (or Delta) bars + Baseline trace + Red Anomaly highlight + Max-Hold
                for i in 0..SPECTRUM_BINS {
                    let bx0 = ix + (i as i32 * iw) / SPECTRUM_BINS as i32;
                    let bx1 = ix + ((i + 1) as i32 * iw) / SPECTRUM_BINS as i32;
                    let bw = (bx1 - bx0).max(1);

                    let base_v = self.baseline_dbm.map(|b| b[i]);
                    let delta_v = base_v.map(|b| self.tel.spectrum_dbm[i] - b).unwrap_or(0.0);
                    let is_anom = base_v.is_some() && delta_v >= 6.0;

                    let plot_v = if delta_on { delta_v.max(0.0) } else { self.tel.spectrum_dbm[i] };
                    let live_y = val_to_y(plot_v);
                    let bh = (iy + ih - live_y).max(0);
                    if bh > 0 {
                        let snr = self.tel.spectrum_dbm[i] - self.tel.noise_dbm;
                        let col = if is_anom {
                            t.c.tone(Tone::Critical)
                        } else if snr >= self.tel.threshold_db as f32 {
                            t.c.tone(Tone::Ok)
                        } else {
                            t.c.accent
                        };
                        ui.canvas().fill(Rect::new(bx0, live_y, bw, bh), col);
                    }
                    if let Some(bv) = base_v {
                        if !delta_on {
                            let by = val_to_y(bv);
                            ui.canvas().fill(Rect::new(bx0, by, bw, 1), rgb565(45, 212, 191));
                        }
                        if is_anom {
                            ui.canvas().fill(Rect::new(bx0, iy, bw, 3), t.c.tone(Tone::Critical));
                        }
                    }
                    if self.show_max_hold {
                        let pk_v = if delta_on {
                            (self.tel.max_hold_dbm[i] - base_v.unwrap_or(self.tel.noise_dbm)).max(0.0)
                        } else {
                            self.tel.max_hold_dbm[i]
                        };
                        let pk_y = val_to_y(pk_v);
                        ui.canvas().fill(Rect::new(bx0, pk_y, bw, 2), t.c.tone(Tone::Warning));
                    }
                }

                // Vertical Marker cursor line
                let mx = ix + (mbin as i32 * iw) / SPECTRUM_BINS as i32;
                ui.canvas().fill(Rect::new(mx, iy, 1, ih), t.c.tone(Tone::Critical));

                // 3. Optional Scrolling Thermal Waterfall (42 px)
                if self.show_waterfall {
                    let r3 = ui.take(42);
                    let wbox = Rect::new(x, r3.y + 2, w, r3.h - 3);
                    ui.canvas().fill(wbox, rgb565(6, 10, 18));
                    let wx = wbox.x + 2;
                    let wy = wbox.y + 1;
                    let ww = (wbox.w - 4).max(1);
                    let row_h = ((wbox.h - 2) / WFALL_ROWS as i32).max(1);
                    for (ri, row) in self.waterfall.iter().take(WFALL_ROWS).enumerate() {
                        let ry = wy + ri as i32 * row_h;
                        if ry + row_h > wbox.y + wbox.h {
                            break;
                        }
                        for (i, &val) in row.iter().enumerate() {
                            let bx0 = wx + (i as i32 * ww) / SPECTRUM_BINS as i32;
                            let bx1 = wx + ((i + 1) as i32 * ww) / SPECTRUM_BINS as i32;
                            ui.canvas().fill(
                                Rect::new(bx0, ry, (bx1 - bx0).max(1), row_h),
                                thermal_color(val),
                            );
                        }
                    }
                    // Marker tick on waterfall too
                    ui.canvas().fill(Rect::new(mx, wy, 1, wbox.h - 2), rgb565(255, 255, 255));
                }

                // 4. Frequency axis footer (14 px)
                let r4 = ui.take(14);
                let s_lbl = fmt_mhz(band.start_hz);
                let c_lbl = "b=Base v=Delta Ent=Rec".to_string();
                let e_lbl = fmt_mhz(band.end_hz);
                t.f.small.draw(ui.canvas(), x, r4.y + 10, &s_lbl, t.c.muted);
                let ew = t.f.small.measure(&e_lbl);
                t.f.small.draw(ui.canvas(), x + w - ew, r4.y + 10, &e_lbl, t.c.muted);
                let cw = t.f.small.measure(&c_lbl);
                t.f.small.draw(ui.canvas(), x + (w - cw) / 2, r4.y + 10, &c_lbl, t.c.muted);
            }
            CapMode::SubGhz => {
                // 1. Frequency + modulation badge (30 px)
                let r1 = ui.take(30);
                let fstr = format!("{} MHz", fmt_mhz(self.tel.freq_hz));
                let fcol = if self.tel.status == CapStatus::Burst {
                    t.c.tone(Tone::Ok)
                } else if self.tel.deep_active {
                    t.c.tone(Tone::Critical)
                } else {
                    t.c.fg
                };
                t.f.big.draw(ui.canvas(), x, r1.y + 24, &fstr, fcol);

                let badge_s = if self.tel.deep_active {
                    format!("REC {}s", self.tel.deep_max_s.saturating_sub(self.tel.deep_elapsed_s))
                } else {
                    self.tel.sub_mod.label().to_string()
                };
                let badge = badge_s.as_str();
                let bw = t.f.small.measure(badge);
                let br = Rect::new(x + w - bw - 10, r1.y + 6, bw + 10, 17);
                ui.canvas().round_rect(br, 4, t.c.surface);
                let bcol = if self.tel.deep_active {
                    t.c.tone(Tone::Critical)
                } else {
                    t.c.accent
                };
                t.f.small.draw(ui.canvas(), br.x + 5, br.y + 12, badge, bcol);

                // 2. Last burst protocol + count (15 px)
                let r2 = ui.take(15);
                let cnt = if self.tel.deep_active {
                    format!("{}b/{}p", self.tel.deep_bursts, self.tel.deep_pulses)
                } else {
                    format!("{} logged", self.tel.learned_count)
                };
                let cw = t.f.small.measure(&cnt);
                t.f.small.draw(ui.canvas(), x + w - cw, r2.y + 11, &cnt, t.c.muted);
                let left_w = (w - cw - 8).max(40);
                if let Some(b) = &self.tel.last_burst {
                    let s = if !b.detail.is_empty() {
                        format!("{} · {}", b.proto_hint, b.detail)
                    } else {
                        format!("{} · {}", b.proto_hint, b.hex_sig)
                    };
                    t.f.small_bold.draw_elided(ui.canvas(), x, r2.y + 11, &s, left_w, t.c.accent);
                } else {
                    t.f.small.draw_elided(
                        ui.canvas(),
                        x,
                        r2.y + 11,
                        "Listening for Sub-GHz bursts…",
                        left_w,
                        t.c.muted,
                    );
                }

                // 3. RSSI bar + threshold marker (22 px)
                let r3 = ui.take(22);
                let snr = (self.tel.rssi_dbm - self.tel.noise_dbm).max(0.0);
                let lbl = format!(
                    "RSSI {:.0}dBm  THR +{}dB",
                    self.tel.rssi_dbm, self.tel.threshold_db
                );
                t.f.small.draw(ui.canvas(), x, r3.y + 9, &lbl, t.c.muted);

                let bar_y = r3.y + 13;
                let bar_h = 7;
                ui.canvas().round_rect(Rect::new(x, bar_y, w, bar_h), 2, t.c.surface);
                let frac = (snr / 45.0).clamp(0.0, 1.0);
                let fw = (w as f32 * frac) as i32;
                if fw > 1 {
                    let col = if self.tel.status == CapStatus::Burst {
                        t.c.tone(Tone::Ok)
                    } else {
                        t.c.accent
                    };
                    ui.canvas().round_rect(Rect::new(x, bar_y, fw, bar_h), 2, col);
                }
                let tx = x + ((w as f32) * (self.tel.threshold_db as f32 / 45.0).clamp(0.0, 1.0)) as i32;
                ui.canvas().fill(
                    Rect::new(tx.clamp(x, x + w - 2), bar_y - 2, 2, bar_h + 4),
                    t.c.tone(Tone::Warning),
                );

                // 4. 64-bar Sub-GHz RSSI spectrum (42 px)
                let r4 = ui.take(42);
                let sbox = Rect::new(x, r4.y + 3, w, r4.h - 5);
                ui.canvas().round_rect(sbox, 3, t.c.surface);
                let ix = sbox.x + 2;
                let iy = sbox.y + 2;
                let iw = (sbox.w - 4).max(1);
                let ih = (sbox.h - 4).max(1);
                for (i, &v) in self.tel.spectrum.iter().enumerate() {
                    let bx0 = ix + (i as i32 * iw) / SPECTRUM_BINS as i32;
                    let bx1 = ix + ((i + 1) as i32 * iw) / SPECTRUM_BINS as i32;
                    let bh = ((v as i32) * ih) / 100;
                    if bh > 0 {
                        let col = if v >= 45 { t.c.tone(Tone::Ok) } else { t.c.accent };
                        ui.canvas().fill(Rect::new(bx0, iy + ih - bh, (bx1 - bx0).max(1), bh), col);
                    }
                }

                // 5. Status line (18 px)
                let r5 = ui.take(18);
                let scol = if self.tel.status == CapStatus::NoCap {
                    t.c.tone(Tone::Critical)
                } else {
                    t.c.muted
                };
                t.f.small.draw_elided(ui.canvas(), x, r5.y + 12, &self.tel.status_line, w, scol);
            }
            CapMode::Nfc => {
                // Header row (24 px)
                let r1 = ui.take(24);
                let (hdr, hcol) = match self.tel.status {
                    CapStatus::NfcEmulating => ("Card Emulation Active", t.c.tone(Tone::Ok)),
                    CapStatus::NfcWriting => (
                        self.tel.nfc_op_label.as_deref().unwrap_or("NFC Write Ready"),
                        t.c.tone(Tone::Warning),
                    ),
                    CapStatus::TagFound => (
                        self.tel
                            .last_tag
                            .as_ref()
                            .map(|t| t.tag_type.as_str())
                            .unwrap_or("Tag Found"),
                        t.c.tone(Tone::Ok),
                    ),
                    _ => (
                        self.tel
                            .last_tag
                            .as_ref()
                            .map(|t| t.tag_type.as_str())
                            .unwrap_or("NFC 13.56 MHz Suite"),
                        t.c.fg,
                    ),
                };
                t.f.title.draw_elided(ui.canvas(), x, r1.y + 19, hdr, w, hcol);

                // Main NFC status / tag card (78 px)
                let card = ui.take(78);
                let cbox = Rect::new(x, card.y + 3, w, card.h - 6);
                ui.canvas().round_rect(cbox, 6, t.c.surface);

                if self.tel.status == CapStatus::NfcEmulating {
                    let uid = self.tel.emu_uid.as_deref().unwrap_or("--");
                    t.f.small.draw(ui.canvas(), cbox.x + 8, cbox.y + 15, "EMULATING ISO14443A UID", t.c.tone(Tone::Ok));
                    t.f.body_bold.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 34, uid, cbox.w - 16, t.c.accent);
                    if let Some(es) = &self.tel.emu_status {
                        let s1 = format!(
                            "Reader field: {} · Active: {} · Reads: {}",
                            if es.field_detected { "DETECTED" } else { "waiting" },
                            if es.reader_active { "YES" } else { "no" },
                            es.reads_served
                        );
                        t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 51, &s1, cbox.w - 16, t.c.fg);
                    }
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 65, "Hold Cap antenna to reader · Enter/6=Stop", cbox.w - 16, t.c.muted);
                } else if self.tel.status == CapStatus::NfcWriting {
                    let op_lbl = self.tel.nfc_op_label.as_deref().unwrap_or("Write");
                    t.f.body_bold.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 24, op_lbl, cbox.w - 16, t.c.tone(Tone::Warning));
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 44, "Hold target NFC tag close to the Cap…", cbox.w - 16, t.c.fg);
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 62, "Press Enter or chip 6 to cancel", cbox.w - 16, t.c.muted);
                } else if let Some(tag) = &self.tel.last_tag {
                    let dump_lbl = if !tag.dump_bytes.is_empty() {
                        format!("UID · {} B dump ({} pg)", tag.dump_bytes.len(), tag.dump_bytes.len() / 4)
                    } else {
                        "UID".into()
                    };
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 15, &dump_lbl, cbox.w - 16, t.c.muted);
                    t.f.body_bold.draw_elided(
                        ui.canvas(),
                        cbox.x + 8,
                        cbox.y + 33,
                        &tag.uid_hex,
                        cbox.w - 16,
                        t.c.accent,
                    );
                    let meta = format!("ATQA {} · SAK {} · {} in vault", tag.atqa, tag.sak, self.tel.nfc_count);
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 48, &meta, cbox.w - 16, t.c.muted);
                    if !tag.ndef_text.is_empty() {
                        let nd = format!("NDEF: {}", tag.ndef_text);
                        t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 63, &nd, cbox.w - 16, t.c.tone(Tone::Ok));
                    } else {
                        t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 63, "w=Write c=Copy u=Magic e=Emul x=Hex", cbox.w - 16, t.c.muted);
                    }
                } else {
                    t.f.body.draw_elided(
                        ui.canvas(),
                        cbox.x + 10,
                        cbox.y + 26,
                        "Hold an NFC tag near the Cap",
                        cbox.w - 20,
                        t.c.muted,
                    );
                    let sub = format!("Vault: {} saved tags · 7=Vault", self.tel.nfc_count);
                    t.f.small.draw(ui.canvas(), cbox.x + 10, cbox.y + 46, &sub, t.c.accent);
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 10, cbox.y + 62, "w=Write URL · t=Text · d=Erase", cbox.w - 20, t.c.muted);
                }

                // Footer status / last op feedback (20 px)
                let foot = ui.take(20);
                let scol = if self.tel.status == CapStatus::NoCap {
                    t.c.tone(Tone::Critical)
                } else if let Some(res) = &self.tel.nfc_op_result {
                    if res.ok {
                        t.c.tone(Tone::Ok)
                    } else {
                        t.c.tone(Tone::Warning)
                    }
                } else {
                    t.c.muted
                };
                t.f.small.draw_elided(ui.canvas(), x, foot.y + 13, &self.tel.status_line, w, scol);
            }
        }
    }
}

/// Page 2: Learned Sub-GHz signals in the current Zone & ISM band.
struct SubLogPage {
    store: Arc<Mutex<CapStore>>,
    pending: Arc<Mutex<Option<Pending>>>,
    band_idx: usize,
    list: List,
    items: Vec<SubSignalEntry>,
    ctx: String,
}

impl SubLogPage {
    fn new(store: Arc<Mutex<CapStore>>, pending: Arc<Mutex<Option<Pending>>>, band_idx: usize) -> Self {
        let mut this = Self {
            store,
            pending,
            band_idx,
            list: List::new(),
            items: Vec::new(),
            ctx: String::new(),
        };
        this.reload();
        this
    }

    fn reload(&mut self) {
        let b = &SUB_BANDS[self.band_idx];
        if let Ok(st) = self.store.lock() {
            self.ctx = format!("{} · {}", st.active_zone.name, b.name);
            self.items = st.active_zone.sorted_signals(b.id);
        }
    }
}

impl Page for SubLogPage {
    fn title(&self) -> &str {
        "Sub-GHz Log"
    }

    fn context(&self) -> Option<&str> {
        Some(&self.ctx)
    }

    fn bars(&self) -> Bars {
        Bars::top()
            .chip(
                6,
                Chip::new("radar", "Rec")
                    .runs(LOG_DEEP_REC)
                    .disabled(self.items.is_empty()),
            )
            .chip(
                7,
                Chip::new("ban", "Skip")
                    .runs(LOG_SKIP)
                    .disabled(self.items.is_empty()),
            )
    }

    fn commands(&self, c: &mut Commands) {
        c.group("Sub-GHz Log");
        c.add(Command::action(LOG_DEEP_REC, "Deep Capture (.sub) this freq").keys("f").enabled(!self.items.is_empty()));
        c.add(Command::action(LOG_SKIP, "Toggle skip").keys("7").enabled(!self.items.is_empty()));
        c.add(Command::action(LOG_CLEAR, "Clear band log").confirm().enabled(!self.items.is_empty()));
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        let bid = SUB_BANDS[self.band_idx].id;
        match id {
            LOG_DEEP_REC => {
                if let Some(it) = self.items.get(self.list.selected()).cloned() {
                    if let Ok(mut p) = self.pending.lock() {
                        *p = Some(Pending::DeepCaptureSub(it.freq_hz));
                    }
                    cx.back();
                }
            }
            LOG_SKIP => {
                if let Some(it) = self.items.get(self.list.selected()).cloned() {
                    if let Ok(mut st) = self.store.lock() {
                        st.active_zone.toggle_skip(bid, it.freq_hz);
                        st.save_zone();
                    }
                    self.reload();
                }
            }
            LOG_CLEAR => {
                if let Ok(mut st) = self.store.lock() {
                    st.active_zone.signals.retain(|(b, _), _| b != bid);
                    st.active_zone.dirty = true;
                    st.save_zone();
                }
                self.reload();
                cx.toast("Band log cleared");
            }
            _ => {}
        }
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        if let Some(Action::Open(idx)) = self.list.key(key)
            && let Some(it) = self.items.get(idx)
        {
            if let Ok(mut p) = self.pending.lock() {
                *p = Some(Pending::TuneSub(it.freq_hz));
            }
            cx.back();
        }
    }

    fn draw(&self, ui: &mut Ui) {
        if self.items.is_empty() {
            ui.notice(
                "radio",
                Some(Tone::Info),
                "No Sub-GHz bursts logged yet",
                "Run Monitor on 433 or 868 ISM to capture local sensors & remotes.",
                &[],
            );
            return;
        }
        let labels: Vec<String> = self
            .items
            .iter()
            .map(|e| format!("{} {}", fmt_mhz(e.freq_hz), e.proto_hint))
            .collect();
        let vals: Vec<String> = self
            .items
            .iter()
            .map(|e| {
                if e.skipped {
                    "SKIP".into()
                } else {
                    format!("{}x {:.0}dB", e.hits, e.peak_rssi_dbm)
                }
            })
            .collect();
        let rows: Vec<Row<'_>> = labels
            .iter()
            .zip(vals.iter())
            .map(|(l, v)| Row::link(l).value(v).icon("radio"))
            .collect();
        ui.list(&self.list, &rows);
    }
}

/// Page 3: Saved NFC Tag Vault (with quick actions into Emulate / Copy / Clone / Hex).
struct NfcVaultPage {
    store: Arc<Mutex<CapStore>>,
    pending: Arc<Mutex<Option<Pending>>>,
    list: List,
    items: Vec<SavedNfcTag>,
}

impl NfcVaultPage {
    fn new(store: Arc<Mutex<CapStore>>, pending: Arc<Mutex<Option<Pending>>>) -> Self {
        let mut this = Self {
            store,
            pending,
            list: List::new(),
            items: Vec::new(),
        };
        this.reload();
        this
    }

    fn reload(&mut self) {
        if let Ok(st) = self.store.lock() {
            self.items = st.nfc_tags.clone();
        }
    }
}

impl Page for NfcVaultPage {
    fn title(&self) -> &str {
        "NFC Vault"
    }

    fn bars(&self) -> Bars {
        Bars::top()
            .chip(
                5,
                Chip::new("nfc", "Emul")
                    .runs(DET_EMUL)
                    .disabled(self.items.is_empty()),
            )
            .chip(
                6,
                Chip::new("pencil", "Label")
                    .runs(NFC_RENAME)
                    .disabled(self.items.is_empty()),
            )
            .chip(
                7,
                Chip::new("trash-2", "Delete")
                    .runs(NFC_DELETE)
                    .danger()
                    .hold()
                    .disabled(self.items.is_empty()),
            )
    }

    fn commands(&self, c: &mut Commands) {
        c.group("NFC Tag");
        c.add(Command::action(DET_EMUL, "Emulate selected tag").keys("e").enabled(!self.items.is_empty()));
        c.add(Command::action(NFC_RENAME, "Label tag").keys("r").opens().enabled(!self.items.is_empty()));
        c.add(Command::action(NFC_DELETE, "Delete tag").confirm().enabled(!self.items.is_empty()));
    }

    fn uncovered(&mut self, cx: &mut Cx) {
        self.reload();
        // If NfcDetailPage queued an NFC operation (Emulate/Copy/Clone), pop straight back to main!
        let has_nfc_pending = self
            .pending
            .lock()
            .ok()
            .is_some_and(|g| matches!(*g, Some(Pending::NfcOp(_, _)) | Some(Pending::NfcEmulate(_))));
        if has_nfc_pending {
            cx.back();
        }
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        match id {
            DET_EMUL => {
                if let Some(t) = self.items.get(self.list.selected()).cloned() {
                    let prof = EmulateProfile {
                        uid_hex: t.uid_hex.clone(),
                        tag_type: t.tag_type.clone(),
                        atqa: t.atqa.clone(),
                        sak: t.sak.clone(),
                        ndef_text: t.ndef_text.clone(),
                        dump_bytes: t.dump_bytes(),
                    };
                    if let Ok(mut p) = self.pending.lock() {
                        *p = Some(Pending::NfcEmulate(prof));
                    }
                    cx.back();
                }
            }
            NFC_RENAME => {
                if let Some(t) = self.items.get(self.list.selected()) {
                    let d = Dialog::text("Tag label", "e.g. Office badge")
                        .value(&t.label)
                        .yes("save");
                    cx.ask(NFC_RENAME, d);
                }
            }
            NFC_DELETE => {
                if let Some(t) = self.items.get(self.list.selected()).cloned() {
                    if let Ok(mut st) = self.store.lock() {
                        st.delete_nfc_tag(&t.uid_hex);
                    }
                    self.reload();
                    cx.toast("Tag deleted");
                }
            }
            _ => {}
        }
    }

    fn answer(&mut self, id: u32, answer: Answer, cx: &mut Cx) {
        if let (NFC_RENAME, Answer::Yes(lbl)) = (id, answer)
            && let Some(t) = self.items.get(self.list.selected()).cloned()
        {
            if let Ok(mut st) = self.store.lock() {
                st.rename_nfc_tag(&t.uid_hex, &lbl);
            }
            self.reload();
            cx.toast("Tag labeled");
        }
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        if let Some(Action::Open(idx)) = self.list.key(key)
            && let Some(t) = self.items.get(idx).cloned()
        {
            cx.push(NfcDetailPage {
                tag: t,
                pending: Arc::clone(&self.pending),
            });
        }
    }

    fn draw(&self, ui: &mut Ui) {
        if self.items.is_empty() {
            ui.notice(
                "nfc",
                Some(Tone::Info),
                "No NFC tags scanned yet",
                "Switch to NFC mode (key 5) and hold a tag near the Cap.",
                &[],
            );
            return;
        }
        let labels: Vec<String> = self
            .items
            .iter()
            .map(|t| {
                if !t.label.is_empty() {
                    t.label.clone()
                } else {
                    t.uid_hex.clone()
                }
            })
            .collect();
        let vals: Vec<String> = self
            .items
            .iter()
            .map(|t| {
                let dlen = t.dump_hex.len() / 2;
                if dlen > 0 {
                    format!("{} · {}B", t.tag_type, dlen)
                } else {
                    format!("{} · {}x", t.tag_type, t.seen_count)
                }
            })
            .collect();
        let rows: Vec<Row<'_>> = labels
            .iter()
            .zip(vals.iter())
            .map(|(l, v)| Row::link(l).value(v).icon("nfc"))
            .collect();
        ui.list(&self.list, &rows);
    }
}

/// Page 4: Sub-GHz Location Zones.
struct ZonesPage {
    store: Arc<Mutex<CapStore>>,
    pending: Arc<Mutex<Option<Pending>>>,
    list: List,
    items: Vec<ZoneSummary>,
    active_id: String,
}

impl ZonesPage {
    fn new(store: Arc<Mutex<CapStore>>, pending: Arc<Mutex<Option<Pending>>>) -> Self {
        let mut this = Self {
            store,
            pending,
            list: List::new(),
            items: Vec::new(),
            active_id: String::new(),
        };
        this.reload();
        this
    }

    fn reload(&mut self) {
        if let Ok(mut st) = self.store.lock() {
            st.save_zone();
            self.active_id = st.active_zone.id.clone();
            self.items = st.zones.clone();
        }
    }
}

impl Page for ZonesPage {
    fn title(&self) -> &str {
        "Zones"
    }

    fn bars(&self) -> Bars {
        let can_del = self
            .items
            .get(self.list.selected())
            .is_some_and(|z| z.id != self.active_id);
        Bars::top()
            .chip(5, Chip::new("plus", "New").runs(ZN_NEW))
            .chip(6, Chip::new("pencil", "Rename").runs(ZN_RENAME))
            .chip(
                7,
                Chip::new("trash-2", "Delete")
                    .runs(ZN_DELETE)
                    .danger()
                    .hold()
                    .disabled(!can_del),
            )
    }

    fn commands(&self, c: &mut Commands) {
        c.group("Zones");
        c.add(Command::action(ZN_NEW, "New zone").keys("n"));
        c.add(Command::action(ZN_RENAME, "Rename zone").keys("r").opens());
        c.add(Command::action(ZN_DELETE, "Delete zone").confirm());
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        match id {
            ZN_NEW => {
                if let Ok(mut st) = self.store.lock() {
                    st.create_zone("New Zone");
                }
                if let Ok(mut p) = self.pending.lock() {
                    *p = Some(Pending::ZoneChanged);
                }
                self.reload();
                cx.toast("Created new zone");
                cx.back();
            }
            ZN_RENAME => {
                if let Some(z) = self.items.get(self.list.selected()) {
                    let d = Dialog::text("Zone name", "e.g. Home")
                        .value(&z.name)
                        .yes("save");
                    cx.ask(ZN_RENAME, d);
                }
            }
            ZN_DELETE => {
                if let Some(sel) = self.items.get(self.list.selected()).cloned() {
                    if let Ok(mut st) = self.store.lock() {
                        st.delete_zone(&sel.id);
                    }
                    self.reload();
                }
            }
            _ => {}
        }
    }

    fn answer(&mut self, id: u32, answer: Answer, cx: &mut Cx) {
        if let (ZN_RENAME, Answer::Yes(name)) = (id, answer)
            && let Some(sel) = self.items.get(self.list.selected()).cloned()
        {
            if let Ok(mut st) = self.store.lock() {
                st.rename_zone(&sel.id, &name);
            }
            if let Ok(mut p) = self.pending.lock() {
                *p = Some(Pending::ZoneChanged);
            }
            self.reload();
            cx.toast("Zone renamed");
        }
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        if let Some(Action::Open(idx)) = self.list.key(key)
            && let Some(sel) = self.items.get(idx).cloned()
        {
            if let Ok(mut st) = self.store.lock() {
                st.switch_zone(&sel.id);
            }
            if let Ok(mut p) = self.pending.lock() {
                *p = Some(Pending::ZoneChanged);
            }
            cx.toast(&format!("Zone: {}", sel.name));
            cx.back();
        }
    }

    fn draw(&self, ui: &mut Ui) {
        let labels: Vec<String> = self
            .items
            .iter()
            .map(|z| format!("{} ({} sig)", z.name, z.signal_count))
            .collect();
        let rows: Vec<Row<'_>> = labels
            .iter()
            .zip(self.items.iter())
            .map(|(l, z)| Row::pick(l, z.id == self.active_id))
            .collect();
        ui.list(&self.list, &rows);
    }
}

/// Page 5: Sub-GHz Burst & OOK Pulse Waveform Inspector (`i` key).
struct BurstDetailPage {
    burst: BurstCapture,
}

impl Page for BurstDetailPage {
    fn title(&self) -> &str {
        "Burst Inspector"
    }

    fn context(&self) -> Option<&str> {
        Some(&self.burst.proto_hint)
    }

    fn draw(&self, ui: &mut Ui) {
        let t = *ui.theme();
        let (x, w) = ui.column();

        let r1 = ui.take(24);
        let head = format!(
            "{} MHz · {:.0} dBm",
            fmt_mhz(self.burst.freq_hz),
            self.burst.rssi_dbm
        );
        t.f.body_bold.draw_elided(ui.canvas(), x, r1.y + 16, &head, w, t.c.fg);

        let r2 = ui.take(18);
        let det = if !self.burst.detail.is_empty() {
            format!("{}  [{}]", self.burst.detail, self.burst.hex_sig)
        } else {
            format!("Hex: {}", self.burst.hex_sig)
        };
        t.f.small_bold.draw_elided(ui.canvas(), x, r2.y + 12, &det, w, t.c.tone(Tone::Ok));

        let r3 = ui.take(48);
        let box_r = Rect::new(x, r3.y + 4, w, r3.h - 8);
        ui.canvas().round_rect(box_r, 4, t.c.surface);
        let ix = box_r.x + 4;
        let iw = (box_r.w - 8).max(1);
        let hi_y = box_r.y + 8;
        let lo_y = box_r.y + box_r.h - 8;
        let mut prev_high = false;
        for (i, &bit) in self.burst.waveform.iter().enumerate() {
            let x0 = ix + (i as i32 * iw) / WAVEFORM_LEN as i32;
            let x1 = ix + ((i + 1) as i32 * iw) / WAVEFORM_LEN as i32;
            let bw = (x1 - x0).max(1);
            let is_hi = bit != 0;
            let y = if is_hi { hi_y } else { lo_y };
            let col = if is_hi { t.c.tone(Tone::Ok) } else { t.c.muted };
            ui.canvas().fill(Rect::new(x0, y, bw, 2), col);
            if i > 0 && is_hi != prev_high {
                ui.canvas().fill(Rect::new(x0, hi_y, 1, lo_y - hi_y + 2), t.c.accent);
            }
            prev_high = is_hi;
        }

        let r4 = ui.take(24);
        let timing = format!(
            "Pulses: {} · Short: {}us · Long: {}us",
            self.burst.pulses, self.burst.short_us, self.burst.long_us
        );
        t.f.small.draw_elided(ui.canvas(), x, r4.y + 14, &timing, w, t.c.muted);
    }
}

/// Page 6: Saved NFC Tag Detail & Suite Actions (Emulate / Copy / Magic Clone / Hex Dump).
struct NfcDetailPage {
    tag: SavedNfcTag,
    pending: Arc<Mutex<Option<Pending>>>,
}

impl Page for NfcDetailPage {
    fn title(&self) -> &str {
        "NFC Tag"
    }

    fn bars(&self) -> Bars {
        let has_dump = !self.tag.dump_hex.is_empty();
        Bars::top()
            .chip(5, Chip::new("nfc", "Emul").runs(DET_EMUL))
            .chip(6, Chip::new("copy", "Copy").runs(DET_COPY).disabled(!has_dump))
            .chip(7, Chip::new("code", "Hex").runs(DET_HEX).disabled(!has_dump))
    }

    fn commands(&self, c: &mut Commands) {
        let has_dump = !self.tag.dump_hex.is_empty();
        c.group("Tag Operations");
        c.add(Command::action(DET_EMUL, "Emulate card (UID + NDEF)").keys("e"));
        c.add(Command::action(DET_COPY, "Copy data to target NTAG").keys("c").enabled(has_dump));
        c.add(Command::action(DET_CLONE, "Clone UID (Magic Gen1A/Gen2)").keys("u"));
        c.add(Command::action(DET_HEX, "View Hex & ASCII dump").keys("x").opens().enabled(has_dump));
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        let dump = self.tag.dump_bytes();
        match id {
            DET_EMUL => {
                let prof = EmulateProfile {
                    uid_hex: self.tag.uid_hex.clone(),
                    tag_type: self.tag.tag_type.clone(),
                    atqa: self.tag.atqa.clone(),
                    sak: self.tag.sak.clone(),
                    ndef_text: self.tag.ndef_text.clone(),
                    dump_bytes: dump,
                };
                if let Ok(mut p) = self.pending.lock() {
                    *p = Some(Pending::NfcEmulate(prof));
                }
                cx.back();
            }
            DET_COPY => {
                let op = NfcOpRequest::CopyDump {
                    source_uid: self.tag.uid_hex.clone(),
                    source_type: self.tag.tag_type.clone(),
                    dump_bytes: dump,
                };
                if let Ok(mut p) = self.pending.lock() {
                    *p = Some(Pending::NfcOp(op, format!("Copy {}", self.tag.uid_hex)));
                }
                cx.back();
            }
            DET_CLONE => {
                let op = NfcOpRequest::CloneMagic {
                    uid_hex: self.tag.uid_hex.clone(),
                    atqa: self.tag.atqa.clone(),
                    sak: self.tag.sak.clone(),
                    dump_bytes: dump,
                };
                if let Ok(mut p) = self.pending.lock() {
                    *p = Some(Pending::NfcOp(op, format!("Magic Clone {}", self.tag.uid_hex)));
                }
                cx.back();
            }
            DET_HEX => {
                cx.push(NfcHexPage::new(
                    self.tag.uid_hex.clone(),
                    self.tag.tag_type.clone(),
                    dump,
                ));
            }
            _ => {}
        }
    }

    fn draw(&self, ui: &mut Ui) {
        let heading = if !self.tag.label.is_empty() {
            self.tag.label.as_str()
        } else {
            self.tag.tag_type.as_str()
        };
        ui.heading(heading);
        ui.readout("UID", &self.tag.uid_hex);
        ui.readout("Chip", &self.tag.tag_type);
        ui.readout("ATQA / SAK", &format!("{} / {}", self.tag.atqa, self.tag.sak));
        let dbytes = self.tag.dump_hex.len() / 2;
        ui.readout(
            "Dump / Seen",
            &format!("{} B ({} pg) · {}x", dbytes, dbytes / 4, self.tag.seen_count),
        );
        if !self.tag.ndef_text.is_empty() {
            ui.section("NDEF / ATS");
            ui.text(&self.tag.ndef_text);
        }
    }
}

/// Page 7: Scrollable NFC Hex & ASCII Page Dump Viewer (`x` key).
struct NfcHexPage {
    uid_hex: String,
    dump: Vec<u8>,
    scroll_page: usize,
    ctx: String,
}

impl NfcHexPage {
    fn new(uid_hex: String, tag_type: String, dump: Vec<u8>) -> Self {
        let pages = (dump.len() + 3) / 4;
        let ctx = format!("{tag_type} · {pages} pg");
        Self {
            uid_hex,
            dump,
            scroll_page: 0,
            ctx,
        }
    }
}

impl Page for NfcHexPage {
    fn title(&self) -> &str {
        "Hex Dump"
    }

    fn context(&self) -> Option<&str> {
        Some(&self.ctx)
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        let total_pages = (self.dump.len() + 3) / 4;
        let max_scroll = total_pages.saturating_sub(7);
        match key {
            Key::Up => {
                self.scroll_page = self.scroll_page.saturating_sub(1);
                cx.redraw();
            }
            Key::Down => {
                self.scroll_page = (self.scroll_page + 1).min(max_scroll);
                cx.redraw();
            }
            Key::Left => {
                self.scroll_page = self.scroll_page.saturating_sub(7);
                cx.redraw();
            }
            Key::Right => {
                self.scroll_page = (self.scroll_page + 7).min(max_scroll);
                cx.redraw();
            }
            _ => {}
        }
    }

    fn draw(&self, ui: &mut Ui) {
        let t = *ui.theme();
        let (x, w) = ui.column();

        let hdr = ui.take(16);
        let hline = format!("{}  ({} B · Up/Dn scroll)", self.uid_hex, self.dump.len());
        t.f.small.draw_elided(ui.canvas(), x, hdr.y + 11, &hline, w, t.c.muted);

        let total_pages = (self.dump.len() + 3) / 4;
        for row in 0..7 {
            let p = self.scroll_page + row;
            if p >= total_pages {
                break;
            }
            let r = ui.take(15);
            let off = p * 4;
            let mut hex_s = String::with_capacity(14);
            let mut asc_s = String::with_capacity(4);
            for i in 0..4 {
                if let Some(&b) = self.dump.get(off + i) {
                    use std::fmt::Write;
                    let _ = write!(&mut hex_s, "{b:02X} ");
                    asc_s.push(if b.is_ascii_graphic() || b == b' ' {
                        b as char
                    } else {
                        '.'
                    });
                } else {
                    hex_s.push_str("   ");
                    asc_s.push(' ');
                }
            }
            let line = format!("P{p:02X}  {hex_s} |{asc_s}|");
            let col = if p < 4 {
                t.c.accent
            } else {
                t.c.fg
            };
            t.f.small.draw_elided(ui.canvas(), x, r.y + 11, &line, w, col);
        }
    }
}

/// Saved `.sub` RAW Captures & Controlled CC1101 OOK TX/Replay Page (own devices only, with confirmation).
struct CapturesTxPage {
    store: Arc<Mutex<CapStore>>,
    pending: Arc<Mutex<Option<Pending>>>,
    items: Vec<(String, u32, usize)>,
    list: List,
}

impl CapturesTxPage {
    fn new(store: Arc<Mutex<CapStore>>, pending: Arc<Mutex<Option<Pending>>>) -> Self {
        let items = store
            .lock()
            .map(|s| s.list_sub_captures())
            .unwrap_or_default();
        Self {
            store,
            pending,
            items,
            list: List::new(),
        }
    }
}

impl Page for CapturesTxPage {
    fn title(&self) -> &str {
        "Sub-GHz .sub TX"
    }

    fn icon(&self) -> &str {
        "radio"
    }

    fn commands(&self, c: &mut Commands) {
        c.group("TX Replay (Own Devices Only)");
        c.add(
            Command::action(CAP_TX_CONFIRM, "Replay selected .sub (OOK TX)")
                .keys("Enter")
                .confirm()
                .enabled(!self.items.is_empty()),
        );
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        if id == CAP_TX_CONFIRM
            && let Some((fname, _, _)) = self.items.get(self.list.selected()).cloned()
        {
            let loaded = self
                .store
                .lock()
                .ok()
                .and_then(|s| s.load_sub_capture(&fname));
            if let Some((fhz, pulses)) = loaded {
                if let Ok(mut p) = self.pending.lock() {
                    *p = Some(Pending::TxSub(fhz, pulses, fname.clone()));
                }
                cx.toast(&format!("TX {} ({} MHz)", fname, fmt_mhz(fhz)));
                cx.back();
            } else {
                cx.toast_tone(Tone::Warning, "Empty .sub capture");
            }
        }
    }

    fn key(&mut self, key: Key, cx: &mut Cx) {
        if let Some(Action::Open(_)) = self.list.key(key)
            && let Some((fname, fhz, _)) = self.items.get(self.list.selected()).cloned()
        {
            let msg = format!("TX {} @ {} MHz? (Own device only)", fname, fmt_mhz(fhz));
            cx.ask(CAP_TX_CONFIRM, Dialog::confirm("Confirm OOK TX", &msg).yes("TX Now"));
        }
    }

    fn answer(&mut self, id: u32, ans: Answer, cx: &mut Cx) {
        if id == CAP_TX_CONFIRM && matches!(ans, Answer::Yes(_)) {
            self.command(CAP_TX_CONFIRM, Step::Next, cx);
        }
    }

    fn draw(&self, ui: &mut Ui) {
        if self.items.is_empty() {
            let t = *ui.theme();
            let (x, w) = ui.column();
            let r = ui.take(40);
            t.f.small.draw_elided(
                ui.canvas(),
                x,
                r.y + 18,
                "No .sub files yet. Press f (or Enter in Spectrum) to capture.",
                w,
                t.c.muted,
            );
            return;
        }
        let labels: Vec<String> = self
            .items
            .iter()
            .map(|(f, hz, p)| format!("{} ({}M · {}p)", f, fmt_mhz(*hz), p))
            .collect();
        let rows: Vec<Row<'_>> = labels.iter().map(|s| Row::text(s)).collect();
        ui.list(&self.list, &rows);
    }
}

fn main() {
    let sim_mode = std::env::args().any(|a| a == "--sim");
    gh0st_app::run(RfNfcSeekPage::new(sim_mode));
}
