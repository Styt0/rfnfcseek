//! Background active-only worker driving both CC1101 Sub-GHz Monitor and ST25R3916 Full NFC Suite.

use crate::cc1101::{BurstCapture, SUB_BANDS, SubMod, SubRadio, open_sub_radio};
use crate::spi::set_cap_power;
use crate::st25r3916::{
    EmulateProfile, EmulateStatus, NfcOpRequest, NfcOpResult, NfcReader, NfcTagRead,
    open_nfc_reader,
};
use crate::store::CapStore;
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const SPECTRUM_BINS: usize = 96;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CapMode {
    SubGhz,
    Nfc,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CapStatus {
    Connecting,
    Scanning,
    Burst,
    Holding,
    DeepCapture,
    NfcPolling,
    TagFound,
    NfcWriting,
    NfcEmulating,
    NoCap,
    Paused,
}

#[derive(Debug, Clone)]
pub struct CapTelemetry {
    pub seq: u64,
    pub mode: CapMode,
    pub status: CapStatus,
    pub scanning: bool,
    pub band_idx: usize,
    pub sub_mod: SubMod,
    pub freq_hz: u32,
    pub rssi_dbm: f32,
    pub noise_dbm: f32,
    pub threshold_db: i32,
    pub spectrum: [u8; SPECTRUM_BINS],
    pub spectrum_dbm: [f32; SPECTRUM_BINS],
    pub max_hold_dbm: [f32; SPECTRUM_BINS],
    pub peak_bin: usize,
    pub last_burst: Option<BurstCapture>,
    pub last_tag: Option<NfcTagRead>,
    pub nfc_op_label: Option<String>,
    pub nfc_op_result: Option<NfcOpResult>,
    pub emu_uid: Option<String>,
    pub emu_status: Option<EmulateStatus>,
    pub chip_info: String,
    pub zone_name: String,
    pub learned_count: usize,
    pub nfc_count: usize,
    pub sweep_count: u32,
    pub deep_active: bool,
    pub deep_narrow_bw: bool,
    pub deep_elapsed_s: u32,
    pub deep_max_s: u32,
    pub deep_bursts: u32,
    pub deep_pulses: u32,
    pub deep_file: String,
    pub status_line: String,
}

impl CapTelemetry {
    pub fn initial(cfg: &CapConfig, zone_name: &str) -> Self {
        let b = &SUB_BANDS[cfg.band_idx.min(SUB_BANDS.len() - 1)];
        Self {
            seq: 0,
            mode: cfg.mode,
            status: CapStatus::Connecting,
            scanning: cfg.scanning,
            band_idx: cfg.band_idx,
            sub_mod: cfg.sub_mod,
            freq_hz: b.default_hz,
            rssi_dbm: -100.0,
            noise_dbm: -100.0,
            threshold_db: cfg.threshold_db,
            spectrum: [0; SPECTRUM_BINS],
            spectrum_dbm: [-110.0; SPECTRUM_BINS],
            max_hold_dbm: [-110.0; SPECTRUM_BINS],
            peak_bin: SPECTRUM_BINS / 2,
            last_burst: None,
            last_tag: None,
            nfc_op_label: None,
            nfc_op_result: None,
            emu_uid: None,
            emu_status: None,
            chip_info: String::new(),
            zone_name: zone_name.to_string(),
            learned_count: 0,
            nfc_count: 0,
            sweep_count: 0,
            deep_active: false,
            deep_narrow_bw: false,
            deep_elapsed_s: 0,
            deep_max_s: 120,
            deep_bursts: 0,
            deep_pulses: 0,
            deep_file: String::new(),
            status_line: "Initializing Cap SPI…".into(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct CapConfig {
    pub demo: bool,
    pub mode: CapMode,
    pub scanning: bool,
    pub band_idx: usize,
    pub sub_mod: SubMod,
    pub freq_hz: u32,
    pub threshold_db: i32,
}

#[derive(Debug, Clone)]
pub enum CapCmd {
    SetMode(CapMode),
    SetScanning(bool),
    SetBand(usize),
    SetSubMod(SubMod),
    TuneSub(u32),
    StepSub(i32),
    SetThreshold(i32),
    StartDeepCapture {
        freq_hz: u32,
        duration_secs: u32,
        narrow_bw: bool,
    },
    StopDeepCapture,
    SetDeepNarrowBw(bool),
    TxSubCapture {
        freq_hz: u32,
        pulses_us: Vec<i32>,
        label: String,
    },
    ResetMaxHold,
    NfcStartOp(NfcOpRequest, String),
    NfcStartEmulate(EmulateProfile),
    NfcCancelOp,
    Reconnect(bool),
    Stop,
}

struct DeepSession {
    freq_hz: u32,
    narrow_bw: bool,
    max_secs: u32,
    started_at: Instant,
    file_path: PathBuf,
    file_name: String,
    bursts: u32,
    pulses: u32,
    configured: bool,
}

enum NfcTask {
    Poll,
    PendingOp {
        op: NfcOpRequest,
        label: String,
    },
    Emulating {
        profile: EmulateProfile,
        started: bool,
    },
}

pub struct CapEngine {
    tx: Sender<CapCmd>,
    tel: Arc<Mutex<CapTelemetry>>,
    handle: Option<JoinHandle<()>>,
}

impl CapEngine {
    pub fn start(cfg: CapConfig, store: Arc<Mutex<CapStore>>) -> Self {
        let (tx, rx) = mpsc::channel();
        let zone_name = store
            .lock()
            .map(|s| s.active_zone.name.clone())
            .unwrap_or_else(|_| "Home".into());
        let tel = Arc::new(Mutex::new(CapTelemetry::initial(&cfg, &zone_name)));
        let tel_c = Arc::clone(&tel);
        let handle = thread::spawn(move || worker_main(cfg, store, rx, tel_c));
        Self {
            tx,
            tel,
            handle: Some(handle),
        }
    }

    pub fn send(&self, cmd: CapCmd) {
        let _ = self.tx.send(cmd);
    }

    pub fn snapshot(&self) -> CapTelemetry {
        self.tel
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|e| e.into_inner().clone())
    }

    pub fn shutdown(&mut self) {
        let _ = self.tx.send(CapCmd::Stop);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for CapEngine {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn worker_main(
    mut cfg: CapConfig,
    store: Arc<Mutex<CapStore>>,
    rx: Receiver<CapCmd>,
    shared: Arc<Mutex<CapTelemetry>>,
) {
    let mut sub: Option<Box<dyn SubRadio>> = None;
    let mut nfc: Option<Box<dyn NfcReader>> = None;
    let mut deep: Option<DeepSession> = None;
    let mut nfc_task = NfcTask::Poll;
    let mut status;
    let mut chip_info = String::new();
    let mut status_line = String::from("Opening Cap SPI…");
    let mut rssi_dbm = -100.0f32;
    let mut noise_dbm = -98.0f32;
    let mut spectrum = [0u8; SPECTRUM_BINS];
    let mut spectrum_dbm = [-110.0f32; SPECTRUM_BINS];
    let mut max_hold_dbm = [-110.0f32; SPECTRUM_BINS];
    let mut peak_bin = SPECTRUM_BINS / 2;
    let mut last_spec_write = Instant::now();
    let mut last_burst: Option<BurstCapture> = None;
    let mut last_tag: Option<NfcTagRead> = None;
    let mut last_op_result: Option<NfcOpResult> = None;
    let mut emu_status: Option<EmulateStatus> = None;
    let mut sweep_count = 0u32;
    let mut last_save = Instant::now();
    let mut needs_open = true;
    let mut stop = false;

    let publish = |shared: &Arc<Mutex<CapTelemetry>>,
                   store: &Arc<Mutex<CapStore>>,
                   cfg: &CapConfig,
                   deep: &Option<DeepSession>,
                   nfc_task: &NfcTask,
                   status: CapStatus,
                   rssi_dbm: f32,
                   noise_dbm: f32,
                   spectrum: &[u8; SPECTRUM_BINS],
                   spectrum_dbm: &[f32; SPECTRUM_BINS],
                   max_hold_dbm: &[f32; SPECTRUM_BINS],
                   peak_bin: usize,
                   last_burst: &Option<BurstCapture>,
                   last_tag: &Option<NfcTagRead>,
                   last_op_result: &Option<NfcOpResult>,
                   emu_status: &Option<EmulateStatus>,
                   chip_info: &str,
                   sweep_count: u32,
                   status_line: &str,
                   last_save: &mut Instant| {
        let band_id = SUB_BANDS[cfg.band_idx].id;
        let (zone_name, learned_count, nfc_count) = if let Ok(mut st) = store.lock() {
            if st.active_zone.dirty && last_save.elapsed() >= Duration::from_secs(4) {
                st.save_zone();
                *last_save = Instant::now();
            }
            (
                st.active_zone.name.clone(),
                st.active_zone.band_count(band_id),
                st.nfc_tags.len(),
            )
        } else {
            (String::new(), 0, 0)
        };
        let (nfc_op_label, emu_uid) = match nfc_task {
            NfcTask::PendingOp { label, .. } => (Some(label.clone()), None),
            NfcTask::Emulating { profile, .. } => (None, Some(profile.uid_hex.clone())),
            NfcTask::Poll => (None, None),
        };
        if let Ok(mut g) = shared.lock() {
            g.seq = g.seq.wrapping_add(1);
            g.mode = cfg.mode;
            g.status = status;
            g.scanning = cfg.scanning;
            g.band_idx = cfg.band_idx;
            g.sub_mod = cfg.sub_mod;
            g.freq_hz = cfg.freq_hz;
            g.rssi_dbm = rssi_dbm;
            g.noise_dbm = noise_dbm;
            g.threshold_db = cfg.threshold_db;
            g.spectrum = *spectrum;
            g.spectrum_dbm = *spectrum_dbm;
            g.max_hold_dbm = *max_hold_dbm;
            g.peak_bin = peak_bin;
            g.last_burst = last_burst.clone();
            g.last_tag = last_tag.clone();
            g.nfc_op_label = nfc_op_label;
            g.nfc_op_result = last_op_result.clone();
            g.emu_uid = emu_uid;
            g.emu_status = emu_status.clone();
            g.chip_info = chip_info.to_string();
            g.zone_name = zone_name;
            g.learned_count = learned_count;
            g.nfc_count = nfc_count;
            g.sweep_count = sweep_count;
            if let Some(d) = deep {
                g.deep_active = true;
                g.deep_narrow_bw = d.narrow_bw;
                g.deep_elapsed_s = d.started_at.elapsed().as_secs() as u32;
                g.deep_max_s = d.max_secs;
                g.deep_bursts = d.bursts;
                g.deep_pulses = d.pulses;
                g.deep_file = d.file_name.clone();
            } else {
                g.deep_active = false;
            }
            g.status_line = status_line.to_string();
        }
    };

    while !stop {
        while let Ok(cmd) = rx.try_recv() {
            match cmd {
                CapCmd::SetMode(m) => {
                    if cfg.mode != m {
                        if let Some(r) = sub.as_mut() {
                            r.power_down();
                        }
                        if let Some(r) = nfc.as_mut() {
                            r.field_off();
                        }
                        sub = None;
                        nfc = None;
                        deep = None;
                        nfc_task = NfcTask::Poll;
                        emu_status = None;
                        cfg.mode = m;
                        needs_open = true;
                        spectrum.fill(0);
                    }
                }
                CapCmd::SetScanning(on) => {
                    cfg.scanning = on;
                    if deep.take().is_some()
                        && let Some(r) = sub.as_mut()
                    {
                        let _ = r.set_deep_mode(false, false, cfg.sub_mod);
                    }
                    if !on && !matches!(nfc_task, NfcTask::Poll) {
                        if let Some(r) = nfc.as_mut() {
                            r.field_off();
                        }
                        nfc_task = NfcTask::Poll;
                        emu_status = None;
                    }
                }
                CapCmd::SetBand(idx) => {
                    cfg.band_idx = idx.min(SUB_BANDS.len() - 1);
                    let b = &SUB_BANDS[cfg.band_idx];
                    cfg.freq_hz = b.default_hz;
                    cfg.sub_mod = b.default_mod;
                    spectrum.fill(0);
                    spectrum_dbm.fill(-110.0);
                    max_hold_dbm.fill(-110.0);
                    peak_bin = SPECTRUM_BINS / 2;
                    if let Some(r) = sub.as_mut() {
                        let _ = r.set_modulation(cfg.sub_mod);
                    }
                }
                CapCmd::SetSubMod(m) => {
                    cfg.sub_mod = m;
                    if let Some(d) = deep.as_mut() {
                        d.configured = false;
                    } else if let Some(r) = sub.as_mut() {
                        let _ = r.set_modulation(m);
                    }
                }
                CapCmd::TuneSub(hz) => {
                    let b = &SUB_BANDS[cfg.band_idx];
                    cfg.freq_hz = hz.clamp(b.start_hz, b.end_hz);
                    cfg.scanning = false;
                }
                CapCmd::StepSub(dir) => {
                    let b = &SUB_BANDS[cfg.band_idx];
                    cfg.scanning = false;
                    cfg.freq_hz = if dir >= 0 {
                        let n = cfg.freq_hz.saturating_add(b.step_hz);
                        if n > b.end_hz { b.start_hz } else { n }
                    } else if cfg.freq_hz < b.start_hz.saturating_add(b.step_hz) {
                        b.end_hz
                    } else {
                        cfg.freq_hz - b.step_hz
                    };
                }
                CapCmd::SetThreshold(db) => {
                    cfg.threshold_db = db.clamp(6, 36);
                }
                CapCmd::StartDeepCapture {
                    freq_hz,
                    duration_secs,
                    narrow_bw,
                } => {
                    if cfg.mode != CapMode::SubGhz {
                        if let Some(r) = nfc.as_mut() {
                            r.field_off();
                        }
                        nfc = None;
                        nfc_task = NfcTask::Poll;
                        emu_status = None;
                        cfg.mode = CapMode::SubGhz;
                        needs_open = true;
                    }
                    cfg.freq_hz = freq_hz;
                    cfg.scanning = false;
                    spectrum.fill(0);
                    let (file_path, file_name) = store
                        .lock()
                        .map(|s| s.new_sub_capture_path(freq_hz))
                        .unwrap_or_else(|_| (PathBuf::from("capture.sub"), "capture.sub".into()));
                    deep = Some(DeepSession {
                        freq_hz,
                        narrow_bw,
                        max_secs: duration_secs.clamp(15, 600),
                        started_at: Instant::now(),
                        file_path,
                        file_name: file_name.clone(),
                        bursts: 0,
                        pulses: 0,
                        configured: false,
                    });
                    status_line = format!("Deep Capture locked ({file_name})");
                }
                CapCmd::StopDeepCapture => {
                    if let Some(d) = deep.take() {
                        if let Some(r) = sub.as_mut() {
                            let _ = r.set_deep_mode(false, false, cfg.sub_mod);
                        }
                        status_line = format!(
                            "Saved {} ({} bursts, {}p)",
                            d.file_name, d.bursts, d.pulses
                        );
                    }
                }
                CapCmd::SetDeepNarrowBw(narrow) => {
                    if let Some(d) = deep.as_mut() {
                        d.narrow_bw = narrow;
                        d.configured = false;
                    }
                }
                CapCmd::TxSubCapture {
                    freq_hz,
                    pulses_us,
                    label,
                } => {
                    deep = None;
                    cfg.mode = CapMode::SubGhz;
                    if sub.is_none() {
                        if !cfg.demo {
                            set_cap_power(true);
                        }
                        if let Ok(r) = open_sub_radio(cfg.demo) {
                            sub = Some(r);
                        }
                    }
                    if let Some(r) = sub.as_mut() {
                        status = CapStatus::NfcWriting;
                        status_line = format!("TX {} ({:.3}MHz)…", label, freq_hz as f64 / 1e6);
                        publish(
                            &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                            &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                            &chip_info, sweep_count, &status_line, &mut last_save,
                        );
                        match r.tx_raw_ook(freq_hz, &pulses_us) {
                            Ok(n) => {
                                status_line = format!("TX OK: {label} ({n}B @ {:.3}M)", freq_hz as f64 / 1e6);
                            }
                            Err(e) => {
                                status_line = format!("TX failed: {e}");
                            }
                        }
                        status = CapStatus::Holding;
                    }
                }
                CapCmd::ResetMaxHold => {
                    max_hold_dbm = spectrum_dbm;
                }
                CapCmd::NfcStartOp(op, label) => {
                    if cfg.mode != CapMode::Nfc {
                        if let Some(r) = sub.as_mut() {
                            r.power_down();
                        }
                        sub = None;
                        cfg.mode = CapMode::Nfc;
                        needs_open = true;
                    }
                    if let Some(r) = nfc.as_mut() {
                        r.field_off();
                    }
                    cfg.scanning = true;
                    emu_status = None;
                    last_op_result = None;
                    nfc_task = NfcTask::PendingOp { op, label };
                }
                CapCmd::NfcStartEmulate(profile) => {
                    if cfg.mode != CapMode::Nfc {
                        if let Some(r) = sub.as_mut() {
                            r.power_down();
                        }
                        sub = None;
                        cfg.mode = CapMode::Nfc;
                        needs_open = true;
                    }
                    if let Some(r) = nfc.as_mut() {
                        r.field_off();
                    }
                    cfg.scanning = true;
                    last_op_result = None;
                    emu_status = Some(EmulateStatus::default());
                    nfc_task = NfcTask::Emulating {
                        profile,
                        started: false,
                    };
                }
                CapCmd::NfcCancelOp => {
                    if let Some(r) = nfc.as_mut() {
                        r.field_off();
                    }
                    nfc_task = NfcTask::Poll;
                    emu_status = None;
                    status_line = "NFC operation cancelled".into();
                }
                CapCmd::Reconnect(demo) => {
                    cfg.demo = demo;
                    sub = None;
                    nfc = None;
                    nfc_task = NfcTask::Poll;
                    emu_status = None;
                    needs_open = true;
                }
                CapCmd::Stop => {
                    stop = true;
                }
            }
        }
        if stop {
            break;
        }

        // Open active Cap chip if needed.
        if needs_open {
            needs_open = false;
            if !cfg.demo {
                set_cap_power(true);
            }
            match cfg.mode {
                CapMode::SubGhz => match open_sub_radio(cfg.demo) {
                    Ok(mut r) => {
                        let _ = r.set_modulation(cfg.sub_mod);
                        chip_info = r.info();
                        sub = Some(r);
                        status_line = format!("Ready ({chip_info})");
                    }
                    Err(e) => {
                        chip_info.clear();
                        status = CapStatus::NoCap;
                        status_line = e.to_string();
                        publish(
                            &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                            &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                            &chip_info, sweep_count, &status_line, &mut last_save,
                        );
                        if let Ok(cmd) = rx.recv_timeout(Duration::from_millis(500)) {
                            if matches!(cmd, CapCmd::Stop) {
                                break;
                            }
                            if let CapCmd::Reconnect(d) = cmd {
                                cfg.demo = d;
                                needs_open = true;
                            } else if let CapCmd::SetMode(m) = cmd {
                                cfg.mode = m;
                                needs_open = true;
                            }
                        }
                        continue;
                    }
                },
                CapMode::Nfc => match open_nfc_reader(cfg.demo) {
                    Ok(r) => {
                        chip_info = r.info();
                        nfc = Some(r);
                        status_line = format!("Hold tag near Cap ({chip_info})");
                    }
                    Err(e) => {
                        chip_info.clear();
                        status = CapStatus::NoCap;
                        status_line = e.to_string();
                        publish(
                            &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                            &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                            &chip_info, sweep_count, &status_line, &mut last_save,
                        );
                        if let Ok(cmd) = rx.recv_timeout(Duration::from_millis(500)) {
                            if matches!(cmd, CapCmd::Stop) {
                                break;
                            }
                            if let CapCmd::Reconnect(d) = cmd {
                                cfg.demo = d;
                                needs_open = true;
                            } else if let CapCmd::SetMode(m) = cmd {
                                cfg.mode = m;
                                needs_open = true;
                            }
                        }
                        continue;
                    }
                },
            }
        }

        match cfg.mode {
            CapMode::SubGhz => {
                let Some(radio) = sub.as_mut() else {
                    needs_open = true;
                    continue;
                };
                let band = &SUB_BANDS[cfg.band_idx];
                if let Some(mut sess) = deep.take() {
                    // Dedicated high-res 50us/bit Deep Capture on locked frequency!
                    if !sess.configured {
                        if radio
                            .set_deep_mode(true, sess.narrow_bw, cfg.sub_mod)
                            .is_err()
                            || radio.set_freq(sess.freq_hz).is_err()
                        {
                            sub = None;
                            needs_open = true;
                            deep = Some(sess);
                            continue;
                        }
                        sess.configured = true;
                    }
                    let dbm = radio.read_rssi_dbm().unwrap_or(-110.0);
                    rssi_dbm = dbm;
                    // Slowly adapt noise floor when quiet
                    if dbm < noise_dbm + 4.0 {
                        noise_dbm = noise_dbm * 0.92 + dbm * 0.08;
                    }
                    spectrum.copy_within(1..SPECTRUM_BINS, 0);
                    let norm = ((dbm - (noise_dbm - 2.0)) / 50.0).clamp(0.0, 1.0);
                    spectrum[SPECTRUM_BINS - 1] = (norm * 100.0) as u8;

                    let elapsed = sess.started_at.elapsed().as_secs() as u32;
                    if dbm - noise_dbm >= cfg.threshold_db as f32 {
                        status = CapStatus::Burst;
                        if let Ok(burst) = radio.capture_deep_burst(
                            sess.freq_hz,
                            dbm,
                            noise_dbm,
                            cfg.threshold_db,
                            cfg.sub_mod,
                        ) {
                            if !burst.raw_pulses_us.is_empty() && burst.pulses >= 6 {
                                sess.bursts = sess.bursts.saturating_add(1);
                                sess.pulses = sess.pulses.saturating_add(burst.pulses);
                                if let Ok(mut st) = store.lock() {
                                    st.active_zone.record_burst(band.id, &burst);
                                    st.log_burst_event(band.id, &burst);
                                    st.append_sub_capture(
                                        &sess.file_path,
                                        sess.freq_hz,
                                        cfg.sub_mod == SubMod::Fsk2,
                                        sess.narrow_bw,
                                        &burst,
                                    );
                                }
                                status_line = format!(
                                    "REC #{}: {} · {}",
                                    sess.bursts, burst.proto_hint, burst.detail
                                );
                                last_burst = Some(burst);
                            }
                        }
                    } else {
                        status = CapStatus::DeepCapture;
                        let rem = sess.max_secs.saturating_sub(elapsed);
                        let bw_s = if sess.narrow_bw { "116k" } else { "203k" };
                        status_line = format!(
                            "REC {rem}s · {} bursts · 50us/{bw_s} · {:.0}dBm",
                            sess.bursts, dbm
                        );
                    }

                    if elapsed >= sess.max_secs {
                        let _ = radio.set_deep_mode(false, false, cfg.sub_mod);
                        status = CapStatus::Holding;
                        status_line = format!(
                            "Done: {} ({} bursts, {}p)",
                            sess.file_name, sess.bursts, sess.pulses
                        );
                        // session ends cleanly
                    } else {
                        deep = Some(sess);
                    }
                    thread::sleep(Duration::from_millis(20));
                } else if cfg.scanning {
                    let span = band.end_hz.saturating_sub(band.start_hz).max(1);
                    let mut vals = [-110.0f32; SPECTRUM_BINS];
                    let mut best_rssi = -130.0f32;
                    let mut best_freq = band.default_hz;
                    let mut best_idx = SPECTRUM_BINS / 2;

                    let mut failed = false;
                    for i in 0..SPECTRUM_BINS {
                        if i % 8 == 0 && rx.try_recv().is_ok() {
                            break;
                        }
                        let f = band.start_hz
                            + ((span as u64 * i as u64) / (SPECTRUM_BINS as u64 - 1)) as u32;
                        if radio.set_freq(f).is_err() {
                            failed = true;
                            break;
                        }
                        let dbm = radio.read_rssi_dbm().unwrap_or(-110.0);
                        vals[i] = dbm;
                        if dbm > best_rssi {
                            best_rssi = dbm;
                            best_freq = f;
                            best_idx = i;
                        }
                    }
                    if failed {
                        sub = None;
                        needs_open = true;
                        continue;
                    }

                    let mut sorted = vals;
                    sorted.sort_unstable_by(|a, b| a.total_cmp(b));
                    let floor = sorted[SPECTRUM_BINS / 2];
                    noise_dbm = noise_dbm * 0.7 + floor * 0.3;

                    for (i, &v) in vals.iter().enumerate() {
                        spectrum_dbm[i] = v;
                        if v > max_hold_dbm[i] {
                            max_hold_dbm[i] = v;
                        }
                        let norm = ((v - (noise_dbm - 2.0)) / 50.0).clamp(0.0, 1.0);
                        spectrum[i] = (norm * 100.0) as u8;
                    }
                    peak_bin = best_idx;
                    sweep_count = sweep_count.wrapping_add(1);
                    rssi_dbm = best_rssi;

                    if last_spec_write.elapsed() >= Duration::from_millis(450) {
                        if let Ok(st) = store.lock() {
                            st.write_live_spectrum(
                                band.id,
                                band.name,
                                band.start_hz,
                                band.end_hz,
                                noise_dbm,
                                &spectrum_dbm,
                                &max_hold_dbm,
                                sweep_count,
                            );
                        }
                        last_spec_write = Instant::now();
                    }

                    let is_skipped = store
                        .lock()
                        .map(|s| s.active_zone.is_skipped(band.id, best_freq))
                        .unwrap_or(false);

                    let snr = best_rssi - noise_dbm;
                    if snr >= cfg.threshold_db as f32 && !is_skipped {
                        cfg.freq_hz = best_freq;
                        status = CapStatus::Burst;
                        if let Ok(burst) = radio.capture_burst(best_freq, best_rssi, cfg.sub_mod) {
                            if burst.is_noise {
                                status = CapStatus::Scanning;
                                status_line = format!(
                                    "Ignored RFI/CW ({:.0}dBm) · {chip_info}",
                                    burst.rssi_dbm
                                );
                            } else {
                                if let Ok(mut st) = store.lock() {
                                    st.active_zone.record_burst(band.id, &burst);
                                    st.log_burst_event(band.id, &burst);
                                }
                                status_line = format!(
                                    "{} · {} ({:.0}dBm)",
                                    burst.proto_hint, burst.hex_sig, burst.rssi_dbm
                                );
                                last_burst = Some(burst);
                            }
                        }
                    } else {
                        status = CapStatus::Scanning;
                        status_line = format!(
                            "Sweep #{sweep_count} · floor {:.0}dBm · {chip_info}",
                            noise_dbm
                        );
                    }
                } else {
                    if radio.set_freq(cfg.freq_hz).is_err() {
                        sub = None;
                        needs_open = true;
                        continue;
                    }
                    let dbm = radio.read_rssi_dbm().unwrap_or(-110.0);
                    rssi_dbm = dbm;
                    spectrum.copy_within(1..SPECTRUM_BINS, 0);
                    let norm = ((dbm - (noise_dbm - 2.0)) / 50.0).clamp(0.0, 1.0);
                    spectrum[SPECTRUM_BINS - 1] = (norm * 100.0) as u8;

                    if dbm - noise_dbm >= cfg.threshold_db as f32 {
                        status = CapStatus::Burst;
                        if let Ok(burst) = radio.capture_burst(cfg.freq_hz, dbm, cfg.sub_mod) {
                            if !burst.is_noise {
                                if let Ok(mut st) = store.lock() {
                                    st.active_zone.record_burst(band.id, &burst);
                                    st.log_burst_event(band.id, &burst);
                                }
                                status_line =
                                    format!("Burst: {} · {}", burst.proto_hint, burst.hex_sig);
                                last_burst = Some(burst);
                            } else {
                                status = CapStatus::Holding;
                                status_line = format!("CW/RFI {:.0}dBm (no OOK) · {chip_info}", dbm);
                            }
                        }
                    } else {
                        status = CapStatus::Holding;
                        status_line = format!("Holding · {:.0}dBm · {chip_info}", dbm);
                    }
                    thread::sleep(Duration::from_millis(60));
                }

                publish(
                    &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm, &spectrum,
                    &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status, &chip_info, sweep_count,
                    &status_line, &mut last_save,
                );
            }
            CapMode::Nfc => {
                let Some(reader) = nfc.as_mut() else {
                    needs_open = true;
                    continue;
                };

                match &mut nfc_task {
                    NfcTask::PendingOp { op, label } => {
                        let lbl = label.clone();
                        match reader.execute_op(op) {
                            Ok(Some(res)) => {
                                if let Some(ref tag) = res.tag {
                                    if let Ok(mut st) = store.lock() {
                                        st.record_nfc_tag(tag);
                                    }
                                    last_tag = Some(tag.clone());
                                }
                                status = if res.ok {
                                    CapStatus::TagFound
                                } else {
                                    CapStatus::Holding
                                };
                                status_line = res.message.clone();
                                last_op_result = Some(res);
                                nfc_task = NfcTask::Poll;
                            }
                            Ok(None) => {
                                status = CapStatus::NfcWriting;
                                status_line = format!("{lbl} — hold target tag… (Esc=Cancel)");
                            }
                            Err(e) => {
                                status = CapStatus::NoCap;
                                status_line = format!("NFC op error: {e}");
                                nfc_task = NfcTask::Poll;
                                nfc = None;
                            }
                        }
                        publish(
                            &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                            &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                            &chip_info, sweep_count, &status_line, &mut last_save,
                        );
                        thread::sleep(Duration::from_millis(160));
                    }
                    NfcTask::Emulating { profile, started } => {
                        if !*started {
                            match reader.start_emulation(profile) {
                                Ok(()) => {
                                    *started = true;
                                    status = CapStatus::NfcEmulating;
                                    status_line =
                                        format!("Emulating {} · hold to reader", profile.uid_hex);
                                }
                                Err(e) => {
                                    status = CapStatus::NoCap;
                                    status_line = format!("Emulate failed: {e}");
                                    nfc_task = NfcTask::Poll;
                                    emu_status = None;
                                }
                            }
                        } else {
                            match reader.step_emulation(profile) {
                                Ok(es) => {
                                    status = CapStatus::NfcEmulating;
                                    status_line = format!(
                                        "EMUL {} · Field:{} · Reads:{}",
                                        profile.uid_hex,
                                        if es.field_detected { "ON" } else { "wait" },
                                        es.reads_served
                                    );
                                    emu_status = Some(es);
                                }
                                Err(e) => {
                                    status = CapStatus::NoCap;
                                    status_line = format!("Emulate error: {e}");
                                    nfc_task = NfcTask::Poll;
                                    emu_status = None;
                                    nfc = None;
                                }
                            }
                        }
                        publish(
                            &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                            &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                            &chip_info, sweep_count, &status_line, &mut last_save,
                        );
                        thread::sleep(Duration::from_millis(35));
                    }
                    NfcTask::Poll => {
                        if cfg.scanning {
                            match reader.poll_tag() {
                                Ok(Some(tag)) => {
                                    let is_new = store
                                        .lock()
                                        .map(|mut s| s.record_nfc_tag(&tag))
                                        .unwrap_or(false);
                                    status = CapStatus::TagFound;
                                    let dump_info = if !tag.dump_bytes.is_empty() {
                                        format!(" ({} B)", tag.dump_bytes.len())
                                    } else {
                                        String::new()
                                    };
                                    status_line = if is_new {
                                        format!("NEW {}{dump_info} saved!", tag.tag_type)
                                    } else {
                                        format!("Read {}{dump_info}", tag.tag_type)
                                    };
                                    last_tag = Some(tag);
                                }
                                Ok(None) => {
                                    status = CapStatus::NfcPolling;
                                    status_line = format!(
                                        "Poll 13.56 MHz · w=Write c=Copy e=Emul"
                                    );
                                }
                                Err(e) => {
                                    nfc = None;
                                    status = CapStatus::NoCap;
                                    status_line = format!("NFC error: {e}");
                                }
                            }
                            publish(
                                &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                                &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                                &chip_info, sweep_count, &status_line, &mut last_save,
                            );
                            thread::sleep(Duration::from_millis(180));
                        } else {
                            reader.field_off();
                            status = CapStatus::Holding;
                            status_line = "NFC paused · press 6 to poll".into();
                            publish(
                                &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm,
                                &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst, &last_tag, &last_op_result, &emu_status,
                                &chip_info, sweep_count, &status_line, &mut last_save,
                            );
                            thread::sleep(Duration::from_millis(200));
                        }
                    }
                }
            }
        }
    }

    if let Some(r) = sub.as_mut() {
        r.power_down();
    }
    if let Some(r) = nfc.as_mut() {
        r.field_off();
    }
    if !cfg.demo {
        set_cap_power(false);
    }
    if let Ok(mut st) = store.lock() {
        st.save_zone();
    }
    status = CapStatus::Paused;
    status_line = "Paused (Cap powered down)".into();
    publish(
        &shared, &store, &cfg, &deep, &nfc_task, status, rssi_dbm, noise_dbm, &spectrum, &spectrum_dbm, &max_hold_dbm, peak_bin, &last_burst,
        &last_tag, &last_op_result, &emu_status, &chip_info, sweep_count, &status_line,
        &mut last_save,
    );
}
