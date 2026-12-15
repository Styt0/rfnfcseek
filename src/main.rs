//! CapSeek — Ultra-Low-Power Sub-GHz (CC1101) & NFC (ST25R3916) Monitor for Cardputer Zero Cap.
//!
//! Built on Gh0st OS SDK v1 (`gh0st-app`):
//! - Sub-GHz CC1101 (`/dev/spidev0.1`): 433/868/315/915 ISM & PMR446 RSSI sweep + OOK/FSK burst
//!   logger with persistent location Zones.
//! - NFC ST25R3916 (`/dev/spidev0.2`): ISO14443A UID + tag classification + NDEF reader + Tag vault.
//! - Active-only lifecycle powers down both Cap chips (<1 uA) when paused or in background.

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
use std::sync::{Arc, Mutex};
use store::{CapStore, SavedNfcTag, SubSignalEntry, ZoneSummary};

const KEY_BAND_IDX: &str = "capseek.band_idx";
const KEY_THRESH: &str = "capseek.thresh_db";
const KEY_ZONE_ID: &str = "capseek.zone_id";
const KEY_AWAKE: &str = "capseek.awake";
const KEY_DEMO: &str = "capseek.demo";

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

// Log / Vault / Zones commands
const LOG_SKIP: u32 = 101;
const LOG_CLEAR: u32 = 102;
const NFC_RENAME: u32 = 201;
const NFC_DELETE: u32 = 202;
const ZN_NEW: u32 = 301;
const ZN_RENAME: u32 = 302;
const ZN_DELETE: u32 = 303;

#[derive(Debug, Clone)]
enum Pending {
    TuneSub(u32),
    ZoneChanged,
}

fn fmt_mhz(hz: u32) -> String {
    let m = hz / 1_000_000;
    let k = (hz % 1_000_000) / 1_000;
    format!("{m}.{k:03}")
}

struct CapSeekPage {
    sim_mode: bool,
    mode: CapMode,
    scanning: bool,
    band_idx: usize,
    sub_mod: SubMod,
    freq_hz: u32,
    threshold_db: i32,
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

impl CapSeekPage {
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

    fn refresh_ctx(&mut self) {
        self.ctx_str = match self.mode {
            CapMode::SubGhz => format!("{} · {}", self.tel.zone_name, SUB_BANDS[self.band_idx].name),
            CapMode::Nfc => "NFC 13.56".into(),
        };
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

impl Page for CapSeekPage {
    fn title(&self) -> &str {
        "CapSeek"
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
            CapStatus::TagFound => Some(("TAG", Tone::Ok)),
            CapStatus::Scanning => Some(("MON", Tone::Info)),
            CapStatus::NfcPolling => Some(("NFC", Tone::Info)),
            CapStatus::Holding => Some(("HOLD", Tone::Warning)),
            CapStatus::Connecting => Some(("INIT", Tone::Info)),
            CapStatus::NoCap => Some(("NO CAP", Tone::Critical)),
            CapStatus::Paused => None,
        }
    }

    fn about(&self) -> &str {
        "Sub-GHz (CC1101) & NFC (ST25R3916) monitor for the Cardputer Zero Cap. 5 switches Sub-GHz/NFC, 6 toggles Scan/Poll, 7 opens Log/Vault."
    }

    fn bars(&self) -> Bars {
        let mode_lbl = match self.mode {
            CapMode::SubGhz => "NFC",
            CapMode::Nfc => "SubGHz",
        };
        let scan_lbl = match self.mode {
            CapMode::SubGhz => "Mon",
            CapMode::Nfc => "Poll",
        };
        let log_lbl = match self.mode {
            CapMode::SubGhz => "Log",
            CapMode::Nfc => "Vault",
        };
        Bars::top()
            .chip(5, Chip::new("repeat", mode_lbl).runs(CMD_SWITCH_MODE))
            .chip(
                6,
                Chip::new("radar", scan_lbl)
                    .runs(CMD_TOGGLE_SCAN)
                    .on(self.scanning),
            )
            .chip(7, Chip::new("list", log_lbl).runs(CMD_OPEN_LOG))
    }

    fn commands(&self, c: &mut Commands) {
        c.group("Cap");
        c.add(Command::action(CMD_SWITCH_MODE, "Switch Sub-GHz / NFC").keys("m"));
        c.add(
            Command::action(CMD_INSPECT_BURST, "Inspect last burst")
                .keys("i")
                .opens()
                .enabled(self.tel.last_burst.is_some()),
        );
        c.add(Command::action(CMD_OPEN_LOG, "Sub-GHz signal log").keys("l").opens());
        c.add(Command::action(CMD_NFC_VAULT, "NFC tag vault").keys("n").opens());
        c.add(Command::action(CMD_ZONES, "Sub-GHz zones").keys("o").opens());

        c.group("Sub-GHz Radio");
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
        self.refresh_ctx();
        match act {
            Some(Pending::TuneSub(hz)) => {
                self.mode = CapMode::SubGhz;
                self.freq_hz = hz;
                self.scanning = false;
                self.send(CapCmd::SetMode(CapMode::SubGhz));
                self.send(CapCmd::TuneSub(hz));
            }
            Some(Pending::ZoneChanged) => {
                self.save_settings(cx);
            }
            None => {}
        }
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
                        CapMode::Nfc => cx.push(NfcVaultPage::new(st)),
                    }
                }
            }
            CMD_NFC_VAULT => {
                if let Some(st) = self.store.as_ref().cloned() {
                    cx.push(NfcVaultPage::new(st));
                }
            }
            CMD_ZONES => {
                if let Some(st) = self.store.as_ref().cloned() {
                    cx.push(ZonesPage::new(st, Arc::clone(&self.pending)));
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

    fn key(&mut self, key: Key, _: &mut Cx) {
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
                    self.scanning = !self.scanning;
                    self.send(CapCmd::SetScanning(self.scanning));
                }
                _ => {}
            }
        } else if key == Key::Enter {
            self.scanning = !self.scanning;
            self.send(CapCmd::SetScanning(self.scanning));
        }
    }

    fn draw(&self, ui: &mut Ui) {
        let t = *ui.theme();
        let (x, w) = ui.column();

        match self.mode {
            CapMode::SubGhz => {
                // 1. Frequency + modulation badge (30 px)
                let r1 = ui.take(30);
                let fstr = format!("{} MHz", fmt_mhz(self.tel.freq_hz));
                let fcol = if self.tel.status == CapStatus::Burst {
                    t.c.tone(Tone::Ok)
                } else {
                    t.c.fg
                };
                t.f.big.draw(ui.canvas(), x, r1.y + 24, &fstr, fcol);

                let badge = self.tel.sub_mod.label();
                let bw = t.f.small.measure(badge);
                let br = Rect::new(x + w - bw - 10, r1.y + 6, bw + 10, 17);
                ui.canvas().round_rect(br, 4, t.c.surface);
                t.f.small.draw(ui.canvas(), br.x + 5, br.y + 12, badge, t.c.accent);

                // 2. Last burst protocol + count (15 px)
                let r2 = ui.take(15);
                let cnt = format!("{} logged", self.tel.learned_count);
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
                // Clean NFC Inspector card
                let r1 = ui.take(26);
                let hdr = if let Some(tag) = &self.tel.last_tag {
                    tag.tag_type.as_str()
                } else {
                    "NFC 13.56 MHz Ready"
                };
                let hcol = if self.tel.status == CapStatus::TagFound {
                    t.c.tone(Tone::Ok)
                } else {
                    t.c.fg
                };
                t.f.title.draw_elided(ui.canvas(), x, r1.y + 20, hdr, w, hcol);

                let card = ui.take(76);
                let cbox = Rect::new(x, card.y + 4, w, card.h - 8);
                ui.canvas().round_rect(cbox, 6, t.c.surface);

                if let Some(tag) = &self.tel.last_tag {
                    t.f.small.draw(ui.canvas(), cbox.x + 8, cbox.y + 16, "UID", t.c.muted);
                    t.f.body_bold.draw_elided(
                        ui.canvas(),
                        cbox.x + 8,
                        cbox.y + 34,
                        &tag.uid_hex,
                        cbox.w - 16,
                        t.c.accent,
                    );
                    let meta = format!("ATQA {} · SAK {} · {} saved", tag.atqa, tag.sak, self.tel.nfc_count);
                    t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 49, &meta, cbox.w - 16, t.c.muted);
                    if !tag.ndef_text.is_empty() {
                        let nd = format!("NDEF: {}", tag.ndef_text);
                        t.f.small.draw_elided(ui.canvas(), cbox.x + 8, cbox.y + 62, &nd, cbox.w - 16, t.c.tone(Tone::Ok));
                    }
                } else {
                    t.f.body.draw_elided(
                        ui.canvas(),
                        cbox.x + 10,
                        cbox.y + 30,
                        "Hold an NFC tag near the Cap",
                        cbox.w - 20,
                        t.c.muted,
                    );
                    let sub = format!("Saved vault: {} tags", self.tel.nfc_count);
                    t.f.small.draw(ui.canvas(), cbox.x + 10, cbox.y + 50, &sub, t.c.accent);
                }

                let foot = ui.take(20);
                let scol = if self.tel.status == CapStatus::NoCap {
                    t.c.tone(Tone::Critical)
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
        Bars::top().chip(
            7,
            Chip::new("ban", "Skip")
                .runs(LOG_SKIP)
                .disabled(self.items.is_empty()),
        )
    }

    fn commands(&self, c: &mut Commands) {
        c.group("Sub-GHz Log");
        c.add(Command::action(LOG_SKIP, "Toggle skip").keys("7").enabled(!self.items.is_empty()));
        c.add(Command::action(LOG_CLEAR, "Clear band log").confirm().enabled(!self.items.is_empty()));
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        let bid = SUB_BANDS[self.band_idx].id;
        match id {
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

/// Page 3: Saved NFC Tag Vault.
struct NfcVaultPage {
    store: Arc<Mutex<CapStore>>,
    list: List,
    items: Vec<SavedNfcTag>,
}

impl NfcVaultPage {
    fn new(store: Arc<Mutex<CapStore>>) -> Self {
        let mut this = Self {
            store,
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
        c.add(Command::action(NFC_RENAME, "Label tag").keys("r").opens().enabled(!self.items.is_empty()));
        c.add(Command::action(NFC_DELETE, "Delete tag").confirm().enabled(!self.items.is_empty()));
    }

    fn command(&mut self, id: u32, _: Step, cx: &mut Cx) {
        match id {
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
            cx.push(NfcDetailPage { tag: t });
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
            .map(|t| format!("{} · {}x", t.tag_type, t.seen_count))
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

        // Decoded summary row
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

        // Visual OOK digital pulse waveform box (48 px)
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

        // Timing metrics footer
        let r4 = ui.take(24);
        let timing = format!(
            "Pulses: {} · Short: {}us · Long: {}us",
            self.burst.pulses, self.burst.short_us, self.burst.long_us
        );
        t.f.small.draw_elided(ui.canvas(), x, r4.y + 14, &timing, w, t.c.muted);
    }
}

/// Page 6: Saved NFC Tag Detail Screen.
struct NfcDetailPage {
    tag: SavedNfcTag,
}

impl Page for NfcDetailPage {
    fn title(&self) -> &str {
        "NFC Tag"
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
        ui.readout("Seen", &format!("{}x", self.tag.seen_count));
        if !self.tag.ndef_text.is_empty() {
            ui.section("NDEF / ATS");
            ui.text(&self.tag.ndef_text);
        }
    }
}

fn main() {
    let sim_mode = std::env::args().any(|a| a == "--sim");
    gh0st_app::run(CapSeekPage::new(sim_mode));
}
