//! TI CC1101 Sub-GHz transceiver driver over `/dev/spidev0.1` (Cardputer Zero Cap)
//! + realistic `MockCc1101` backend for offline `--sim` testing.

use crate::decoder::{DecodedBurst, WAVEFORM_LEN, decode_burst};
use crate::spi::SpiDev;
use std::io;
use std::thread;
use std::time::Duration;

const CC1101_DEV: &str = "/dev/spidev0.1";
const CC1101_XTAL_HZ: f64 = 26_000_000.0;

// Command strobes
const SRES: u8 = 0x30;
const SCAL: u8 = 0x33;
const SRX: u8 = 0x34;
const STX: u8 = 0x35;
const SIDLE: u8 = 0x36;
const SPWD: u8 = 0x39;
const SFRX: u8 = 0x3A;
const SFTX: u8 = 0x3B;

// Configuration registers
const IOCFG2: u8 = 0x00;
const IOCFG0: u8 = 0x02;
const FIFOTHR: u8 = 0x03;
const PKTLEN: u8 = 0x06;
const PKTCTRL1: u8 = 0x07;
const PKTCTRL0: u8 = 0x08;
const FSCTRL1: u8 = 0x0B;
const FSCTRL0: u8 = 0x0C;
const FREQ2: u8 = 0x0D;
const FREQ1: u8 = 0x0E;
const FREQ0: u8 = 0x0F;
const MDMCFG4: u8 = 0x10;
const MDMCFG3: u8 = 0x11;
const MDMCFG2: u8 = 0x12;
const MDMCFG1: u8 = 0x13;
const MDMCFG0: u8 = 0x14;
const DEVIATN: u8 = 0x15;
const MCSM1: u8 = 0x17;
const MCSM0: u8 = 0x18;
const FOCCFG: u8 = 0x19;
const AGCCTRL2: u8 = 0x1B;
const AGCCTRL1: u8 = 0x1C;
const AGCCTRL0: u8 = 0x1D;
const FREND1: u8 = 0x21;
const FREND0: u8 = 0x22;
const FSCAL3: u8 = 0x23;
const FSCAL2: u8 = 0x24;
const FSCAL1: u8 = 0x25;
const FSCAL0: u8 = 0x26;
const TEST2: u8 = 0x2C;
const TEST1: u8 = 0x2D;
const TEST0: u8 = 0x2E;

// Status registers (read with burst bit 0xC0)
const PARTNUM: u8 = 0x30;
const VERSION: u8 = 0x31;
const RSSI: u8 = 0x34;
const TXBYTES: u8 = 0x3A;
const RXBYTES: u8 = 0x3B;
const PATABLE: u8 = 0x3E;
const TXFIFO: u8 = 0x3F;
const RXFIFO: u8 = 0x3F;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SubMod {
    Ook,
    Fsk2,
}

impl SubMod {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Ook => "OOK/ASK",
            Self::Fsk2 => "2-FSK",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SubBand {
    pub id: &'static str,
    pub name: &'static str,
    pub start_hz: u32,
    pub end_hz: u32,
    pub default_hz: u32,
    pub step_hz: u32,
    pub default_mod: SubMod,
}

pub const SUB_BANDS: &[SubBand] = &[
    SubBand {
        id: "433",
        name: "433 ISM",
        start_hz: 433_050_000,
        end_hz: 434_790_000,
        default_hz: 433_920_000,
        step_hz: 30_000,
        default_mod: SubMod::Ook,
    },
    SubBand {
        id: "868",
        name: "868 ISM",
        start_hz: 863_000_000,
        end_hz: 870_000_000,
        default_hz: 868_350_000,
        step_hz: 110_000,
        default_mod: SubMod::Fsk2,
    },
    SubBand {
        id: "pmr",
        name: "PMR446",
        start_hz: 446_006_250,
        end_hz: 446_193_750,
        default_hz: 446_006_250,
        step_hz: 12_500,
        default_mod: SubMod::Fsk2,
    },
    SubBand {
        id: "315",
        name: "315 ISM",
        start_hz: 314_500_000,
        end_hz: 315_500_000,
        default_hz: 315_000_000,
        step_hz: 25_000,
        default_mod: SubMod::Ook,
    },
    SubBand {
        id: "915",
        name: "915 ISM",
        start_hz: 902_000_000,
        end_hz: 928_000_000,
        default_hz: 915_000_000,
        step_hz: 400_000,
        default_mod: SubMod::Fsk2,
    },
];

#[derive(Debug, Clone)]
pub struct BurstCapture {
    pub freq_hz: u32,
    pub rssi_dbm: f32,
    pub proto_hint: String,
    pub detail: String,
    pub hex_sig: String,
    pub short_us: u32,
    pub long_us: u32,
    pub pulses: u32,
    pub interest_score: u8,
    pub is_noise: bool,
    pub waveform: [u8; WAVEFORM_LEN],
    pub raw_pulses_us: Vec<i32>,
}

pub trait SubRadio: Send {
    fn info(&self) -> String;
    fn set_modulation(&mut self, m: SubMod) -> io::Result<()>;
    fn set_deep_mode(&mut self, enable: bool, narrow_bw: bool, m: SubMod) -> io::Result<()>;
    fn set_freq(&mut self, hz: u32) -> io::Result<()>;
    fn read_rssi_dbm(&mut self) -> io::Result<f32>;
    fn capture_burst(&mut self, freq_hz: u32, rssi_dbm: f32, m: SubMod) -> io::Result<BurstCapture>;
    fn capture_deep_burst(
        &mut self,
        freq_hz: u32,
        rssi_dbm: f32,
        noise_dbm: f32,
        thresh_db: i32,
        m: SubMod,
    ) -> io::Result<BurstCapture>;
    fn tx_raw_ook(&mut self, freq_hz: u32, pulses_us: &[i32]) -> io::Result<usize>;
    fn power_down(&mut self);
}

pub fn open_sub_radio(demo: bool) -> io::Result<Box<dyn SubRadio>> {
    if demo {
        Ok(Box::new(MockCc1101::new()))
    } else {
        Ok(Box::new(HwCc1101::open()?))
    }
}

pub struct HwCc1101 {
    spi: SpiDev,
    version: u8,
    cur_mod: SubMod,
}

impl HwCc1101 {
    pub fn open() -> io::Result<Self> {
        let spi = SpiDev::open(CC1101_DEV, 0, 2_000_000)
            .map_err(|e| io::Error::new(e.kind(), format!("CC1101 SPI open failed ({CC1101_DEV}): {e}")))?;

        let mut this = Self {
            spi,
            version: 0,
            cur_mod: SubMod::Ook,
        };
        this.strobe(SRES)?;
        thread::sleep(Duration::from_millis(5));

        let part = this.read_status(PARTNUM)?;
        let ver = this.read_status(VERSION)?;
        if ver == 0x00 || ver == 0xFF {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("No CC1101 Cap detected (part=0x{part:02X}, ver=0x{ver:02X})"),
            ));
        }
        this.version = ver;
        this.init_regs(SubMod::Ook)?;
        Ok(this)
    }

    fn strobe(&mut self, cmd: u8) -> io::Result<u8> {
        let tx = [cmd];
        let mut rx = [0u8; 1];
        self.spi.transfer(&tx, &mut rx)?;
        Ok(rx[0])
    }

    fn write_reg(&mut self, addr: u8, val: u8) -> io::Result<()> {
        let tx = [addr & 0x3F, val];
        let mut rx = [0u8; 2];
        self.spi.transfer(&tx, &mut rx)
    }

    fn read_status(&mut self, addr: u8) -> io::Result<u8> {
        let tx = [addr | 0xC0, 0x00];
        let mut rx = [0u8; 2];
        self.spi.transfer(&tx, &mut rx)?;
        Ok(rx[1])
    }

    fn read_burst(&mut self, addr: u8, out: &mut [u8]) -> io::Result<()> {
        let mut tx = vec![0u8; out.len() + 1];
        let mut rx = vec![0u8; out.len() + 1];
        tx[0] = addr | 0xC0;
        self.spi.transfer(&tx, &mut rx)?;
        out.copy_from_slice(&rx[1..]);
        Ok(())
    }

    fn write_burst(&mut self, addr: u8, data: &[u8]) -> io::Result<()> {
        let mut tx = Vec::with_capacity(data.len() + 1);
        tx.push(addr | 0x40);
        tx.extend_from_slice(data);
        let mut rx = vec![0u8; tx.len()];
        self.spi.transfer(&tx, &mut rx)
    }

    fn init_regs(&mut self, m: SubMod) -> io::Result<()> {
        self.strobe(SIDLE)?;
        self.strobe(SFRX)?;

        // SmartRF baseline for 26 MHz XTAL, continuous async/raw RX, linear RSSI.
        self.write_reg(IOCFG2, 0x2F)?; // GDO2 = HW0 (RF switch control)
        self.write_reg(IOCFG0, 0x06)?;
        self.write_reg(FIFOTHR, 0x47)?;
        self.write_reg(PKTLEN, 0x40)?;
        self.write_reg(PKTCTRL1, 0x00)?;
        self.write_reg(PKTCTRL0, 0x02)?; // Infinite packet length, raw RXFIFO
        self.write_reg(FSCTRL1, 0x06)?;
        self.write_reg(FSCTRL0, 0x00)?;
        // RX filter BW ~203 kHz, data rate ~10.0 kbps (~100 us/bit) for crisp EV1527 & Weather decoding.
        self.write_reg(MDMCFG4, 0x88)?;
        self.write_reg(MDMCFG3, 0x93)?;
        let mod_bits = match m {
            SubMod::Ook => 0x30,  // ASK/OOK, no sync word
            SubMod::Fsk2 => 0x00, // 2-FSK, no sync word
        };
        self.write_reg(MDMCFG2, mod_bits)?;
        self.write_reg(MDMCFG1, 0x22)?;
        self.write_reg(MDMCFG0, 0xF8)?;
        self.write_reg(DEVIATN, 0x35)?;
        self.write_reg(MCSM1, 0x30)?; // Stay in RX
        self.write_reg(MCSM0, 0x18)?; // Auto-calibrate on IDLE -> RX
        self.write_reg(FOCCFG, 0x16)?;
        self.write_reg(AGCCTRL2, 0x03)?;
        self.write_reg(AGCCTRL1, 0x00)?;
        self.write_reg(AGCCTRL0, 0x91)?;
        self.write_reg(FREND1, 0x56)?;
        self.write_reg(FREND0, 0x11)?;
        self.write_reg(FSCAL3, 0xE9)?;
        self.write_reg(FSCAL2, 0x2A)?;
        self.write_reg(FSCAL1, 0x00)?;
        self.write_reg(FSCAL0, 0x1F)?;
        self.write_reg(TEST2, 0x81)?;
        self.write_reg(TEST1, 0x35)?;
        self.write_reg(TEST0, 0x09)?;
        self.cur_mod = m;
        Ok(())
    }
}

impl SubRadio for HwCc1101 {
    fn info(&self) -> String {
        format!("CC1101 v0x{:02X}", self.version)
    }

    fn set_modulation(&mut self, m: SubMod) -> io::Result<()> {
        if self.cur_mod != m {
            self.init_regs(m)?;
        }
        Ok(())
    }

    fn set_deep_mode(&mut self, enable: bool, narrow_bw: bool, m: SubMod) -> io::Result<()> {
        self.init_regs(m)?;
        if enable {
            // 20 kbps (~50 us/bit) for crisp multi-frame RAW .sub pulse capture.
            // MDMCFG4: 0xB9 = 116 kHz narrow BW, DRATE_E=9; 0x89 = 203 kHz BW, DRATE_E=9.
            self.write_reg(MDMCFG4, if narrow_bw { 0xB9 } else { 0x89 })?;
            self.write_reg(MDMCFG3, 0x93)?;
        }
        Ok(())
    }

    fn set_freq(&mut self, hz: u32) -> io::Result<()> {
        self.strobe(SIDLE)?;
        // Switch GDO2 RF path for low (<600 MHz) vs high (>=600 MHz) matching network.
        let gdo2 = if hz < 600_000_000 { 0x2F } else { 0x6F };
        self.write_reg(IOCFG2, gdo2)?;

        let reg = ((hz as f64) * 65536.0 / CC1101_XTAL_HZ).round() as u32;
        self.write_reg(FREQ2, ((reg >> 16) & 0xFF) as u8)?;
        self.write_reg(FREQ1, ((reg >> 8) & 0xFF) as u8)?;
        self.write_reg(FREQ0, (reg & 0xFF) as u8)?;
        self.strobe(SCAL)?;
        thread::sleep(Duration::from_micros(750));
        self.strobe(SRX)?;
        thread::sleep(Duration::from_micros(600));
        Ok(())
    }

    fn read_rssi_dbm(&mut self) -> io::Result<f32> {
        let raw = self.read_status(RSSI)? as i8;
        Ok((raw as f32) * 0.5 - 74.0)
    }

    fn capture_burst(&mut self, freq_hz: u32, rssi_dbm: f32, m: SubMod) -> io::Result<BurstCapture> {
        self.strobe(SIDLE)?;
        self.strobe(SFRX)?;
        self.strobe(SRX)?;

        // Drain RXFIFO across ~140 ms (~175 bytes at 10 kbps = ~100 us/bit) to catch full EV1527/Weather frames.
        let mut raw = Vec::with_capacity(200);
        for _ in 0..7 {
            thread::sleep(Duration::from_millis(20));
            let avail = (self.read_status(RXBYTES)? & 0x7F) as usize;
            let n = avail.min(48);
            if n > 0 {
                let start = raw.len();
                raw.resize(start + n, 0);
                self.read_burst(RXFIFO, &mut raw[start..])?;
            }
            if raw.len() >= 192 {
                break;
            }
        }
        let d: DecodedBurst = decode_burst(freq_hz, m, &raw, 100);
        Ok(BurstCapture {
            freq_hz,
            rssi_dbm,
            proto_hint: d.proto_name,
            detail: d.detail,
            hex_sig: d.hex_sig,
            short_us: d.short_us,
            long_us: d.long_us,
            pulses: d.pulses,
            interest_score: d.interest_score,
            is_noise: d.is_noise,
            waveform: d.waveform,
            raw_pulses_us: d.raw_pulses_us,
        })
    }

    fn capture_deep_burst(
        &mut self,
        freq_hz: u32,
        rssi_dbm: f32,
        noise_dbm: f32,
        thresh_db: i32,
        m: SubMod,
    ) -> io::Result<BurstCapture> {
        self.strobe(SIDLE)?;
        self.strobe(SFRX)?;
        self.strobe(SRX)?;

        // Continuous high-res drain at 20 kbps (~50 us/bit = 2.5 KB/s) up to ~1.6 s while active!
        let mut raw = Vec::with_capacity(4096);
        let mut peak = rssi_dbm;
        let mut quiet_ticks = 0u32;
        let cutoff = noise_dbm + (thresh_db as f32 - 3.0).max(4.0);

        for tick in 0..160 {
            thread::sleep(Duration::from_millis(10));
            let rxb = self.read_status(RXBYTES)?;
            if (rxb & 0x80) != 0 {
                // FIFO overflow -> reset cleanly and keep going
                self.strobe(SIDLE)?;
                self.strobe(SFRX)?;
                self.strobe(SRX)?;
                continue;
            }
            let avail = (rxb & 0x7F) as usize;
            let n = avail.min(60);
            if n > 0 {
                let start = raw.len();
                raw.resize(start + n, 0);
                self.read_burst(RXFIFO, &mut raw[start..])?;
            }
            if let Ok(cur_r) = self.read_rssi_dbm() {
                if cur_r > peak {
                    peak = cur_r;
                }
                if cur_r >= cutoff {
                    quiet_ticks = 0;
                } else {
                    quiet_ticks += 1;
                }
            }
            // Wait at least 220 ms min, then stop after 150 ms of quiet (catches multi-frame repeats!)
            if (tick >= 22 && quiet_ticks >= 15) || raw.len() >= 4096 {
                break;
            }
        }

        let d: DecodedBurst = decode_burst(freq_hz, m, &raw, 50);
        Ok(BurstCapture {
            freq_hz,
            rssi_dbm: peak,
            proto_hint: d.proto_name,
            detail: d.detail,
            hex_sig: d.hex_sig,
            short_us: d.short_us,
            long_us: d.long_us,
            pulses: d.pulses,
            interest_score: d.interest_score,
            is_noise: d.is_noise,
            waveform: d.waveform,
            raw_pulses_us: d.raw_pulses_us,
        })
    }

    fn tx_raw_ook(&mut self, freq_hz: u32, pulses_us: &[i32]) -> io::Result<usize> {
        if pulses_us.is_empty() {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "Empty .sub capture"));
        }
        // Pack signed microsecond pulses (+HIGH / -LOW) into 50 us/bit (20.0 kbps) raw OOK bitstream
        let mut bits_bytes: Vec<u8> = Vec::with_capacity(4096);
        let mut cur_byte = 0u8;
        let mut bit_pos = 0u8;
        let max_bytes = 20_000usize;
        for &p in pulses_us {
            let level = if p > 0 { 1u8 } else { 0u8 };
            let n_bits = ((p.unsigned_abs() + 25) / 50).clamp(1, 2000) as usize;
            for _ in 0..n_bits {
                cur_byte = (cur_byte << 1) | level;
                bit_pos += 1;
                if bit_pos == 8 {
                    bits_bytes.push(cur_byte);
                    cur_byte = 0;
                    bit_pos = 0;
                    if bits_bytes.len() >= max_bytes {
                        break;
                    }
                }
            }
            if bits_bytes.len() >= max_bytes {
                break;
            }
        }
        if bit_pos > 0 && bits_bytes.len() < max_bytes {
            bits_bytes.push(cur_byte << (8 - bit_pos));
        }
        bits_bytes.push(0);
        bits_bytes.push(0);

        self.strobe(SIDLE)?;
        self.strobe(SFTX)?;
        self.set_freq(freq_hz)?;
        self.write_reg(PKTCTRL0, 0x02)?;
        self.write_reg(MDMCFG4, 0x89)?;
        self.write_reg(MDMCFG3, 0x93)?;
        self.write_reg(MDMCFG2, 0x30)?;
        self.write_reg(FREND0, 0x11)?;
        self.write_burst(PATABLE, &[0x00, 0xC0])?;
        self.strobe(SCAL)?;
        thread::sleep(Duration::from_millis(2));

        let mut offset = 0usize;
        let prefill = bits_bytes.len().min(60);
        self.write_burst(TXFIFO, &bits_bytes[..prefill])?;
        offset += prefill;
        self.strobe(STX)?;

        let mut loops = 0u32;
        while offset < bits_bytes.len() && loops < 6000 {
            let queued = (self.read_status(TXBYTES)? & 0x7F) as usize;
            let free = 64usize.saturating_sub(queued);
            if free >= 16 {
                let take = (free - 4).min(bits_bytes.len() - offset).min(32);
                self.write_burst(TXFIFO, &bits_bytes[offset..offset + take])?;
                offset += take;
            } else {
                thread::sleep(Duration::from_millis(2));
            }
            loops += 1;
        }
        for _ in 0..80 {
            if (self.read_status(TXBYTES)? & 0x7F) == 0 {
                break;
            }
            thread::sleep(Duration::from_millis(2));
        }
        self.strobe(SIDLE)?;
        self.strobe(SFTX)?;
        let _ = self.init_regs(self.cur_mod);
        Ok(bits_bytes.len())
    }

    fn power_down(&mut self) {
        let _ = self.strobe(SIDLE);
        let _ = self.strobe(SPWD);
    }
}

impl Drop for HwCc1101 {
    fn drop(&mut self) {
        self.power_down();
    }
}

/// Realistic offline simulator for CC1101 Sub-GHz sweeps & bursts.
pub struct MockCc1101 {
    freq_hz: u32,
    tick: u32,
    rng: u64,
}

impl MockCc1101 {
    pub fn new() -> Self {
        Self {
            freq_hz: 433_920_000,
            tick: 0,
            rng: 0x4339_2000_8683_5001,
        }
    }

    fn jitter(&mut self) -> f32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng = x;
        ((x & 0xFF) as f32 / 255.0) * 4.0 - 2.0
    }
}

impl SubRadio for MockCc1101 {
    fn info(&self) -> String {
        "DemoSim CC1101".into()
    }

    fn set_modulation(&mut self, _: SubMod) -> io::Result<()> {
        Ok(())
    }

    fn set_deep_mode(&mut self, _: bool, _: bool, _: SubMod) -> io::Result<()> {
        Ok(())
    }

    fn set_freq(&mut self, hz: u32) -> io::Result<()> {
        self.freq_hz = hz;
        self.tick = self.tick.wrapping_add(1);
        thread::sleep(Duration::from_millis(2));
        Ok(())
    }

    fn read_rssi_dbm(&mut self) -> io::Result<f32> {
        let base = -98.0 + self.jitter();
        let f = self.freq_hz;
        // Simulated local 433 MHz weather station (433.920) & garage remote (433.420)
        // and 868 MHz smart meter / sensor (868.350 & 868.950).
        if f.abs_diff(433_920_000) < 25_000 {
            return Ok(-52.0 + self.jitter());
        }
        if f.abs_diff(433_420_000) < 25_000 && (self.tick / 20) % 2 == 0 {
            return Ok(-64.0 + self.jitter());
        }
        if f.abs_diff(868_350_000) < 70_000 {
            return Ok(-58.0 + self.jitter());
        }
        if f.abs_diff(868_950_000) < 70_000 {
            return Ok(-69.0 + self.jitter());
        }
        if f.abs_diff(446_006_250) < 10_000 {
            return Ok(-61.0 + self.jitter());
        }
        Ok(base)
    }

    fn capture_burst(&mut self, freq_hz: u32, rssi_dbm: f32, m: SubMod) -> io::Result<BurstCapture> {
        let mut wf = [0u8; WAVEFORM_LEN];
        for (i, slot) in wf.iter_mut().enumerate() {
            *slot = if (i % 5) < 2 || (i % 11) == 0 { 1 } else { 0 };
        }
        let (proto, detail, hex, s_us, l_us, p) = if freq_hz.abs_diff(433_920_000) < 30_000 {
            ("Nexus Weather", "Ch1 21.4C 48%", "420D60", 500, 2000, 74)
        } else if freq_hz.abs_diff(433_420_000) < 30_000 {
            ("EV1527 24b", "Addr A4F20 · Btn 9", "A4F209", 300, 900, 50)
        } else if (868_000_000..=870_000_000).contains(&freq_hz) {
            ("868 FSK/Sensor", "64p · 200/400us", "8E10B2", 200, 400, 64)
        } else {
            (m.label(), "32 pulses", "1A2B3C", 400, 800, 32)
        };
        Ok(BurstCapture {
            freq_hz,
            rssi_dbm,
            proto_hint: proto.to_string(),
            detail: detail.to_string(),
            hex_sig: hex.to_string(),
            short_us: s_us,
            long_us: l_us,
            pulses: p,
            interest_score: 95,
            is_noise: false,
            waveform: wf,
            raw_pulses_us: vec![350, -1050, 1050, -350, 350, -1050, 350, -9500],
        })
    }

    fn capture_deep_burst(
        &mut self,
        freq_hz: u32,
        rssi_dbm: f32,
        _noise_dbm: f32,
        _thresh_db: i32,
        m: SubMod,
    ) -> io::Result<BurstCapture> {
        thread::sleep(Duration::from_millis(220));
        self.capture_burst(freq_hz, rssi_dbm, m)
    }

    fn tx_raw_ook(&mut self, _freq_hz: u32, pulses_us: &[i32]) -> io::Result<usize> {
        thread::sleep(Duration::from_millis(120));
        Ok(pulses_us.len())
    }

    fn power_down(&mut self) {}
}
