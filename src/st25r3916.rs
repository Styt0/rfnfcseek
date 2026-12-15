//! ST25R3916 NFC 13.56 MHz reader over `/dev/spidev0.2` (Cardputer Zero Cap)
//! + `MockNfc` backend for offline `--sim` testing.
//!
//! Note: On Cardputer Zero, `/dev/spidev0.2` is exposed when the
//! `spi0-spidev2-gpio22-overlay` device tree overlay is active.

use crate::spi::SpiDev;
use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

const ST25_DEV: &str = "/dev/spidev0.2";

// ST25R3916 Space A registers
const OP_CTRL: u8 = 0x02;
const MODE: u8 = 0x03;
const BIT_RATE: u8 = 0x04;
const ISO14443A_NFC: u8 = 0x05;
const RX_CONF1: u8 = 0x0B;
const RX_CONF2: u8 = 0x0C;
const FIFO_STATUS1: u8 = 0x1E;
const FIFO_STATUS2: u8 = 0x1F;
const IC_IDENTITY: u8 = 0x3F;

// Direct commands (0xC0 | cmd)
const CMD_SET_DEFAULT: u8 = 0xC1;
const CMD_STOP: u8 = 0xC2;
const CMD_TX_WITH_CRC: u8 = 0xC4;
const CMD_TX_NO_CRC: u8 = 0xC5;
const CMD_TX_WUPA: u8 = 0xC7;
const CMD_CLEAR_FIFO: u8 = 0xDB;

const NUM_TX_BYTES1: u8 = 0x22;
const NUM_TX_BYTES2: u8 = 0x23;

#[derive(Debug, Clone)]
pub struct NfcTagRead {
    pub uid_hex: String,
    pub tag_type: String,
    pub atqa: String,
    pub sak: String,
    pub ndef_text: String,
}

pub trait NfcReader: Send {
    fn info(&self) -> String;
    fn poll_tag(&mut self) -> io::Result<Option<NfcTagRead>>;
    fn field_off(&mut self);
}

pub fn open_nfc_reader(demo: bool) -> io::Result<Box<dyn NfcReader>> {
    if demo {
        Ok(Box::new(MockNfc::new()))
    } else {
        Ok(Box::new(HwSt25r3916::open()?))
    }
}

pub struct HwSt25r3916 {
    spi: SpiDev,
    ic_id: u8,
}

impl HwSt25r3916 {
    pub fn open() -> io::Result<Self> {
        if !Path::new(ST25_DEV).exists() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                "No /dev/spidev0.2 (load spi0-spidev2-gpio22-overlay)",
            ));
        }
        // ST25R3916 uses SPI Mode 1 (CPOL=0, CPHA=1).
        let spi = SpiDev::open(ST25_DEV, 1, 2_000_000)
            .map_err(|e| io::Error::new(e.kind(), format!("NFC SPI open failed: {e}")))?;

        let mut this = Self { spi, ic_id: 0 };
        this.cmd(CMD_SET_DEFAULT)?;
        thread::sleep(Duration::from_millis(5));
        let id = this.read_reg(IC_IDENTITY)?;
        if id == 0x00 || id == 0xFF {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("No ST25R3916 NFC chip detected (id=0x{id:02X})"),
            ));
        }
        this.ic_id = id;
        this.field_off();
        Ok(this)
    }

    fn cmd(&mut self, direct_cmd: u8) -> io::Result<()> {
        let tx = [direct_cmd];
        let mut rx = [0u8; 1];
        self.spi.transfer(&tx, &mut rx)
    }

    fn read_reg(&mut self, addr: u8) -> io::Result<u8> {
        let tx = [0x40 | (addr & 0x3F), 0x00];
        let mut rx = [0u8; 2];
        self.spi.transfer(&tx, &mut rx)?;
        Ok(rx[1])
    }

    fn write_reg(&mut self, addr: u8, val: u8) -> io::Result<()> {
        let tx = [addr & 0x3F, val];
        let mut rx = [0u8; 2];
        self.spi.transfer(&tx, &mut rx)
    }

    fn write_fifo(&mut self, data: &[u8]) -> io::Result<()> {
        let mut tx = Vec::with_capacity(data.len() + 1);
        tx.push(0x80); // FIFO Load
        tx.extend_from_slice(data);
        let mut rx = vec![0u8; tx.len()];
        self.spi.transfer(&tx, &mut rx)
    }

    fn read_fifo(&mut self) -> io::Result<Vec<u8>> {
        let b1 = self.read_reg(FIFO_STATUS1)? as usize;
        let b2 = ((self.read_reg(FIFO_STATUS2)? & 0xC0) as usize) << 2;
        let len = (b1 | b2).min(64);
        if len == 0 {
            return Ok(Vec::new());
        }
        let mut tx = vec![0u8; len + 1];
        let mut rx = vec![0u8; len + 1];
        tx[0] = 0x9F; // FIFO Read
        self.spi.transfer(&tx, &mut rx)?;
        Ok(rx[1..].to_vec())
    }

    fn transceive(&mut self, payload: &[u8], with_crc: bool, wait_ms: u64) -> io::Result<Vec<u8>> {
        self.cmd(CMD_STOP)?;
        self.cmd(CMD_CLEAR_FIFO)?;
        let nbits = (payload.len() as u16) * 8;
        self.write_reg(NUM_TX_BYTES1, ((nbits >> 8) & 0xFF) as u8)?;
        self.write_reg(NUM_TX_BYTES2, (nbits & 0xFF) as u8)?;
        self.write_fifo(payload)?;
        self.cmd(if with_crc { CMD_TX_WITH_CRC } else { CMD_TX_NO_CRC })?;
        thread::sleep(Duration::from_millis(wait_ms));
        self.read_fifo()
    }

    fn read_type2_version(&mut self) -> Option<&'static str> {
        // NXP GET_VERSION (0x60) returns 8 bytes: [hdr, vendor, type, subtype, maj, min, storage, proto]
        let resp = self.transceive(&[0x60], true, 8).ok()?;
        if resp.len() < 7 || resp[1] != 0x04 {
            return None;
        }
        match (resp[2], resp[6]) {
            (0x04, 0x0F) => Some("NTAG213 (144 B)"),
            (0x04, 0x11) => Some("NTAG215 (504 B)"),
            (0x04, 0x13) => Some("NTAG216 (888 B)"),
            (0x03, 0x0B) => Some("Ultralight EV1 (48 B)"),
            (0x03, 0x0E) => Some("Ultralight EV1 (128 B)"),
            _ => None,
        }
    }

    fn read_type2_ndef(&mut self) -> String {
        // Read pages 4..19 (64 bytes) of NTAG/Ultralight Type 2 tags to extract NDEF URI/Text.
        let mut mem = Vec::with_capacity(64);
        for page in [4u8, 8, 12, 16] {
            if let Ok(resp) = self.transceive(&[0x30, page], true, 8)
                && resp.len() >= 16
            {
                mem.extend_from_slice(&resp[..16]);
            } else {
                break;
            }
        }
        parse_ndef_tlv(&mem)
    }

    fn read_iso4_ats(&mut self) -> String {
        // RATS (0xE0, 0x80) requests ATS on ISO14443-4 smartcards / DESFire.
        if let Ok(ats) = self.transceive(&[0xE0, 0x80], true, 10)
            && ats.len() >= 2
        {
            let hex: Vec<String> = ats.iter().take(10).map(|b| format!("{b:02X}")).collect();
            return format!("ATS {}", hex.join(""));
        }
        String::new()
    }
}

impl NfcReader for HwSt25r3916 {
    fn info(&self) -> String {
        format!("ST25R3916 (0x{:02X})", self.ic_id)
    }

    fn poll_tag(&mut self) -> io::Result<Option<NfcTagRead>> {
        // Enable RF field for ISO14443A 106 kbps poll.
        self.write_reg(MODE, 0x08)?; // Initiator ISO14443A
        self.write_reg(BIT_RATE, 0x00)?; // 106 kbps
        self.write_reg(ISO14443A_NFC, 0x00)?;
        self.write_reg(RX_CONF1, 0x08)?;
        self.write_reg(RX_CONF2, 0x2D)?;
        self.write_reg(OP_CTRL, 0xC8)?; // en + rx_en + tx_en
        thread::sleep(Duration::from_millis(6));

        // Send WUPA (7-bit short frame).
        self.cmd(CMD_CLEAR_FIFO)?;
        self.cmd(CMD_TX_WUPA)?;
        thread::sleep(Duration::from_millis(6));
        let atqa = self.read_fifo()?;
        if atqa.len() < 2 {
            self.field_off();
            return Ok(None);
        }

        // CL1 Anticollision (0x93, 0x20)
        self.write_reg(ISO14443A_NFC, 0x01)?; // no_rx_par / anticollision
        let cl1 = self.transceive(&[0x93, 0x20], false, 6)?;
        self.write_reg(ISO14443A_NFC, 0x00)?;
        if cl1.len() < 5 {
            self.field_off();
            return Ok(None);
        }

        // CL1 Select
        let mut sel1 = [0u8; 7];
        sel1[0] = 0x93;
        sel1[1] = 0x70;
        sel1[2..7].copy_from_slice(&cl1[0..5]);
        let sak1 = self.transceive(&sel1, true, 6)?;
        if sak1.is_empty() {
            self.field_off();
            return Ok(None);
        }

        let mut uid_bytes = Vec::with_capacity(7);
        let mut final_sak = sak1[0];

        if cl1[0] == 0x88 && (sak1[0] & 0x04) != 0 {
            // 7-byte UID: Cascade Level 2
            uid_bytes.extend_from_slice(&cl1[1..4]);
            let cl2 = self.transceive(&[0x95, 0x20], false, 6)?;
            if cl2.len() >= 5 {
                let mut sel2 = [0u8; 7];
                sel2[0] = 0x95;
                sel2[1] = 0x70;
                sel2[2..7].copy_from_slice(&cl2[0..5]);
                if let Ok(sak2) = self.transceive(&sel2, true, 6)
                    && !sak2.is_empty()
                {
                    final_sak = sak2[0];
                }
                uid_bytes.extend_from_slice(&cl2[0..4]);
            }
        } else {
            uid_bytes.extend_from_slice(&cl1[0..4]);
        }

        let mut tag_type = classify_iso14443a(atqa[0], atqa[1], final_sak, uid_bytes.len()).to_string();
        let ndef_text = if final_sak == 0x00 {
            if let Some(exact) = self.read_type2_version() {
                tag_type = exact.to_string();
            }
            self.read_type2_ndef()
        } else if (final_sak & 0x20) != 0 {
            self.read_iso4_ats()
        } else {
            String::new()
        };

        self.field_off();

        let uid_hex = uid_bytes
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(":");

        Ok(Some(NfcTagRead {
            uid_hex,
            tag_type,
            atqa: format!("{:02X}{:02X}", atqa[0], atqa[1]),
            sak: format!("{final_sak:02X}"),
            ndef_text,
        }))
    }

    fn field_off(&mut self) {
        let _ = self.write_reg(OP_CTRL, 0x00);
    }
}

impl Drop for HwSt25r3916 {
    fn drop(&mut self) {
        self.field_off();
    }
}

fn classify_iso14443a(atqa0: u8, atqa1: u8, sak: u8, uid_len: usize) -> &'static str {
    match sak {
        0x00 => {
            if uid_len == 7 {
                "NTAG / Ultralight"
            } else {
                "ISO14443A Type 2"
            }
        }
        0x08 => "MIFARE Classic 1K",
        0x18 => "MIFARE Classic 4K",
        0x09 => "MIFARE Mini",
        0x20 => {
            if atqa0 == 0x44 && atqa1 == 0x03 {
                "MIFARE DESFire"
            } else {
                "ISO14443-4 SmartCard"
            }
        }
        _ => "ISO14443A Tag",
    }
}

/// Extract the first NDEF URI (`U`) or Text (`T`) record from Type 2 TLV bytes.
pub fn parse_ndef_tlv(mem: &[u8]) -> String {
    let mut i = 0;
    while i + 2 < mem.len() {
        match mem[i] {
            0x00 => i += 1, // NULL TLV
            0xFE => break,  // Terminator TLV
            0x03 => {
                // NDEF Message TLV
                let len = mem[i + 1] as usize;
                let start = i + 2;
                let end = (start + len).min(mem.len());
                if end <= start + 3 {
                    break;
                }
                let msg = &mem[start..end];
                let flags = msg[0];
                let sr = (flags & 0x10) != 0;
                let il = (flags & 0x08) != 0;
                let type_len = msg[1] as usize;
                let (payload_len, mut pos) = if sr {
                    (msg[2] as usize, 3usize)
                } else if msg.len() >= 6 {
                    (
                        u32::from_be_bytes([msg[2], msg[3], msg[4], msg[5]]) as usize,
                        6usize,
                    )
                } else {
                    break;
                };
                if il {
                    if pos >= msg.len() {
                        break;
                    }
                    let id_len = msg[pos] as usize;
                    pos += 1 + type_len + id_len;
                } else {
                    pos += type_len;
                }
                let rec_type = msg.get(pos.saturating_sub(type_len)..pos).unwrap_or(&[]);
                let payload = msg.get(pos..(pos + payload_len).min(msg.len())).unwrap_or(&[]);
                if rec_type == b"U" && !payload.is_empty() {
                    let prefix = match payload[0] {
                        0x01 => "http://www.",
                        0x02 => "https://www.",
                        0x03 => "http://",
                        0x04 => "https://",
                        0x05 => "tel:",
                        0x06 => "mailto:",
                        _ => "",
                    };
                    let rest = String::from_utf8_lossy(&payload[1..]);
                    return format!("{prefix}{rest}");
                }
                if rec_type == b"T" && !payload.is_empty() {
                    let lang_len = (payload[0] & 0x3F) as usize;
                    if 1 + lang_len < payload.len() {
                        return String::from_utf8_lossy(&payload[1 + lang_len..]).to_string();
                    }
                }
                break;
            }
            _ => {
                let len = mem[i + 1] as usize;
                i += 2 + len;
            }
        }
    }
    String::new()
}

pub struct MockNfc {
    tick: u32,
}

impl MockNfc {
    pub fn new() -> Self {
        Self { tick: 0 }
    }
}

impl NfcReader for MockNfc {
    fn info(&self) -> String {
        "DemoSim ST25R3916".into()
    }

    fn poll_tag(&mut self) -> io::Result<Option<NfcTagRead>> {
        self.tick = self.tick.wrapping_add(1);
        thread::sleep(Duration::from_millis(80));
        if self.tick % 4 == 2 {
            Ok(Some(NfcTagRead {
                uid_hex: "04:A2:3F:88:1C:44:80".into(),
                tag_type: "NTAG215 (504 B)".into(),
                atqa: "4400".into(),
                sak: "00".into(),
                ndef_text: "https://cardputer.cc".into(),
            }))
        } else {
            Ok(None)
        }
    }

    fn field_off(&mut self) {}
}
