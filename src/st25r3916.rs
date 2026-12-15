//! Full ST25R3916 13.56 MHz NFC Suite over `/dev/spidev0.2` (Cardputer Zero RF+NFC Cap)
//! + `MockNfc` backend for offline `--sim` testing.
//!
//! Supported operations:
//! - **Deep Read & Dump**: ISO14443A 4/7/10-byte UID, ATQA, SAK, NTAG/Ultralight
//!   `GET_VERSION`, full Type 2 memory dump, ISO14443-4 `RATS`/ATS, NDEF URI/Text/Wi-Fi decode.
//! - **Write NDEF / Erase**: Type 2 `WRITE` (0xA2) with read-back verify for custom URLs,
//!   text notes, or clean NDEF format/erase.
//! - **Copy Tag (Data)**: Safely copies all user pages (4..user_end) from a saved Vault dump
//!   onto a writable NTAG/Ultralight target without touching lock/config pages.
//! - **Magic-Tag UID Clone**: Supports Gen1A Chinese backdoor (7-bit 0x40 / 0x43 -> Block 0)
//!   and Gen2 CUID / Magic NTAG direct Page 0-2 + user data write, with re-poll verify.
//! - **Hardware Card Emulation**: ST25R3916 Passive Target ISO14443A mode (PT_MEM_LOAD_A)
//!   emulating UID + ATQA + SAK and answering Type 2 `READ`/`GET_VERSION` from Vault dumps.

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
const PASSIVE_TARGET: u8 = 0x08;
const RX_CONF1: u8 = 0x0B;
const RX_CONF2: u8 = 0x0C;
const FIFO_STATUS1: u8 = 0x1E;
const FIFO_STATUS2: u8 = 0x1F;
const PASSIVE_TARGET_STS: u8 = 0x21;
const NUM_TX_BYTES1: u8 = 0x22;
const NUM_TX_BYTES2: u8 = 0x23;
const PT_MOD: u8 = 0x29;
const AUX_DISPLAY: u8 = 0x31;
const IC_IDENTITY: u8 = 0x3F;

// SPI commands & Direct commands
const SPI_FIFO_LOAD: u8 = 0x80;
const SPI_FIFO_READ: u8 = 0x9F;
const SPI_PT_MEM_LOAD_A: u8 = 0xA0;

const CMD_SET_DEFAULT: u8 = 0xC1;
const CMD_STOP: u8 = 0xC2;
const CMD_TX_WITH_CRC: u8 = 0xC4;
const CMD_TX_NO_CRC: u8 = 0xC5;
const CMD_TX_WUPA: u8 = 0xC7;
const CMD_GOTO_SENSE: u8 = 0xCD;
const CMD_CLEAR_FIFO: u8 = 0xDB;

#[derive(Debug, Clone)]
pub struct NfcTagRead {
    pub uid_hex: String,
    pub tag_type: String,
    pub atqa: String,
    pub sak: String,
    pub ndef_text: String,
    /// Full raw memory dump (Type 2 pages 0..N, or ISO14443-4 ATS bytes).
    pub dump_bytes: Vec<u8>,
}

/// Request payload for an active NFC operation (Write, Copy, Magic Clone, Erase).
#[derive(Debug, Clone)]
pub enum NfcOpRequest {
    WriteUri(String),
    WriteText(String),
    EraseType2,
    CopyDump {
        source_uid: String,
        #[allow(dead_code)]
        source_type: String,
        dump_bytes: Vec<u8>,
    },
    CloneMagic {
        uid_hex: String,
        atqa: String,
        sak: String,
        dump_bytes: Vec<u8>,
    },
}

/// Target profile for ST25R3916 Passive Target Card Emulation.
#[derive(Debug, Clone)]
pub struct EmulateProfile {
    pub uid_hex: String,
    #[allow(dead_code)]
    pub tag_type: String,
    pub atqa: String,
    pub sak: String,
    pub ndef_text: String,
    pub dump_bytes: Vec<u8>,
}

#[derive(Debug, Clone, Default)]
pub struct EmulateStatus {
    pub field_detected: bool,
    pub reader_active: bool,
    pub reads_served: u32,
}

#[derive(Debug, Clone)]
pub struct NfcOpResult {
    pub ok: bool,
    pub message: String,
    pub tag: Option<NfcTagRead>,
}

pub trait NfcReader: Send {
    fn info(&self) -> String;
    fn poll_tag(&mut self) -> io::Result<Option<NfcTagRead>>;
    fn execute_op(&mut self, op: &NfcOpRequest) -> io::Result<Option<NfcOpResult>>;
    fn start_emulation(&mut self, profile: &EmulateProfile) -> io::Result<()>;
    fn step_emulation(&mut self, profile: &EmulateProfile) -> io::Result<EmulateStatus>;
    fn field_off(&mut self);
}

pub fn open_nfc_reader(demo: bool) -> io::Result<Box<dyn NfcReader>> {
    if demo {
        Ok(Box::new(MockNfc::new()))
    } else {
        Ok(Box::new(HwSt25r3916::open()?))
    }
}

struct SelectedTag {
    uid_bytes: Vec<u8>,
    atqa: [u8; 2],
    sak: u8,
}

pub struct HwSt25r3916 {
    spi: SpiDev,
    ic_id: u8,
    emu_reads: u32,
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

        let mut this = Self {
            spi,
            ic_id: 0,
            emu_reads: 0,
        };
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
        tx.push(SPI_FIFO_LOAD);
        tx.extend_from_slice(data);
        let mut rx = vec![0u8; tx.len()];
        self.spi.transfer(&tx, &mut rx)
    }

    fn write_pt_mem_a(&mut self, cfg: &[u8; 15]) -> io::Result<()> {
        let mut tx = [0u8; 16];
        tx[0] = SPI_PT_MEM_LOAD_A;
        tx[1..16].copy_from_slice(cfg);
        let mut rx = [0u8; 16];
        self.spi.transfer(&tx, &mut rx)
    }

    fn read_fifo(&mut self) -> io::Result<Vec<u8>> {
        let b1 = self.read_reg(FIFO_STATUS1)? as usize;
        let b2 = ((self.read_reg(FIFO_STATUS2)? & 0xC0) as usize) << 2;
        let len = (b1 | b2).min(128);
        if len == 0 {
            return Ok(Vec::new());
        }
        let mut tx = vec![0u8; len + 1];
        let mut rx = vec![0u8; len + 1];
        tx[0] = SPI_FIFO_READ;
        self.spi.transfer(&tx, &mut rx)?;
        Ok(rx[1..].to_vec())
    }

    fn transceive_bits(
        &mut self,
        payload: &[u8],
        nbits: u16,
        with_crc: bool,
        wait_ms: u64,
    ) -> io::Result<Vec<u8>> {
        self.cmd(CMD_STOP)?;
        self.cmd(CMD_CLEAR_FIFO)?;
        // ST25R3916 NUM_TX_BYTES1/2: upper 13 bits = full bytes, lower 3 bits = partial bits!
        // In other words, the 16-bit register holds `nbits` directly (bytes << 3 | rem_bits).
        self.write_reg(NUM_TX_BYTES1, ((nbits >> 8) & 0xFF) as u8)?;
        self.write_reg(NUM_TX_BYTES2, (nbits & 0xFF) as u8)?;
        self.write_fifo(payload)?;
        self.cmd(if with_crc {
            CMD_TX_WITH_CRC
        } else {
            CMD_TX_NO_CRC
        })?;
        thread::sleep(Duration::from_millis(wait_ms));
        self.read_fifo()
    }

    fn transceive(&mut self, payload: &[u8], with_crc: bool, wait_ms: u64) -> io::Result<Vec<u8>> {
        self.transceive_bits(payload, (payload.len() as u16) * 8, with_crc, wait_ms)
    }

    fn enable_initiator_field(&mut self) -> io::Result<()> {
        self.cmd(CMD_STOP)?;
        self.write_reg(MODE, 0x08)?; // Initiator ISO14443A
        self.write_reg(BIT_RATE, 0x00)?; // 106 kbps
        self.write_reg(ISO14443A_NFC, 0x00)?;
        self.write_reg(RX_CONF1, 0x08)?;
        self.write_reg(RX_CONF2, 0x2D)?;
        self.write_reg(OP_CTRL, 0xC8)?; // en + rx_en + tx_en
        thread::sleep(Duration::from_millis(6));
        Ok(())
    }

    /// Wake and select an ISO14443A tag (4, 7, or 10-byte UID), keeping field ON on success.
    fn select_iso14443a(&mut self) -> io::Result<Option<SelectedTag>> {
        self.enable_initiator_field()?;

        self.cmd(CMD_CLEAR_FIFO)?;
        self.cmd(CMD_TX_WUPA)?;
        thread::sleep(Duration::from_millis(6));
        let atqa = self.read_fifo()?;
        if atqa.len() < 2 {
            self.field_off();
            return Ok(None);
        }

        // Cascade Level 1 Anticollision (0x93, 0x20)
        self.write_reg(ISO14443A_NFC, 0x01)?;
        let cl1 = self.transceive(&[0x93, 0x20], false, 6)?;
        self.write_reg(ISO14443A_NFC, 0x00)?;
        if cl1.len() < 5 {
            self.field_off();
            return Ok(None);
        }

        let mut sel1 = [0u8; 7];
        sel1[0] = 0x93;
        sel1[1] = 0x70;
        sel1[2..7].copy_from_slice(&cl1[0..5]);
        let sak1 = self.transceive(&sel1, true, 6)?;
        if sak1.is_empty() {
            self.field_off();
            return Ok(None);
        }

        let mut uid_bytes = Vec::with_capacity(10);
        let mut final_sak = sak1[0];

        if cl1[0] == 0x88 && (sak1[0] & 0x04) != 0 {
            uid_bytes.extend_from_slice(&cl1[1..4]);
            let cl2 = self.transceive(&[0x95, 0x20], false, 6)?;
            if cl2.len() < 5 {
                self.field_off();
                return Ok(None);
            }
            let mut sel2 = [0u8; 7];
            sel2[0] = 0x95;
            sel2[1] = 0x70;
            sel2[2..7].copy_from_slice(&cl2[0..5]);
            let sak2 = self.transceive(&sel2, true, 6)?;
            if !sak2.is_empty() {
                final_sak = sak2[0];
            }
            if cl2[0] == 0x88 && (final_sak & 0x04) != 0 {
                // 10-byte UID: Cascade Level 3
                uid_bytes.extend_from_slice(&cl2[1..4]);
                let cl3 = self.transceive(&[0x97, 0x20], false, 6)?;
                if cl3.len() >= 5 {
                    let mut sel3 = [0u8; 7];
                    sel3[0] = 0x97;
                    sel3[1] = 0x70;
                    sel3[2..7].copy_from_slice(&cl3[0..5]);
                    if let Ok(sak3) = self.transceive(&sel3, true, 6)
                        && !sak3.is_empty()
                    {
                        final_sak = sak3[0];
                    }
                    uid_bytes.extend_from_slice(&cl3[0..4]);
                }
            } else {
                uid_bytes.extend_from_slice(&cl2[0..4]);
            }
        } else {
            uid_bytes.extend_from_slice(&cl1[0..4]);
        }

        Ok(Some(SelectedTag {
            uid_bytes,
            atqa: [atqa[0], atqa[1]],
            sak: final_sak,
        }))
    }

    fn read_type2_version(&mut self) -> Option<(&'static str, usize, usize)> {
        // Returns (name, total_pages, user_end_page_exclusive).
        let resp = self.transceive(&[0x60], true, 8).ok()?;
        if resp.len() < 7 || resp[1] != 0x04 {
            return None;
        }
        match (resp[2], resp[6]) {
            (0x04, 0x0F) => Some(("NTAG213 (144 B)", 45, 40)),
            (0x04, 0x11) => Some(("NTAG215 (504 B)", 135, 130)),
            (0x04, 0x13) => Some(("NTAG216 (888 B)", 231, 226)),
            (0x03, 0x0B) => Some(("Ultralight EV1 (48 B)", 20, 16)),
            (0x03, 0x0E) => Some(("Ultralight EV1 (128 B)", 41, 37)),
            _ => None,
        }
    }

    /// Dump Type 2 pages `0..max_pages` in 4-page (16-byte) chunks via READ (0x30).
    fn dump_type2_pages(&mut self, max_pages: usize) -> Vec<u8> {
        let mut dump = Vec::with_capacity(max_pages * 4);
        let mut page = 0usize;
        while page < max_pages && page <= 252 {
            match self.transceive(&[0x30, page as u8], true, 7) {
                Ok(resp) if resp.len() >= 16 => {
                    let take_pages = (max_pages - page).min(4);
                    dump.extend_from_slice(&resp[..take_pages * 4]);
                    page += 4;
                }
                _ => break,
            }
        }
        dump
    }

    fn write_type2_page(&mut self, page: u8, data: [u8; 4]) -> io::Result<bool> {
        let cmd = [0xA2, page, data[0], data[1], data[2], data[3]];
        let resp = self.transceive(&cmd, true, 12)?;
        // Type 2 ACK is 4-bit 0x0A; some ST25R FIFO reads return empty or [0x0A] when no-rx-par.
        if let Some(&b) = resp.first()
            && (b & 0x0F) != 0x0A
        {
            return Ok(false);
        }
        // Always read back the page to be 100% certain the write succeeded!
        let verify = self.transceive(&[0x30, page], true, 8)?;
        Ok(verify.len() >= 4 && verify[0..4] == data)
    }

    fn read_iso4_ats(&mut self) -> (String, Vec<u8>) {
        if let Ok(ats) = self.transceive(&[0xE0, 0x80], true, 10)
            && ats.len() >= 2
        {
            let hex: Vec<String> = ats.iter().take(12).map(|b| format!("{b:02X}")).collect();
            return (format!("ATS {}", hex.join("")), ats);
        }
        (String::new(), Vec::new())
    }

    fn read_current_tag_full(&mut self, sel: SelectedTag) -> NfcTagRead {
        let mut tag_type =
            classify_iso14443a(sel.atqa[0], sel.atqa[1], sel.sak, sel.uid_bytes.len()).to_string();
        let (ndef_text, dump_bytes) = if sel.sak == 0x00 {
            let max_pages = if let Some((exact, total, _)) = self.read_type2_version() {
                tag_type = exact.to_string();
                total
            } else {
                16
            };
            let dump = self.dump_type2_pages(max_pages);
            let ndef = if dump.len() > 16 {
                parse_ndef_tlv(&dump[16..])
            } else {
                String::new()
            };
            (ndef, dump)
        } else if (sel.sak & 0x20) != 0 {
            self.read_iso4_ats()
        } else {
            (String::new(), Vec::new())
        };

        NfcTagRead {
            uid_hex: format_uid_hex(&sel.uid_bytes),
            tag_type,
            atqa: format!("{:02X}{:02X}", sel.atqa[0], sel.atqa[1]),
            sak: format!("{:02X}", sel.sak),
            ndef_text,
            dump_bytes,
        }
    }

    fn write_ndef_payload(&mut self, tlv: &[u8]) -> io::Result<Option<NfcOpResult>> {
        let Some(sel) = self.select_iso14443a()? else {
            return Ok(None);
        };
        if sel.sak != 0x00 {
            self.field_off();
            return Ok(Some(NfcOpResult {
                ok: false,
                message: format!(
                    "Write needs NTAG/Ultralight (found SAK {:02X})",
                    sel.sak
                ),
                tag: None,
            }));
        }
        let (_, _, user_end) = self
            .read_type2_version()
            .unwrap_or(("Type 2", 16, 16));
        let capacity_bytes = user_end.saturating_sub(4) * 4;
        if tlv.len() > capacity_bytes {
            self.field_off();
            return Ok(Some(NfcOpResult {
                ok: false,
                message: format!(
                    "Payload {} B exceeds tag capacity ({} B)",
                    tlv.len(),
                    capacity_bytes
                ),
                tag: None,
            }));
        }

        let mut pages_written = 0usize;
        for (idx, chunk) in tlv.chunks(4).enumerate() {
            let page = (4 + idx) as u8;
            let mut buf = [0u8; 4];
            buf[..chunk.len()].copy_from_slice(chunk);
            if !self.write_type2_page(page, buf)? {
                self.field_off();
                return Ok(Some(NfcOpResult {
                    ok: false,
                    message: format!("Write failed/locked at page {page}"),
                    tag: None,
                }));
            }
            pages_written += 1;
        }

        let updated = self.read_current_tag_full(sel);
        self.field_off();
        Ok(Some(NfcOpResult {
            ok: true,
            message: format!("Wrote & verified {pages_written} pages ({} B)", pages_written * 4),
            tag: Some(updated),
        }))
    }

    fn copy_type2_dump(&mut self, dump: &[u8]) -> io::Result<Option<NfcOpResult>> {
        if dump.len() < 20 {
            return Ok(Some(NfcOpResult {
                ok: false,
                message: "Source tag has no Type 2 memory dump".into(),
                tag: None,
            }));
        }
        let Some(sel) = self.select_iso14443a()? else {
            return Ok(None);
        };
        if sel.sak != 0x00 {
            self.field_off();
            return Ok(Some(NfcOpResult {
                ok: false,
                message: format!(
                    "Copy target must be NTAG/Ultralight (SAK {:02X})",
                    sel.sak
                ),
                tag: None,
            }));
        }
        let (_, _, target_user_end) = self
            .read_type2_version()
            .unwrap_or(("Type 2", 16, 16));

        // Copy only safe user pages (4..min(source_user_end, target_user_end)), never lock/config bytes!
        let src_total_pages = dump.len() / 4;
        let src_user_end = type2_user_end_for_total_pages(src_total_pages);
        let end_page = src_user_end.min(target_user_end);
        let mut written = 0usize;

        for page in 4..end_page {
            let off = page * 4;
            let data = [dump[off], dump[off + 1], dump[off + 2], dump[off + 3]];
            if !self.write_type2_page(page as u8, data)? {
                self.field_off();
                return Ok(Some(NfcOpResult {
                    ok: false,
                    message: format!("Copy failed at page {page} (locked?)"),
                    tag: None,
                }));
            }
            written += 1;
        }

        let updated = self.read_current_tag_full(sel);
        self.field_off();
        Ok(Some(NfcOpResult {
            ok: true,
            message: format!("Copied {written} user pages & verified!"),
            tag: Some(updated),
        }))
    }

    /// Attempt Magic Gen1A (Chinese backdoor) or Magic Gen2 / NTAG UID + data clone.
    fn clone_magic_uid(
        &mut self,
        uid_hex: &str,
        atqa_hex: &str,
        sak_hex: &str,
        dump: &[u8],
    ) -> io::Result<Option<NfcOpResult>> {
        let Some(target_uid) = parse_uid_hex(uid_hex) else {
            return Ok(Some(NfcOpResult {
                ok: false,
                message: "Invalid source UID".into(),
                tag: None,
            }));
        };
        let Some(sel) = self.select_iso14443a()? else {
            return Ok(None);
        };

        let atqa = parse_hex_2(atqa_hex).unwrap_or([0x04, 0x00]);
        let sak = u8::from_str_radix(sak_hex.trim(), 16).unwrap_or(0x08);

        // Case A: 4-byte UID -> Try Magic Gen1A Chinese backdoor (7-bit 0x40, 8-bit 0x43) first!
        if target_uid.len() == 4 {
            let block0 = build_magic_block0(&target_uid, sak, atqa);
            // Send HLTA (0x50, 0x00)
            let _ = self.transceive(&[0x50, 0x00], true, 4);
            // Send 7-bit magic unlock 0x40 (no CRC, no parity)
            let _ = self.write_reg(ISO14443A_NFC, 0x01);
            let ack1 = self.transceive_bits(&[0x40], 7, false, 6)?;
            let gen1a_unlocked = ack1.first().is_some_and(|&b| (b & 0x0F) == 0x0A);
            let mut gen1a_ok = false;
            if gen1a_unlocked {
                let ack2 = self.transceive_bits(&[0x43], 8, false, 6)?;
                let _ = self.write_reg(ISO14443A_NFC, 0x00);
                if ack2.first().is_some_and(|&b| (b & 0x0F) == 0x0A) {
                    let w1 = self.transceive(&[0xA0, 0x00], true, 6)?;
                    if w1.first().is_none_or(|&b| (b & 0x0F) == 0x0A) {
                        let _ = self.transceive(&block0, true, 12)?;
                        gen1a_ok = true;
                    }
                }
            } else {
                let _ = self.write_reg(ISO14443A_NFC, 0x00);
            }

            // Fallback: Magic Gen2 / CUID direct block 0 write (Type 2 0xA2 or compat 0xA0)
            if !gen1a_ok {
                let _ = self.write_type2_page(0, [block0[0], block0[1], block0[2], block0[3]]);
            }

            // Re-poll target to verify if UID actually changed!
            self.field_off();
            thread::sleep(Duration::from_millis(15));
            if let Some(after) = self.select_iso14443a()? {
                let verified = self.read_current_tag_full(after);
                self.field_off();
                if verified.uid_hex.eq_ignore_ascii_case(uid_hex) {
                    return Ok(Some(NfcOpResult {
                        ok: true,
                        message: format!("Magic UID cloned & verified ({uid_hex})!"),
                        tag: Some(verified),
                    }));
                }
            }
            self.field_off();
            return Ok(Some(NfcOpResult {
                ok: false,
                message: "Target UID is read-only (need Gen1A/Gen2 Magic tag)".into(),
                tag: None,
            }));
        }

        // Case B: 7-byte UID -> Magic NTAG direct Page 0, 1, 2 write + user data copy!
        if target_uid.len() == 7 && sel.sak == 0x00 {
            let bcc0 = 0x88 ^ target_uid[0] ^ target_uid[1] ^ target_uid[2];
            let bcc1 = target_uid[3] ^ target_uid[4] ^ target_uid[5] ^ target_uid[6];
            let p0 = [target_uid[0], target_uid[1], target_uid[2], bcc0];
            let p1 = [target_uid[3], target_uid[4], target_uid[5], target_uid[6]];
            let p2 = [bcc1, 0x48, 0x00, 0x00];

            let ok0 = self.write_type2_page(0, p0)?;
            let ok1 = ok0 && self.write_type2_page(1, p1)?;
            let ok2 = ok1 && self.write_type2_page(2, p2)?;
            if !ok2 {
                self.field_off();
                return Ok(Some(NfcOpResult {
                    ok: false,
                    message: "UID locked (standard NTAG) — use Copy for data".into(),
                    tag: None,
                }));
            }

            // Also copy user pages if we have a dump!
            if dump.len() >= 20 {
                let (_, _, target_user_end) =
                    self.read_type2_version().unwrap_or(("Type 2", 16, 16));
                let src_user_end = type2_user_end_for_total_pages(dump.len() / 4);
                for page in 4..src_user_end.min(target_user_end) {
                    let off = page * 4;
                    let _ = self.write_type2_page(
                        page as u8,
                        [dump[off], dump[off + 1], dump[off + 2], dump[off + 3]],
                    );
                }
            }

            self.field_off();
            thread::sleep(Duration::from_millis(15));
            if let Some(after) = self.select_iso14443a()? {
                let verified = self.read_current_tag_full(after);
                self.field_off();
                if verified.uid_hex.eq_ignore_ascii_case(uid_hex) {
                    return Ok(Some(NfcOpResult {
                        ok: true,
                        message: "Magic NTAG UID + data cloned!".into(),
                        tag: Some(verified),
                    }));
                }
            }
            self.field_off();
            return Ok(Some(NfcOpResult {
                ok: false,
                message: "Magic NTAG verify mismatch".into(),
                tag: None,
            }));
        }

        self.field_off();
        Ok(Some(NfcOpResult {
            ok: false,
            message: format!("Unsupported UID/tag combination ({} B)", target_uid.len()),
            tag: None,
        }))
    }
}

impl NfcReader for HwSt25r3916 {
    fn info(&self) -> String {
        format!("ST25R3916 (0x{:02X})", self.ic_id)
    }

    fn poll_tag(&mut self) -> io::Result<Option<NfcTagRead>> {
        let Some(sel) = self.select_iso14443a()? else {
            return Ok(None);
        };
        let tag = self.read_current_tag_full(sel);
        self.field_off();
        Ok(Some(tag))
    }

    fn execute_op(&mut self, op: &NfcOpRequest) -> io::Result<Option<NfcOpResult>> {
        match op {
            NfcOpRequest::WriteUri(uri) => {
                let tlv = encode_ndef_uri(uri);
                self.write_ndef_payload(&tlv)
            }
            NfcOpRequest::WriteText(text) => {
                let tlv = encode_ndef_text(text);
                self.write_ndef_payload(&tlv)
            }
            NfcOpRequest::EraseType2 => {
                // Clean empty NDEF TLV + zeroed 48 bytes (12 user pages)
                let mut blank = vec![0u8; 48];
                blank[0] = 0x03;
                blank[1] = 0x00;
                blank[2] = 0xFE;
                self.write_ndef_payload(&blank)
            }
            NfcOpRequest::CopyDump { dump_bytes, .. } => self.copy_type2_dump(dump_bytes),
            NfcOpRequest::CloneMagic {
                uid_hex,
                atqa,
                sak,
                dump_bytes,
            } => self.clone_magic_uid(uid_hex, atqa, sak, dump_bytes),
        }
    }

    fn start_emulation(&mut self, profile: &EmulateProfile) -> io::Result<()> {
        let uid = parse_uid_hex(&profile.uid_hex).unwrap_or_else(|| vec![0x04, 0x11, 0x22, 0x33]);
        let atqa = parse_hex_2(&profile.atqa).unwrap_or(if uid.len() == 7 {
            [0x44, 0x00]
        } else {
            [0x04, 0x00]
        });
        let sak = u8::from_str_radix(profile.sak.trim(), 16).unwrap_or(0x00);

        let (pt_mem, nfc_id_bits) = build_pt_mem_a(&uid, atqa, sak);
        self.emu_reads = 0;

        self.cmd(CMD_SET_DEFAULT)?;
        thread::sleep(Duration::from_millis(4));
        self.write_pt_mem_a(&pt_mem)?;
        self.write_reg(MODE, 0x88)?; // Passive Target ISO14443A 106 kbps
        self.write_reg(BIT_RATE, 0x00)?;
        self.write_reg(ISO14443A_NFC, nfc_id_bits)?;
        self.write_reg(PASSIVE_TARGET, 0x00)?; // Hardware auto anticollision ON
        self.write_reg(PT_MOD, 0x60)?; // Standard passive load modulation depth
        self.write_reg(OP_CTRL, 0xC3)?; // en + rx_en + external field detector ON (tx_en OFF!)
        self.cmd(CMD_CLEAR_FIFO)?;
        self.cmd(CMD_GOTO_SENSE)?;
        Ok(())
    }

    fn step_emulation(&mut self, profile: &EmulateProfile) -> io::Result<EmulateStatus> {
        let aux = self.read_reg(AUX_DISPLAY)?;
        let field_detected = (aux & 0x08) != 0;
        let pts = self.read_reg(PASSIVE_TARGET_STS)? & 0x0F;
        let reader_active = pts == 0x05 || pts == 0x0D;

        // If external reader has selected us and sent a Type 2 command, serve it from our Vault dump!
        if reader_active {
            let rx = self.read_fifo()?;
            if !rx.is_empty() {
                match rx[0] {
                    0x30 if rx.len() >= 2 => {
                        // Type 2 READ(page): return 16 bytes (4 pages)
                        let page = rx[1] as usize;
                        let mut resp = [0u8; 16];
                        if !profile.dump_bytes.is_empty() {
                            let start = page * 4;
                            for (i, slot) in resp.iter_mut().enumerate() {
                                *slot = profile.dump_bytes.get(start + i).copied().unwrap_or(0);
                            }
                        } else if page == 3 {
                            // Synthesize minimal NDEF Capability Container (NTAG213)
                            resp[0..4].copy_from_slice(&[0xE1, 0x10, 0x12, 0x00]);
                            if !profile.ndef_text.is_empty() {
                                let tlv = encode_ndef_auto(&profile.ndef_text);
                                let copy_n = tlv.len().min(12);
                                resp[4..4 + copy_n].copy_from_slice(&tlv[..copy_n]);
                            }
                        } else if page >= 4 && !profile.ndef_text.is_empty() {
                            let tlv = encode_ndef_auto(&profile.ndef_text);
                            let off = (page - 4) * 4;
                            for (i, slot) in resp.iter_mut().enumerate() {
                                *slot = tlv.get(off + i).copied().unwrap_or(0);
                            }
                        }
                        let _ = self.transceive(&resp, true, 2);
                        self.emu_reads = self.emu_reads.saturating_add(1);
                    }
                    0x60 => {
                        // GET_VERSION response (NTAG215)
                        let ver = [0x00, 0x04, 0x04, 0x02, 0x01, 0x00, 0x11, 0x03];
                        let _ = self.transceive(&ver, true, 2);
                        self.emu_reads = self.emu_reads.saturating_add(1);
                    }
                    0x50 => {
                        // HLTA -> return cleanly to SENSE for next tap
                        let _ = self.cmd(CMD_GOTO_SENSE);
                    }
                    _ => {}
                }
            }
        } else if !field_detected && pts == 0x01 {
            // Re-arm SENSE if chip fell back to IDLE
            let _ = self.cmd(CMD_GOTO_SENSE);
        }

        Ok(EmulateStatus {
            field_detected,
            reader_active,
            reads_served: self.emu_reads,
        })
    }

    fn field_off(&mut self) {
        let _ = self.cmd(CMD_STOP);
        let _ = self.write_reg(OP_CTRL, 0x00);
    }
}

impl Drop for HwSt25r3916 {
    fn drop(&mut self) {
        self.field_off();
    }
}

fn type2_user_end_for_total_pages(total_pages: usize) -> usize {
    match total_pages {
        45 => 40,   // NTAG213
        135 => 130, // NTAG215
        231 => 226, // NTAG216
        41 => 37,   // Ultralight EV1 128B
        20 => 16,   // Ultralight EV1 48B
        n => n.saturating_sub(4).max(4).min(n),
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

pub fn format_uid_hex(uid: &[u8]) -> String {
    uid.iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(":")
}

pub fn parse_uid_hex(s: &str) -> Option<Vec<u8>> {
    let clean: String = s
        .chars()
        .filter(|c| c.is_ascii_hexdigit())
        .collect();
    if clean.len() < 8 || clean.len() % 2 != 0 {
        return None;
    }
    let mut out = Vec::with_capacity(clean.len() / 2);
    for i in (0..clean.len()).step_by(2) {
        out.push(u8::from_str_radix(&clean[i..i + 2], 16).ok()?);
    }
    Some(out)
}

fn parse_hex_2(s: &str) -> Option<[u8; 2]> {
    let clean: String = s.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    if clean.len() < 4 {
        return None;
    }
    Some([
        u8::from_str_radix(&clean[0..2], 16).ok()?,
        u8::from_str_radix(&clean[2..4], 16).ok()?,
    ])
}

/// Build the 15-byte ST25R3916 PT_MEM_LOAD_A buffer + `ISO14443A_NFC` UID-length bits.
pub fn build_pt_mem_a(uid: &[u8], atqa: [u8; 2], sak: u8) -> ([u8; 15], u8) {
    let mut mem = [0u8; 15];
    let n = uid.len().min(10);
    mem[..n].copy_from_slice(&uid[..n]);
    mem[10] = atqa[0];
    mem[11] = atqa[1];
    let nfc_id_bits = match uid.len() {
        10 => {
            mem[12] = 0x04;
            mem[13] = 0x04;
            mem[14] = sak;
            0x80
        }
        7 => {
            mem[12] = 0x04;
            mem[13] = sak;
            mem[14] = 0x00;
            0x40
        }
        _ => {
            mem[12] = sak;
            mem[13] = 0x00;
            mem[14] = 0x00;
            0x00
        }
    };
    (mem, nfc_id_bits)
}

/// Build a valid MIFARE Classic 16-byte Block 0 (UID + BCC + SAK + ATQA + manufacturer bytes).
pub fn build_magic_block0(uid4: &[u8], sak: u8, atqa: [u8; 2]) -> [u8; 16] {
    let u0 = uid4.first().copied().unwrap_or(0x01);
    let u1 = uid4.get(1).copied().unwrap_or(0x02);
    let u2 = uid4.get(2).copied().unwrap_or(0x03);
    let u3 = uid4.get(3).copied().unwrap_or(0x04);
    let bcc = u0 ^ u1 ^ u2 ^ u3;
    [
        u0, u1, u2, u3, bcc, sak, atqa[0], atqa[1], 0x08, 0x04, 0x00, 0x01, 0x77, 0xA2, 0x55, 0x1D,
    ]
}

/// Encode a URL or URI as a 4-byte-aligned NFC Forum Type 2 NDEF TLV ready for page 4+.
pub fn encode_ndef_uri(uri: &str) -> Vec<u8> {
    let trimmed = uri.trim();
    let (prefix_code, rest) = if let Some(r) = trimmed.strip_prefix("http://www.") {
        (0x01u8, r)
    } else if let Some(r) = trimmed.strip_prefix("https://www.") {
        (0x02u8, r)
    } else if let Some(r) = trimmed.strip_prefix("http://") {
        (0x03u8, r)
    } else if let Some(r) = trimmed.strip_prefix("https://") {
        (0x04u8, r)
    } else if let Some(r) = trimmed.strip_prefix("tel:") {
        (0x05u8, r)
    } else if let Some(r) = trimmed.strip_prefix("mailto:") {
        (0x06u8, r)
    } else {
        (0x00u8, trimmed)
    };

    let mut payload = Vec::with_capacity(1 + rest.len());
    payload.push(prefix_code);
    payload.extend_from_slice(rest.as_bytes());
    wrap_ndef_record(b"U", &payload)
}

/// Encode plain UTF-8 text (`en`) as a 4-byte-aligned NFC Forum Type 2 NDEF TLV.
pub fn encode_ndef_text(text: &str) -> Vec<u8> {
    let mut payload = Vec::with_capacity(3 + text.len());
    payload.push(0x02); // UTF-8, lang len = 2
    payload.extend_from_slice(b"en");
    payload.extend_from_slice(text.as_bytes());
    wrap_ndef_record(b"T", &payload)
}

pub fn encode_ndef_auto(val: &str) -> Vec<u8> {
    let t = val.trim();
    if t.starts_with("http://")
        || t.starts_with("https://")
        || t.starts_with("tel:")
        || t.starts_with("mailto:")
    {
        encode_ndef_uri(t)
    } else {
        encode_ndef_text(t)
    }
}

fn wrap_ndef_record(rec_type: &[u8], payload: &[u8]) -> Vec<u8> {
    let mut rec = Vec::with_capacity(payload.len() + 8);
    if payload.len() <= 255 {
        // MB=1, ME=1, SR=1, TNF=0x01 (Well-Known) -> 0xD1
        rec.push(0xD1);
        rec.push(rec_type.len() as u8);
        rec.push(payload.len() as u8);
    } else {
        // MB=1, ME=1, SR=0, TNF=0x01 -> 0xC1
        rec.push(0xC1);
        rec.push(rec_type.len() as u8);
        rec.extend_from_slice(&(payload.len() as u32).to_be_bytes());
    }
    rec.extend_from_slice(rec_type);
    rec.extend_from_slice(payload);

    let mut tlv = Vec::with_capacity(rec.len() + 8);
    tlv.push(0x03); // NDEF Message TLV
    if rec.len() < 0xFF {
        tlv.push(rec.len() as u8);
    } else {
        tlv.push(0xFF);
        tlv.extend_from_slice(&(rec.len() as u16).to_be_bytes());
    }
    tlv.extend_from_slice(&rec);
    tlv.push(0xFE); // Terminator TLV
    while tlv.len() % 4 != 0 {
        tlv.push(0x00);
    }
    tlv
}

/// Extract the first NDEF URI (`U`), Text (`T`), or MIME summary from Type 2 TLV bytes.
pub fn parse_ndef_tlv(mem: &[u8]) -> String {
    let mut i = 0;
    while i + 2 < mem.len() {
        match mem[i] {
            0x00 => i += 1, // NULL TLV
            0xFE => break,  // Terminator TLV
            0x03 => {
                // NDEF Message TLV (supports both 1-byte and 3-byte 0xFF lengths)
                let (len, start) = if mem[i + 1] == 0xFF && i + 4 <= mem.len() {
                    (u16::from_be_bytes([mem[i + 2], mem[i + 3]]) as usize, i + 4)
                } else {
                    (mem[i + 1] as usize, i + 2)
                };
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
                let type_start = if il {
                    if pos >= msg.len() {
                        break;
                    }
                    let id_len = msg[pos] as usize;
                    let ts = pos + 1;
                    pos = ts + type_len + id_len;
                    ts
                } else {
                    let ts = pos;
                    pos = ts + type_len;
                    ts
                };
                let rec_type = msg.get(type_start..(type_start + type_len).min(msg.len())).unwrap_or(&[]);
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
                if !rec_type.is_empty() {
                    let mime = String::from_utf8_lossy(rec_type);
                    return format!("MIME:{mime} ({} B)", payload.len());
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
    emu_reads: u32,
}

impl MockNfc {
    pub fn new() -> Self {
        Self {
            tick: 0,
            emu_reads: 0,
        }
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
            let mut dump = vec![
                0x04, 0xA2, 0x3F, 0x11, // Page 0
                0x88, 0x1C, 0x44, 0x80, // Page 1
                0x50, 0x48, 0x00, 0x00, // Page 2
                0xE1, 0x10, 0x3E, 0x00, // Page 3 CC (NTAG215)
            ];
            dump.extend_from_slice(&encode_ndef_uri("https://cardputer.cc"));
            while dump.len() < 64 {
                dump.push(0x00);
            }
            Ok(Some(NfcTagRead {
                uid_hex: "04:A2:3F:88:1C:44:80".into(),
                tag_type: "NTAG215 (504 B)".into(),
                atqa: "4400".into(),
                sak: "00".into(),
                ndef_text: "https://cardputer.cc".into(),
                dump_bytes: dump,
            }))
        } else {
            Ok(None)
        }
    }

    fn execute_op(&mut self, op: &NfcOpRequest) -> io::Result<Option<NfcOpResult>> {
        thread::sleep(Duration::from_millis(120));
        match op {
            NfcOpRequest::WriteUri(u) => {
                let mut dump = vec![0x04, 0xA2, 0x3F, 0x11, 0x88, 0x1C, 0x44, 0x80, 0x50, 0x48, 0, 0, 0xE1, 0x10, 0x3E, 0];
                dump.extend_from_slice(&encode_ndef_uri(u));
                Ok(Some(NfcOpResult {
                    ok: true,
                    message: format!("Sim wrote URI ({u})"),
                    tag: Some(NfcTagRead {
                        uid_hex: "04:A2:3F:88:1C:44:80".into(),
                        tag_type: "NTAG215 (504 B)".into(),
                        atqa: "4400".into(),
                        sak: "00".into(),
                        ndef_text: u.clone(),
                        dump_bytes: dump,
                    }),
                }))
            }
            NfcOpRequest::WriteText(t) => {
                let mut dump = vec![0x04, 0xA2, 0x3F, 0x11, 0x88, 0x1C, 0x44, 0x80, 0x50, 0x48, 0, 0, 0xE1, 0x10, 0x3E, 0];
                dump.extend_from_slice(&encode_ndef_text(t));
                Ok(Some(NfcOpResult {
                    ok: true,
                    message: format!("Sim wrote text ({t})"),
                    tag: Some(NfcTagRead {
                        uid_hex: "04:A2:3F:88:1C:44:80".into(),
                        tag_type: "NTAG215 (504 B)".into(),
                        atqa: "4400".into(),
                        sak: "00".into(),
                        ndef_text: t.clone(),
                        dump_bytes: dump,
                    }),
                }))
            }
            NfcOpRequest::EraseType2 => Ok(Some(NfcOpResult {
                ok: true,
                message: "Sim erased & formatted NDEF".into(),
                tag: None,
            })),
            NfcOpRequest::CopyDump { source_uid, dump_bytes, .. } => Ok(Some(NfcOpResult {
                ok: true,
                message: format!("Sim copied {} B from {source_uid}", dump_bytes.len()),
                tag: None,
            })),
            NfcOpRequest::CloneMagic { uid_hex, .. } => Ok(Some(NfcOpResult {
                ok: true,
                message: format!("Sim Magic cloned UID {uid_hex}"),
                tag: None,
            })),
        }
    }

    fn start_emulation(&mut self, _profile: &EmulateProfile) -> io::Result<()> {
        self.emu_reads = 0;
        Ok(())
    }

    fn step_emulation(&mut self, _profile: &EmulateProfile) -> io::Result<EmulateStatus> {
        self.tick = self.tick.wrapping_add(1);
        let active = self.tick % 6 == 0;
        if active {
            self.emu_reads = self.emu_reads.saturating_add(1);
        }
        Ok(EmulateStatus {
            field_detected: self.tick % 3 != 0,
            reader_active: active,
            reads_served: self.emu_reads,
        })
    }

    fn field_off(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ndef_uri_and_text_roundtrip() {
        let uri_tlv = encode_ndef_uri("https://github.com/Styt0/rfnfcseek");
        assert_eq!(uri_tlv.len() % 4, 0);
        assert_eq!(parse_ndef_tlv(&uri_tlv), "https://github.com/Styt0/rfnfcseek");

        let txt_tlv = encode_ndef_text("Cardputer Zero NFC!");
        assert_eq!(txt_tlv.len() % 4, 0);
        assert_eq!(parse_ndef_tlv(&txt_tlv), "Cardputer Zero NFC!");
    }

    #[test]
    fn pt_mem_and_magic_block0_are_valid() {
        let uid7 = parse_uid_hex("04:A2:3F:88:1C:44:80").unwrap();
        let (pt, bits) = build_pt_mem_a(&uid7, [0x44, 0x00], 0x00);
        assert_eq!(bits, 0x40);
        assert_eq!(&pt[0..7], &uid7[..]);
        assert_eq!(&pt[10..12], &[0x44, 0x00]);
        assert_eq!(pt[12], 0x04); // CL1 cascade
        assert_eq!(pt[13], 0x00); // CL2 final SAK

        let uid4 = parse_uid_hex("DE:AD:BE:EF").unwrap();
        let blk0 = build_magic_block0(&uid4, 0x08, [0x04, 0x00]);
        assert_eq!(blk0[4], 0xDE ^ 0xAD ^ 0xBE ^ 0xEF);
        assert_eq!(blk0[5], 0x08);
    }
}
