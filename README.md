# RfNfcSeek

Native **Gh0st OS SDK v1** Sub-GHz (CC1101) Monitor & **Full NFC Suite** (ST25R3916) for the **M5Stack Cardputer Zero RF+NFC Cap**.

## Features

### Sub-GHz Monitor (CC1101 — `/dev/spidev0.1`)
- Fast 64-bin RSSI spectrum sweep across **433 ISM**, **868 EU**, **315 ISM**, **915 US**, and **PMR446**
- OOK/FSK burst capture with pure-Rust **EV1527** remote & **Nexus Weather** sensor decoders
- On-device **Burst Inspector** digital pulse waveform viewer (`i`)
- Persistent location **Zones** (`~/.local/share/rfnfcseek/zones/*.tsv`) with waveform & pulse-timing logging for PC visualization

### Full NFC Suite (ST25R3916 — `/dev/spidev0.2`)
- **Deep Read & Dump**: ISO14443A 4/7/10-byte UID, ATQA, SAK, NXP `GET_VERSION` (NTAG213/215/216, Ultralight EV1), ISO14443-4 `RATS`/ATS, full Type 2 page dump, and NDEF URI/Text/MIME decoding
- **Write NDEF (`w` / `t`) & Erase (`d`)**: Write custom URLs or text records to NTAG/Ultralight tags with read-back verification, or cleanly format tags
- **Copy Tag (`c`)**: Safely copy all user pages (`4..user_end`) from any dumped Vault tag to a writable NTAG/Ultralight without touching lock/config bytes
- **Magic-Tag UID Clone (`u`)**: Clone UID + data onto Magic Gen1A (Chinese backdoor `0x40`/`0x43`) and Gen2 CUID / Magic NTAG cards with re-poll verification
- **Hardware Card Emulation (`e`)**: ST25R3916 Passive Target ISO14443A emulation (`PT_MEM_LOAD_A`) — emulates UID + ATQA + SAK and answers Type 2 `READ`/`GET_VERSION` directly from the Tag Vault
- **Hex & ASCII Dump Viewer (`x`)**: Scrollable page-by-page memory inspector right on the 320×170 screen
- **Tag Vault (`7` / `n`)**: Persistent vault (`~/.local/share/rfnfcseek/nfc_tags.tsv`) storing full hex dumps, labels, NDEF, and seen counts

### Battery-Saving Lifecycle
- Active-only hardware lifecycle automatically enables `/sys/class/leds/ext_5v_out/brightness` when focused and powers down the Cap 5V rail when paused or exited.

## Build & Install
```bash
cargo build --release --target aarch64-unknown-linux-musl
./build-deb.sh
sudo apt install -y ./rfnfcseek_0.3.0_arm64.deb
```
