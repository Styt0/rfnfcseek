# CapSeek

**Ultra-low-power Sub-GHz (CC1101) & NFC (ST25R3916) monitor for the M5Stack Cardputer Zero Cap (Gh0st OS & stock firmware).**

Built in pure Rust on Gh0st OS SDK v1 (`gh0st-app`) using direct Linux `spidev` ioctls (no external dependencies, no root required).

## Features

- **Sub-GHz Monitor (CC1101 on `/dev/spidev0.1`):**
  - Fast 64-bin RSSI sweeps across **433 ISM**, **868 ISM**, **PMR446**, **315 ISM**, and **915 ISM**.
  - **OOK/ASK** & **2-FSK** raw burst capture with pulse-transition analysis and protocol hints (`OOK-24b/EV1527`, `Weather/OOK`, `868 FSK/Sensor`, etc.).
  - Persistent location **Zones** (`~/.local/share/capseek/zones/*.tsv`) with per-band signal logs and skip support.
- **NFC Inspector (ST25R3916 on `/dev/spidev0.2`):**
  - ISO14443A 4-byte & 7-byte UID reading, ATQA/SAK tag classification (`NTAG / Ultralight`, `MIFARE Classic`, `DESFire`, `ISO14443-4`).
  - Automatic Type-2 **NDEF URI & Text** decoding.
  - Persistent **NFC Tag Vault** (`~/.local/share/capseek/nfc_tags.tsv`) with custom labels.
- **Ultra-Low-Power Active-Only Lifecycle:**
  - Automatically puts CC1101 into `SPWD` power-down (<1 µA) and turns off the ST25R3916 RF field whenever paused or in background.

> **NFC note:** On Cardputer Zero, `/dev/spidev0.2` is exposed when the `spi0-spidev2-gpio22-overlay` overlay is loaded (e.g. `sudo dtoverlay spi0-spidev2-gpio22-overlay` or in `/boot/firmware/config.txt`). CC1101 on `/dev/spidev0.1` works out of the box.

## Controls

| Key | Action |
|---|---|
| `5` | Switch between **Sub-GHz** and **NFC** |
| `6` | Toggle Monitor / NFC Polling |
| `7` | Open Sub-GHz Signal Log / NFC Tag Vault |
| `Left` / `Right` (`Z`/`C`) | Step Sub-GHz frequency (Hold mode) |
| `Up` / `Down` (`F`/`X`) | Adjust burst threshold (+dB) |
| `b` | Cycle ISM band (`433`, `868`, `PMR446`, `315`, `915`) |
| `l` / `n` / `o` | Open Signal Log / NFC Vault / Zones |
| `8` | Menu (Band, Modulation, Cap SPI / Demo Sim, Keep awake) |

## License

MIT — see [LICENSE](LICENSE).
