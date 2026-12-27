# NOTICE

GALENA SDR is an open firmware for the Malahit DSP1 receiver (STM32H743).

It is a fork of **Cooee.SDR** by **VK3TR** (open-source firmware for the Malahit DSP1),
released under the **GNU General Public License v3** (see `LICENSE`). The author notices
of the original project are kept in the source files. The last commit of the original
project in this history is tagged `upstream-base`.

Changes and additions in GALENA SDR (by Selenium2106, written with Claude):
noise reduction models, automatic notch, noise blanker interpolation, noise presets,
scanner, listening log, satellites with Doppler, world map, low-battery warning,
manual audio gain, CPU speed steps, IF offset, drag-to-tune, touch filter,
reorganised menus (HARD / AUDIO / NOISE / VISUAL / MODE / TOOLS), local-time clock,
redesigned main screen (thin S-meter, span in kHz), frequency colour by HF propagation,
propagation overlay and solar flux setting, easy mode, setup wizard, FFT min/max,
EMI reduction, power hold / deep sleep, encoder error filter, Meteor LRPT decoder.

Third-party components keep their own licences:

- `third_party/ft8_lib` (MIT) and its `kiss_fft` (BSD-3-Clause)
- `third_party/tinyusb` (MIT), CMSIS_5 (Apache-2.0) and `cmsis_device_h7` (ST, Apache-2.0)

Code ported from other GPL projects (these keep their copyright and licence):

- WSPR decoder (`decoders/wspr_*.c`): ported from `wsprd`, WSJT-X (GPLv3; K1JT, K9AN, KA9Q).
- Horus decoder (`decoders/horus_*`): ported from `horusdemodlib` (LGPL-2.1, used under its GPL option).
- DMR decoder (`decoders/dmr_rx.*`): written for this firmware from ETSI TS 102 361-1 (air interface). The code tables (`dmr_tables.h`: Golay 20,8 and QR 16,7) and the BPTC / Reed-Solomon / embedded-LC layouts were checked against `dmr_utils3` by N0MJS (GPL-3.0), itself based on work by G4KLX. Checked on two real repeater recordings and on a synthetic signal; not yet on the radio.
- DMR voice (`decoders/dmr_voice.*`, `decoders/mbelib.*`, `ambe3600x2450.*`, `ecc.*`, `mbe_config.h`): the AMBE+2 vocoder is **mbelib** (ISC licence, Copyright (C) 2010 mbelib Author), copied unchanged except for removing a debug message and widening two arrays by one element; the de-interleaving of the voice frames in `dmr_rx.c` follows the layout used by **DSD** (ISC licence, Copyright (C) 2010 DSD Author). The ISC licence text is in `decoders/MBELIB_LICENSE.txt`. **Patents:** the AMBE+2 codec (the DMR voice codec) may be covered by patents in some countries, and the mbelib authors say so in their README: it gives no patent licence, and distributing or using a binary with this code is the responsibility of whoever does it. If that is a problem for you, build without it (set "DMR voice" to OFF, or remove `decoders/dmr_voice.c` and the files above) and the DMR decoder still shows the calls. Not legal advice.
- Meteor LRPT decoder (`decoders/lrpt_*`): the Reed-Solomon, packet and image decoding follow `meteor_decoder` / medet by Artem Litvinov (artlav, GPL-3.0); the demodulator design (OQPSK, Costas loop) follows ideas from `meteor_demod` (dbdexter, GPL-3.0). Written for this firmware and checked only against a synthetic signal and on the radio's bench.
- Neural noise reduction (NR Model NEURAL, `dsp/ap_cnr*`, `dsp/ap_hamnoise*`, `tools/nr_train`, `host/test_cnr.c`): taken from **Cooee.SDR** by VK3TR (GPLv3), who wrote the Cooee NR voice network and its training code. The network was trained on LibriSpeech (CC BY 4.0, V. Panayotov et al.) and noise recorded on the radio, with HamNoise v3 as a teacher. The CW model and the STFT code are **HamNoise v2** by e04 (MIT, `third_party/hamnoise`).

See `third_party/VERSIONS.txt` for the exact versions.

The Malahit DSP is a product of the Malahiteam (RX9CIM, R6DAN, R6DCY). This project is
not affiliated with them.
- P25 phase 1 (`decoders/p25_rx.*`, `p25_follow.*`, `imbe7200x4400*`): written for this firmware from the TIA-102 documents. The code tables (the 196-bit trellis interleave and state table, the bit positions of the voice frames, link control and encryption sync inside the LDU, the Hamming 10,6,3 parity table) were checked against **OP25** (osmocom, GPL-3.0) and the IMBE voice-frame de-interleave against **DSD** (ISC). The IMBE vocoder is **mbelib** (`imbe7200x4400.c`, ISC, same notice as above). **Patents:** the IMBE codec dates from the 1990s and public sources say its patents have mostly expired; this has not been checked country by country, and it is not legal advice. Encrypted calls are muted: the firmware has no key handling and never attempts to decrypt. Checked on a real recording of a trunked P25 phase 1 system and on synthetic data; not yet on the radio.
