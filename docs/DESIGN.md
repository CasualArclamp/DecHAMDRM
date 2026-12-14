# DecHAMDRM — design

Rust HamDRM modem: send and receive pictures, digital voice and waterfall/FSK ID
over a 2.5 kHz SSB channel, interoperating on air with EasyPal, EasyDRF (WinDRM) and
QSSTV, plus our own stronger-FEC modes. Sister project of DecDRM (DRM30).

## Decisions (Rory, 2026-11-16)

| Question | Answer |
|---|---|
| Where | New repo `F:\codebases\DecHAMDRM`, GitHub `CasualArclamp/DecHAMDRM` (private to start). Reuse DecDRM: git dependency on `decdrm-core` for the generic FEC/DSP pieces. |
| Scope | RX **and** TX, full on-air interop with EasyPal / EasyDRF / QSSTV, **plus better FEC modes** of our own (signalled so that legacy receivers ignore them). |
| Payloads | Pictures (JPEG / JP2 / WebP files over MOT with RS erasure coding and BSR), digital voice, waterfall text ID and FSK ID. |
| App form | egui GUI in the DecSAT look (portable exe, no console window), CLI for WAV rx/tx and tests, rig CAT/PTT (off by default, VOX option; never keyed in tests). |

## References (never committed)

- `..\easydrf-ref` — EasyDRF by Daz Man (github.com/DazDSP/EasyDRF, GPL-3), WinDRM
  updated; the main authority for the on-air format (EasyPal descends from WinDRM).
- `..\qsstv-ref` — QSSTV (github.com/ON4QZ/QSSTV, GPL-3), independent HamDRM rx/tx.
- `..\DecDRM` — our DRM30 implementation; `reference/etsi/` there has ES 201 980.

Format specs written from those sources: `docs/spec/phy.md`, `docs/spec/app.md`.

## Layout (planned)

- `crates/hamdrm-core` — HamDRM numerology (modes A/B/E, 2.3/2.5 kHz), cell map,
  FAC, MSC MLC, transmitter and receiver chains. Ported from DecDRM's `decdrm-core`
  (same conventions: f64 DSP, 48 kHz, one bit per byte), generic FEC/DSP used from it.
- `crates/hamdrm-data` — packet mode, MOT data groups, file RS erasure coding, BSR.
- `crates/hamdrm-voice` — digital voice codecs and framing.
- `crates/hamdrm-id` — waterfall text and FSK ID.
- `crates/hamdrm-engine` — worker thread, sound card, PTT, snapshots for the UI.
- `apps/hamdrm-cli` (`dechamdrm`), `apps/hamdrm-gui`.

## Format choices (from the specs)

- **Two incompatible RS file schemes exist** (app.md §3). We send the EasyPal/QSSTV one
  (`name.rsN`, field 0x11D) because EasyPal is the main audience, and receive both
  (EasyDRF's: field 0x187, `EasyDRFHeader/|`, level in the data-group Rfa bits).
- Packet lengths ≥ 257 (mode A 64-QAM) hit the 8-bit PPI count wrap that every
  HamDRM receiver has; we keep the on-air behaviour (same as EasyPal).
- TX defaults: mode B, 2.5 kHz, 16-QAM, protection 0, short interleaver, carrier 0 at
  350 Hz (EasyDRF's receiver only searches 350 ± 5 Hz), lead-in 24 segments.

## Better-FEC modes (plan, milestone 9)

Signalled in FAC bits 32–39, which EasyDRF and QSSTV never write but cover with the
CRC (phy.md §4.1): legacy receivers still decode the FAC, fail the packet CRCs and
ignore the MSC. Candidates, to be measured on the channel simulator:
1. PHY: LDPC + BICM in the MSC instead of the K=7 convolutional MLC (≈2–3 dB).
2. Application: a fountain code over MOT segments instead of RS + BSR, so any
   K(1+ε) received segments rebuild the file whatever was lost.

## Digital voice (2026-11-16)

Two codecs behind `hamdrm_voice::VoiceCodec` (400 ms of 48 kHz speech ↔ one MSC frame):

- **LPC-10 (EasyDRF)** — `hamdrm-voice`: the HawkVoice LPC-10 C code as EasyDRF
  modified it, vendored in `crates/hamdrm-voice/c` (LGPL-2+), with EasyDRF's framing
  (app.md §7.1: 54-bit frames, 27-bit XOR check, frame length 180–540 samples).
  FAC: audio, coding 0. Verified: EasyDRF's receiver passes the check on our frames
  (18 blocks in mode B 2.5 kHz 16-QAM).
- **Neural (Mimi)** — `hamdrm-neural`: Kyutai's Mimi (24 kHz, 12.5 frames/s, residual
  codebooks of 11 bits = 550 bit/s each) on candle, CPU. Rory asked for a neural codec
  (2026-11-16). Vendored from candle-transformers 0.9.2 with one change: the decoder
  accepts fewer codebooks than the model has. Frame format "NV1" (`hamdrm_voice::nv`):
  5 Mimi frames per MSC frame, codebooks in groups 1,1,2,4,4,4,8,8, each group with a
  CRC-8, so damage to later groups only lowers the quality. Codebooks per mode: 8 in
  B 2.3 kHz 4-QAM (4.4 kbit/s), 16 in B 2.5 kHz 16-QAM (8.8 kbit/s), 32 in A
  2.5 kHz 64-QAM p1. FAC: audio, coding 1 ("CELP", which EasyDRF never decodes) plus
  extension byte `0xA1` in FAC bits 32–39 (which EasyDRF/QSSTV never write).
  Measured on the 9800X3D (release): encode 93 ms + decode 58 ms per 400 ms frame.
  Weights: `kyutai/mimi` at a pinned commit (385 MB, CC-BY-4.0, SHA-256 checked),
  not in the repo: `dechamdrm models download` or Settings → Download.

CLI: `dechamdrm voice speech.wav --out tx.wav --codec neural|lpc10`; `dechamdrm rx`
writes received voice to `voice.wav`. GUI: Talk button, microphone / speaker / gain in
Settings. Not done: EasyDRF's Speex mode, the text message in voice frames, and voice
quality has only been checked by a spectral-distance measure, not by listening.

## GUI additions (2026-11-16, asked by Rory)

- **Picture → JPEG 2000 transcoder** (`apps/hamdrm-gui/src/transcode.rs`): quality
  slider (compression ratio 2:1 … 400:1, log scale) and longest-side slider; a worker
  thread re-encodes on every change (newest request wins) and decodes the result, so
  the right-hand preview is what the other station sees; size and air time shown;
  "Add to send queue" writes `NAME.jp2` into `%APPDATA%/DecHAMDRM/Tx Files`. Received
  `.jp2` pictures display too. Codec: `jpeg2k`/`openjp2` (pure Rust).
  Unattended look: `--jp2 FILE --jp2-quality N --screenshot …`.
- **FAC and MSC constellations** side by side, 1.6 px dots (DecDVB-T style), redrawn
  every display frame from the receiver's rolling cell window; engine blocks 40 ms.
- **Channel tab** (DecDRM style, `plots.rs`): |H|², group delay, impulse response with
  guard interval and estimated spread, SNR per carrier, fading map of 64 symbols.
  `--tab channel` for screenshots.
- **Spectrum and waterfall** from a 16384-point FFT (2.9 Hz bins, a row every 50 ms),
  asked 2026-11-16 ("way higher"): single carriers and pilots are resolved.
- Live voice loop test (silent, cables A and B): `--example voice_loop`.
- **Receiver card** in DecSAT's DVB-S2 style (`rxcard.rs`, 2026-11-17): lock-coloured
  title bar, constellation and protection with the link margin, SNR bar ticked at the
  SNR the mode needs, then sync / channel / FAC / Viterbi MLC / packets with health dots.
- **Channel tab restyled** (`chantab.rs`, 2026-11-17, "make it look better"): a row of
  figures (SNR, weakest carrier, ripple, echo spread, Doppler), frequency axes in Hz,
  filled curves, SNR bars coloured against the needed SNR, fading map with a scale.

## Interop testing

`..\easydrf-build` is EasyDRF built from source with a local patch to `sound/Sound.cpp`:
`EASYDRF_WAV=file.wav EASYDRF_SPEED=2 EasyDRF.exe` (run in `..\easydrf-build\run`) feeds
a 48 kHz mono WAV in place of the sound card and exits after 30 s of silence; received
files land in `run\Rx Files`. Above about 2× real time it stalls. Script:
`scripts/interop/interop.sh NAME tx-args…`.

The same build also transmits into a file (2026-11-16): with `EASYDRF_TXWAV=out.wav` it
starts a transmission by itself and writes the transmit audio (after its PAPR clipper)
to the WAV, then exits. `EASYDRF_TXFILES=a;b` sends files (mode, bandwidth, QAM,
interleave and instances/RS level come from `settings.txt`, `EASYDRF_PROT` sets the
protection level), `EASYDRF_TXBSR=file` sends a BSR request, and without either it
sends voice from `EASYDRF_MIC=speech.wav` (`EASYDRF_CODEC=speex` for Speex). No sound
device is opened and PTT is disabled in harness runs. Script:
`scripts/interop/edtx.sh` (run in `..\easydrf-build\runtx`), all 30 combinations:
`scripts/interop/edmatrix.sh`, noise burst into a recording: `scripts/interop/gap.py`.
All our changes to EasyDRF are in `docs/interop/easydrf-harness.patch`.

## Milestones

1. [x] Specs from the references (phy, app).
2. [x] Core TX: file → MOT → MSC → OFDM WAV, byte-exact through EasyDRF's receiver.
3. [x] Core RX: our TX loopback through the channel simulator (AWGN, HF fading).
   Measured AWGN thresholds (≥ 99 % of frames, SNR in 2.5 kHz, 0.5 dB steps, 2 × 60
   frames, `awgn_threshold_sweep`): mode B 2.5 kHz 4-QAM (3/5) 6.0 dB, 16-QAM p0 10.0 dB,
   16-QAM p1 11.5 dB, 64-QAM p0 15.0 dB; 16-QAM p0 in mode A 9.5 dB, mode E 9.5 dB.
4. [x] RS erasure coding (EasyPal/QSSTV `.rsN` send+receive, EasyDRF receive) + BSR
   (request, parse, repair), LZMA `.lz`, file receiver with sanitised names.
5. [x] CLI: `dechamdrm tx FILES --out x.wav`, `dechamdrm rx x.wav --out-dir DIR`.
6. [x] GUI (`dechamdrm-gui`) + engine: sound card / WAV input, TX queue, PTT via
   decdsss-rig (VOX default), waterfall, gallery. Live VB-cable loop verified
   (`--example cable_loop`).
7. [~] Waterfall text (EasyDRF style) done; QSSTV FSK ID not done (QSSTV only sends it
   after analogue SSTV, so low priority).
8. [~] Digital voice: neural (Mimi) and EasyDRF LPC-10 done, both directions against
   EasyDRF for LPC-10; Speex not done.
9. [ ] Better-FEC modes (see above).
10. [x] CI, release workflow, portable exes; v0.1.0 released 2026-11-17.

## Interop results

- Our TX → EasyDRF RX: all 30 mode/bandwidth/QAM/protection combinations byte-exact
  (2026-11-16). With a 9-segment lead-in, B 2.3 kHz 64-QAM p0 sometimes lost both MOT
  headers because EasyDRF locks slowly in that mode; default lead-in is now 24 segments
  (EasyDRF's own startup value) and the leader repeats for small files.
- EasyDRF TX → our RX (2026-11-16, EasyDRF's own transmitter into a WAV, see above):
  - pictures: all 30 mode/bandwidth/QAM/protection combinations byte-exact; long
    interleave; three files in one transmission (one of them 19 bytes);
  - EasyDRF's RS levels 1–4 byte-exact, and still byte-exact with a noise burst of
    2 / 4 / 8 / 14 s cut into the RS1 / RS2 / RS3 / RS4 recording (RS3: file rebuilt
    from 71 of 82 segments), so the erasure decoder agrees with EasyDRF's encoder;
  - BSR request as EasyDRF sends it (run-compressed, twice) parsed;
  - LPC-10 voice: 34–36 good frames, 0 bad, in six mode combinations (not listened to);
  - Speex voice: recognised and reported as not supported.
  EasyDRF's clipper limits the MER we measure on its signal to about 14 dB (4-QAM),
  22 dB (16-QAM) and 28 dB (64-QAM); that is its design, not a receiver fault.
- EasyPal itself and QSSTV → our RX: **not tested** (no transmitter of theirs here;
  needs a recording). EasyPal's `.rsN` files are only verified against our own encoder
  and through EasyDRF's receiver.

## 4-QAM normal protection: our rate 1/2 (2026-11-17)

HamDRM has a single 4-QAM code, rate 3/5, whatever the FAC protection bit says. Rory
asked for the two 4-QAM settings to differ, selectable, with small yellow
"non-compliant" text, and for the rates to be in line with 16/64-QAM (normal 1/2, low
about 0.6). So:

- **4-QAM low** = rate 3/5 = the HamDRM standard (what EasyPal/EasyDRF/QSSTV send and
  receive, with either protection bit).
- **4-QAM normal** = rate 1/2, DecHAMDRM only, flagged by FAC extension byte `0xA2`
  (`fac::EXT_QAM4_HALF`; the byte is `0xA0` + flags, `0xA1` neural voice, `0xA3` both).
  Legacy receivers decode the FAC, fail the packet CRCs and show nothing.
- Measured (`awgn_threshold_sweep`, mode B 2.5 kHz): rate 1/2 5.0 dB, rate 3/5 6.0 dB;
  65 against 78 bytes per frame.
- Checked with EasyDRF: our 4-QAM low byte-exact, our 4-QAM normal ignored (no file, no
  corrupt file); EasyDRF's 4-QAM with protection bit 0 and 1 both byte-exact here.
- Note: `--qam 4` on the command line now needs `--prot 1` for the standard code.

## Receiver robustness (2026-11-17)

Seen live by Rory: after audio dropouts the receiver locked off centre (DC 344 Hz,
clock correction at its ±200 Hz limit, FACs failing) and never recovered. Cause: the
clock (sample-rate) loop kept integrating while FACs failed, the wrong value survived
restarts, and a wrong sample rate moves the three frequency pilots apart, so each new
acquisition landed on a neighbouring bin. Now:

- the clock loop is applied only while FACs decode; a value is trusted after 5 good
  FACs in lock, and resync/restart return to the trusted value; limit ±96 Hz (2000 ppm);
- acquisition interpolates the DC frequency from the three pilot lines (was ±3.9 Hz,
  now within about 0.1 Hz on clean signals);
- a receiver with one good FAC and then only bad ones resyncs after 3 (it used to stay).

Test `dropouts_keep_frequency_and_clock_centred`; trace tool
`cargo run --release -p hamdrm-core --example rxtrace -- FILE.wav`; live:
`--example voice_loop -- SPEECH.wav neural a64long`.

## Progressive picture display (2026-11-17)

The engine publishes, per object in reception, the file from its start to the first
missing segment (`ObjectView::partial`); the window decodes it on a worker thread
(`apps/hamdrm-gui/src/progressive.rs`) and shows it in the Picture tab until the
finished file takes over.

- JPEG 2000: OpenJPEG decodes a cut-off file in non-strict mode. The transcoder now
  writes eight quality layers (each about 1.8 times the bytes of the one before, 0.1 %
  larger file), so the whole frame is there after a few segments and sharpens. A
  single-layer file from another program arrives resolution by resolution, and
  OpenJPEG then returns a small picture in a black frame or mixed components; the
  decoder therefore tries every resolution from the coarsest up and keeps the finest
  one that agrees with the one below it (mean difference 2 to 10 for good levels, 27
  and up for broken ones; limit 18), scaled to the full frame.
- JPEG: the rows received so far, grey below.
- Not possible for Reed-Solomon coded files (`.rsN`, EasyDRF RS): the blocks are
  interleaved byte-wise over the whole body, so before the code decodes there is no
  leading part of the file, and the code decodes the moment enough has arrived. Also
  not for `.lz` packed files. A gap (lost segment) stops the preview growing until a
  repeat or BSR fills it.

Checked: unit tests on cut-off files, and the window on a 60 s WAV (8-layer and
1-layer JPEG 2000) with screenshots at 15, 30 and 40 s.

## Hybrid mode (2026-11-18)

EasyPal / QSSTV hybrid: the sender uploads the picture to an FTP server and transmits
only a pointer, an object named `de_...` (or `.de...`) of about 130 bytes holding the
scrambled host, login, password and directory; the picture has the same name in
`<directory>/HybridFiles1` on port 21. Found with a 2019 EasyPal recording (mode E,
2.3 kHz, 4-QAM, long interleave), whose three pointers decode.

- `hamdrm-data/src/hybrid.rs`: pointer format, after QSSTV `utils/hybridcrypt.cpp`.
  Hosts with anything but letters, digits, dot and dash are refused, as are control
  characters anywhere.
- `hamdrm-engine/src/ftp.rs`: our own small FTP client (login, CWD, PASV, RETR) with
  timeouts, a reply limit and an 8 MB file limit; the data connection goes to the
  control connection's address, not the one the server announces; nothing is uploaded
  (QSSTV's "notify" upload is deliberately left out).
- Receive only, and off by default: the server is named by whoever is transmitting.
  A pointer shows under Received with a Fetch button; Settings has "fetch without
  asking". The pointer itself is never saved (it holds the sender's login) and the
  password stays inside the engine.
- Checked: unit tests (pointer round trip, FTP client against an in-process server),
  and end to end in the window with `scripts/interop/ftpd.py` on 127.0.0.1 (fetch on:
  picture byte-identical; fetch off: server not contacted). Not checked against a real
  hybrid server, and sending hybrid is not implemented.

## Diversity reception for AM broadcasts (2026-12-08)

Rory gave two I/Q recordings (16 kHz) of one short-wave AM broadcast. The audio of
the transmitter was a HamDRM signal: mode B, 2.5 kHz, 4-QAM, long interleaver, file
`RNEI-RRR33.html` with EasyDRF RS4. Two receivers at different sites made the
recordings at the same time. The command line refused the files (not 48 kHz).

An AM signal has the HamDRM signal two times: the upper sideband, and its mirror
image in the lower sideband. On short wave the two sidebands fade selectively, and
not together. An envelope detector adds them with the wrong phase and loses most
of the signal.

What the receiver does now (`rx/diversity.rs`, after DecDRM's `rx/diversity.rs`):

- `rx/input.rs` takes one sideband of an I/Q stream (511-tap complex band-pass
  filter; the lower sideband is mirrored first). `ReceiverConfig::iq` selects it.
- Each sideband is a branch: a full `Receiver` that gives out the equalised cells of
  each frame (`ReceiverConfig::frame_cells`, `ReceiverEvent::Cells`) with a time
  stamp from the sample position.
- The combiner gives frames a number on a 400 ms grid and adds the cells of all
  branches by maximum-ratio combining. It decodes the FAC and the MSC one time,
  from the sum.
- The weight of a cell is |H|²/σ². The combiner measures σ² of each branch in each
  frame: first against the branch's own decisions, then against the decisions of
  the sum. A branch without synchronisation gets almost no weight.
- A second recording is a second input. The combiner finds its time offset from the
  content (quadrant decisions of the MSC cells), so the recordings can start up to
  about 3 s apart.
- A frame that no branch gave goes into the long deinterleaver as erasures. The
  single receiver starts the deinterleaver again in that case.

Results, packets with a good CRC (of the frames decoded):

| Input | DRM1 | DRM2 |
|---|---|---|
| Envelope detector, old receiver | 165 of 211 | 61 of 208, no file |
| Upper sideband only | 203 of 213 | 180 of 215 |
| Lower sideband only | 202 of 214 | 180 of 215, no file |
| Two sidebands combined | 210 of 214 | 211 of 219 |

With the sidebands combined, the only bad packets are the first three (the
deinterleaver fills) and those after the end of the signal.

With white noise added to the recordings (dB above the noise of the recording):

| Added noise | One sideband | Two sidebands | Two recordings (4 branches) |
|---|---|---|---|
| +6 dB | 59 to 77 of 215, no file | 194 and 209, file | 211 of 219, file |
| +9 dB | 0 to 7, no file | 83 and 173, no file | 208 of 216, file |
| +12 dB | 0 | 4 and 16 | 71 of 213 |

Command line: `dechamdrm rx --iq A.wav [B.wav …]`, `--sideband upper|lower|both`.
`rx` takes WAV files of any sample rate now. Tests: `tests/diversity.rs`.

Limits: each branch synchronises alone, so at very low SNR the branches lose
synchronisation before the combined cells stop decoding. The AM carrier must be
within about 100 Hz of 0 Hz.

The window (Rory chose mockup 4 of 5, 2026-12-08): the receiver card has a
diversity part. *Open I/Q…* picks recordings (`Input::Iq`), *Add recording…* adds
one, *Sound card* goes back. *Real time* plays the recordings at the speed of
the broadcast; off, they decode as fast as the computer can (`Command::SetIqSpeed`
keeps the position). Each branch has a row with its SNR and its share of
the combining weight. The card shows the best branch's synchronisation figures and
the constellation of the combined cells. Unattended:
`dechamdrm-gui --iq A.wav B.wav --speed 4 --screenshot X.png --after 14`.
*Live I/Q* (2026-12-08) receives I/Q from the input device of the settings in
stereo (`Input::IqSound`: I left, Q right, 48 kHz), as a receiver with an I/Q audio
output gives. Unattended: `dechamdrm-gui --iq-device "CABLE-A Output" …`. Checked
with a recording played into a virtual cable: both sidebands lock and combine.

### A third recording and the noise of each carrier (2026-12-08)

A third recording of the same broadcast (`DRM3.wav`) decoded much worse than its
out-of-band noise says: (S+N)/N is 11 dB, but the cells have 2 to 4 dB.

The diagnosis tool is `cargo run --release -p hamdrm-engine --example chandiag -- A.wav …`.
It decodes all recordings together, encodes each block with a good CRC again and
puts the sent cells back in frame order. With the sent cells it measures:

- the SNR with the receiver's channel estimate and with a channel fitted to the
  known cells (the genie);
- the genie SNR for each carrier and each symbol of the frame;
- the coherence of the error between two branches.

Findings:

- Channel estimation loses 0.5 to 0.7 dB in all three recordings. It is not the cause.
- In DRM3 the SNR goes from about 0 dB at the carriers nearest to the AM carrier to
  8 dB at the far end of the band. The noise is in the band, not the channel.
- The error of the upper sideband has no relation to the error of the lower one
  (coherence 0.07, mirrored 0.04, chance 0.04). The noise is thus not a second AM
  station on the frequency, and not phase noise or hum on the carrier (the in-phase
  and quadrature parts next to the carrier are equal).
- The spectrum shows a pedestal 5 dB below the signal from the carrier to the band
  edge. Its source is not known.

The fix: the combiner keeps the mean squared error of each carrier for each branch
(`NoiseShape`, 4 s memory, smoothed over 5 carriers) and divides each cell's weight
by the relative noise of its carrier. One noise figure for a frame gave the bad
carriers too much weight in the sum and in the decoder's metrics.
`HAMDRM_FLAT_NOISE=1` is the A/B switch.

| DRM3, packets with a good CRC | Flat noise | Noise of each carrier |
|---|---|---|
| Upper sideband | 17 of 217 | 27 of 217 |
| Lower sideband | 11 of 216 | 14 of 216 |
| Two sidebands | 148 of 218, file | 169 of 218, file |

DRM1, DRM2 and the copies with added white noise do not change (at most one packet).
The shape comes from decisions, so it is too flat where a carrier has many errors.
A shape from the cells of decoded blocks is a possible next step.

## SuperHAMDRM (started 2026-12-08)

New modes with a stronger chain, built from the ground up on the HamDRM OFDM signal.
This replaces the plan in *Better-FEC modes* above.

### Decisions (Rory, 2026-12-08)

- **Home:** new modes in DecHAMDRM (crate `hamdrm-super`), same window and engine.
- **Goal:** the lowest SNR threshold, and HF fading.
- **FEC:** LDPC with an outer BCH code, bit-interleaved coded modulation (BICM).
- **Signal:** the same pilots and FAC as HamDRM, but with a guard interval that the
  operator can set, as in DVB-T.
- **Link:** one-way, with repeats on request.
- **File layer:** a fountain code in place of RS + BSR.
- **Ladder:** BPSK and QPSK at low rates, 16-QAM and 64-QAM, a narrow option (500 Hz to
  1 kHz) and a wide option (2.8 to 3 kHz).
- **Receiver:** little CPU time when there are few errors and more iterations when a
  block needs them; iterative channel estimation; a long interleaver of 4 to 8 s.

### Plan

1. [x] Codec for one block (`hamdrm-super`): Gray mapping, soft demapper, LDPC + BCH,
   thresholds measured against the K = 7 code on the cell channel.
2. [x] The ladder: 12 modes (`hamdrm_super::LADDER`).
3. [x] Framing (`hamdrm_super::frame`): groups of whole OFDM frames with a strongly
   coded header and a cell interleaver over the group; the mode number is also in
   the FAC extension byte (`0xC0` + mode). `SuperTransmitter`, `SuperReceiver`.
3a. [~] Synchronisation below the FAC threshold: the pilot lock
   (`ReceiverConfig::pilot_lock`) is done and takes the chain to -2.5 dB. Open below
   -3 dB in white noise: the robustness mode detection picks a wrong mode and the
   frequency search finds nothing at -5 dB. The false alarms of the time-pilot
   monitor are gone (see *Fading tests*).
4. [x] Guard interval options (1/4, 1/8, 1/16, 1/32 of the useful symbol) with
   detection in the receiver (see *Guard interval options*). Only the HamDRM guard
   interval lets EasyPal and EasyDRF read the FAC.
5. [x] Transmitter and receiver in `hamdrm-core`; loopback on the Watterson simulator
   (see *Fading tests*).
6. [-] Iterative channel estimation: decoded blocks become pilots, the block decodes
   again. Measured and not built: a perfect second pass gains 0.2 dB at most (see
   *Iterative channel estimation*).
7. [x] Fountain code over the file (`hamdrm_data::fountain`, `superfile`); a repeat
   request asks for a number of new symbols, not for named ones (see *The fountain
   code*). The request has a format, but no program sends it yet (step 10).
8. [ ] Narrow and wide layouts.
9. [ ] The diversity receiver takes the new modes.
12. [x] Cell interleaver over groups (see *Interleaver over groups*).
10. [~] Window: done (see *The window*). Open: command line, interop check that
    EasyDRF ignores the new modes.

11. [x] Peak reduction in the transmitter (see *Peak reduction*).

### The codec (step 1)

The codes are the DVB-S2 and DVB-S2X short codes (16 200 bits, 17 rates from 1/4 to
8/9, each with a BCH code that corrects 12 bit errors). The tables, the encoder and
the layered min-sum decoder come from our DVB-S2 receiver DecSAT (`decsat-fec`, a git
dependency on tag v1.9.0). The decoder stops when all checks are good: a clean block
uses 0 iterations, and only a bad block uses the limit.

One block is 16 200 BPSK cells, 8 100 QPSK cells, 4 050 16-QAM cells or 2 700 64-QAM
cells. Mode B at 2.5 kHz has 530 MSC cells in a frame of 400 ms, so a QPSK block is
15.3 frames (6.1 s). This is in line with the long interleaver.

Measure: `cargo run --release -p hamdrm-super --example sweep -- awgn|fading [blocks]`.

AWGN on the cells (2026-12-08, 100 blocks for each point, at most 1 % of blocks bad,
0.25 dB grid; Es/N0 of a cell, without the pilot and guard overhead, which is the
same for both chains):

| HamDRM code | Bits/cell | Threshold | SuperHAMDRM code of like rate | Bits/cell | Threshold | Gain |
|---|---|---|---|---|---|---|
| 4-QAM 1/2 (ours) | 0.99 | 3.5 dB | QPSK 8/15 | 1.05 | 2.5 dB | 1.0 dB |
| 4-QAM 3/5 | 1.18 | 5.0 dB | QPSK 3/5 | 1.18 | 3.0 dB | 2.0 dB |
| 16-QAM prot 0 | 1.98 | 8.75 dB | 16-QAM 8/15 | 2.09 | 7.5 dB | 1.25 dB |
| 16-QAM prot 1 | 2.47 | 10.5 dB | 16-QAM 2/3 | 2.63 | 9.0 dB | 1.5 dB |
| 64-QAM prot 0 | 2.97 | 13.75 dB | 64-QAM 8/15 | 3.14 | 11.5 dB | 2.25 dB |
| 64-QAM prot 1 | 3.55 | 15.0 dB | 64-QAM 3/5 | 3.54 | 12.75 dB | 2.25 dB |

The new low end, which HamDRM does not have:

| Code | Bits/cell | Threshold |
|---|---|---|
| QPSK 1/2 | 0.87 | 0.75 dB |
| QPSK 1/3 | 0.65 | -0.75 dB |
| QPSK 1/4 | 0.38 | -3.25 dB |
| BPSK 1/3 | 0.32 | -3.75 dB |
| BPSK 1/4 | 0.19 | -6.25 dB |

Notes: the gain on AWGN is 1 to 2.25 dB at equal rate; the K = 7 code is good on
AWGN. A larger gain is expected in fading, where the long code and the erasure
handling count. Low rates on 16-QAM and 64-QAM are worse than QPSK at the same
bits/cell, so the ladder uses QPSK up to about 1.3 bits/cell. The receiver's
synchronisation, pilots and FAC must also work at the new low SNR; that is not in
these figures.

Rayleigh fading on each cell, known to the receiver (the limit of a long interleaver;
60 blocks for each point):

| HamDRM code | Bits/cell | Threshold | SuperHAMDRM code | Bits/cell | Threshold | Gain |
|---|---|---|---|---|---|---|
| 4-QAM 3/5 | 1.18 | 9.25 dB | QPSK 3/5 | 1.18 | 6.0 dB | 3.25 dB |
| 16-QAM prot 0 | 1.98 | 11.75 dB | 16-QAM 8/15 | 2.09 | 10.0 dB | 1.75 dB |
| 16-QAM prot 1 | 2.47 | 14.75 dB | 16-QAM 2/3 | 2.63 | 12.25 dB | 2.5 dB |
| 64-QAM prot 0 | 2.97 | 15.5 dB | 64-QAM 8/15 | 3.14 | 14.0 dB | 1.5 dB |
| 64-QAM prot 1 | 3.55 | 18.25 dB | 64-QAM 3/5 | 3.54 | 15.5 dB | 2.75 dB |

BPSK 1/4 decodes at -5.25 dB and QPSK 1/4 at -2.25 dB in this fading.

### The ladder and the groups (steps 2 and 3)

| Mode | Code | Bits/cell | Bytes in a group | Group (mode B, 2.5 kHz) |
|---|---|---|---|---|
| 0 | BPSK 1/4 | 0.19 | 384 | 31 frames, 12.4 s |
| 1 | QPSK 1/4 | 0.38 | 384 | 16 frames, 6.4 s |
| 2 | QPSK 1/3 | 0.65 | 654 | 16 frames |
| 3 | QPSK 1/2 | 0.87 | 879 | 16 frames |
| 4 | QPSK 3/5 | 1.18 | 1194 | 16 frames |
| 5 | QPSK 2/3 | 1.31 | 1329 | 16 frames |
| 6 | 16-QAM 1/2 | 1.74 | 1758 | 16 frames |
| 7 | 16-QAM 3/5 | 2.36 | 2388 | 16 frames |
| 8 | 16-QAM 3/4 | 2.89 | 2928 | 16 frames |
| 9 | 64-QAM 3/5 | 3.54 | 3582 | 16 frames |
| 10 | 64-QAM 3/4 | 4.34 | 4392 | 16 frames |
| 11 | 64-QAM 5/6 | 4.87 | 4932 | 16 frames |

A **group** is a whole number of OFDM frames. It holds 8 100 data cells (16 200 for
BPSK): one BPSK or QPSK block, two 16-QAM blocks or three 64-QAM blocks. All other
cells of the group are header cells (380 of 8 480 in mode B at 2.5 kHz, 4 %).

- The data cells go through an interleaver over the whole group (cell i to slot
  a·i mod D, a near D/φ). A lost frame is erasures in all blocks of the group.
- The header cells are spread evenly through the group. They carry a 7-bit word (the
  mode number, two spare bits) in a Reed-Muller code of length 64, repeated and
  scrambled. The receiver adds the repeats and uses a fast Hadamard transform.
- The receiver tries each OFDM frame as the last one of a group. The header gives
  the group start, the mode and the noise level. It then expects the next header one
  group later and gives the lock up after three bad headers.
- A group that the receiver joins late decodes with its first frames as erasures.
  A sender puts one lead-in group first for the fast modes.
- Frame-aligned groups cost about 6 % of the cells against free-running blocks.
  In return the header is strong (it decodes at -5 dB with BPSK 1/4), lost frames are
  simple, and the diversity combiner stays frame-based.

The whole chain (`tests/superloop.rs`, audio with white noise, SNR in 2.5 kHz as for
the HamDRM thresholds in *Milestones*; all blocks of 6 groups good, 0.5 dB steps):

| Mode | Code | Threshold | HamDRM code of like rate | Threshold |
|---|---|---|---|---|
| 0 | BPSK 1/4 | -2.5 dB (receiver limit) | | |
| 1 | QPSK 1/4 | -1.5 dB | | |
| 2 | QPSK 1/3 | 0.5 dB | | |
| 3 | QPSK 1/2 | 2.0 dB | 4-QAM 1/2 (ours) | 5.0 dB |
| 4 | QPSK 3/5 | 4.5 dB | 4-QAM 3/5 | 6.0 dB |
| 6 | 16-QAM 1/2 | 7.0 dB | | |
| 7 | 16-QAM 3/5 | 9.5 dB | 16-QAM prot 0 | 10.0 dB |
| 8 | 16-QAM 3/4 | 11.5 dB | 64-QAM prot 0 | 15.0 dB |
| 9 | 64-QAM 3/5 | 14.0 dB | | |
| 10 | 64-QAM 3/4 | 17.0 dB | | |
| 11 | 64-QAM 5/6 | 18.5 dB | | |

Modes 1 to 11 are within 0.5 dB of the cell thresholds plus 1.7 dB (the pilot and
guard overhead). Mode 0 could work at -4.5 dB; the receiver stops it at -2.5 dB.

**The pilot lock.** The HamDRM receiver goes from acquisition to tracking on a good
FAC and starts again after bad ones. The FAC (4-QAM, K = 7 code, 8-bit CRC) fails
below about 3 dB, so the first whole-chain sweep stopped at 1 to 2 dB for modes 0 to
2. With `pilot_lock`, a frame whose FAC fails still counts for the lock: the frame
synchronisation found its time pilots. `SuperReceiver` restarts the receiver when
45 frames pass with no good FAC and no group header. A first FAC that names another
bandwidth needs a second one, because one noise block in 256 passes the CRC. At
-1 dB the receiver now decodes all blocks with no good FAC at all.

### Guard interval options (step 4)

A robustness mode is now a numerology (A, B or E: the useful symbol and the carrier
spacing) with a guard interval: `Mode { base, guard }` in `params.rs`. `Mode::A`,
`Mode::B` and `Mode::E` are the HamDRM modes. `Mode::with_guard` gives the other
ones; `Mode::all_guards()` lists all 11.

| Numerology | Guard, samples at 48 kHz | Guard, ms | Frame, ms | Data rate |
|---|---|---|---|---|
| A | 128 (HamDRM, 1/9) | 2.7 | 400 | 1.00 |
| A | 288 (1/4) | 6.0 | 450 | 0.89 |
| A | 72 (1/16) | 1.5 | 382.5 | 1.05 |
| B | 256 (HamDRM, 1/4) | 5.3 | 400 | 1.00 |
| B | 128 (1/8) | 2.7 | 360 | 1.11 |
| B | 64 (1/16) | 1.3 | 340 | 1.18 |
| B | 32 (1/32) | 0.7 | 330 | 1.21 |
| E | 320 (HamDRM, 1/2) | 6.7 | 400 | 1.00 |
| E | 160 (1/4) | 3.3 | 333.3 | 1.20 |
| E | 80 (1/8) | 1.7 | 300 | 1.33 |
| E | 40 (1/16) | 0.8 | 283.3 | 1.41 |

The rules:

- The cell map (pilots, FAC cells, MSC cells) is that of the numerology. It does not
  change with the guard. A frame keeps its 15 or 20 symbols, so a shorter guard gives
  a shorter frame. Use `Mode::frame_samples()`, not `SAMPLES_PER_FRAME`, for a
  SuperHAMDRM signal.
- A guard must be a multiple of 8 samples: the time synchronisation works on a grid
  of 8 samples. Thus mode A has no 1/32 and mode E has no 1/32.
- A guard within 25 % of the HamDRM one is not available (mode A: 1/8 against 1/9).
  It gains nothing, and the receiver cannot tell 1296 samples from 1280.
- The three frequency pilots stay continuous tones. The phase of carrier k moves on
  by k·Tg/Tu turns in each symbol (`cellmap.rs`). For the HamDRM guards this rule
  gives the known tables (a whole number in A and B, the sign change in E). Where
  the turns of a whole frame are not a whole number, the tone has one phase step at
  each frame start. The frequency tracking (`framesync.rs`) uses the same rule.
- Only the HamDRM guard lets EasyPal and EasyDRF find the signal and read the FAC.

**Detection.** `ReceiverConfig::search_guards` (set by `SuperReceiver`) makes the
mode search try all 11 modes. The HamDRM search (the symbol-rate line of the guard
correlation) is too weak for a short guard: the correlation is a narrow pulse in each
symbol, and most of its energy is in the harmonics. The guard search adds the complex
correlation coefficients by their position in the symbol of each candidate
(`TimeSync::fold_scores`), over a window of up to 96 symbols. At the guard of the
right candidate all coefficients have the same phase and add up. The mean is taken
away, because a signal with the same useful symbol and another guard gives an equal
level at all positions. The best score must be 3 times the second best. The HamDRM
receiver does not use this search, so its behaviour is the same as before.

**Results** (white noise, SNR in 2.5 kHz, mode B, 2.5 kHz layout):

- All 11 modes decode in the clean loopback (`guard_options_clean_loopback`).
- HamDRM guard and guard 1/8: the thresholds are those of the table above (mode 0 at
  -2.5 dB, mode 1 at -1.5 dB).
- Guard 1/16: the lock comes from about 0 dB (mode 1 loses the first group at 0 dB).
- Guard 1/32: the lock comes from about 6 dB.

A short guard is thus for the fast modes on a path with a short delay spread. For the
low-SNR modes the HamDRM guard or 1/8 is the right one. Not done: a receiver setting
that names the guard (then the lock does not need the search), and tests with
multipath longer than the guard.

`SuperTransmitter::push_tail` sends one more frame at the end of a transmission. The
channel estimation of a frame needs the symbols after it; without the tail the last
group can lose its last frame.

### Fading tests (step 5)

`tests/superloop.rs`, `fading_sweep`, and for the HamDRM modes `tests/loopback.rs`,
`fading_sweep` (both `--ignored`). The channel is the Watterson model of DecDRM
(`decdrm_core::channel`) on the audio. The channels are those of ITU-R F.1487, two
paths of equal power:

| Channel | Delay | Doppler spread |
|---|---|---|
| good | 0.5 ms | 0.1 Hz |
| moderate | 1 ms | 0.5 Hz |
| poor | 2 ms | 1 Hz |
| flat | one path | 1 Hz |

Mode B, 2.5 kHz, HamDRM guard. The SNR is the mean signal power to the noise in
2.5 kHz. The figure is the SNR at which 90 % of the blocks (HamDRM: of the frames,
long interleaver) are good, from a 2 dB grid: 40 groups (160 to 300 s) for
SuperHAMDRM, 400 frames (160 s) for HamDRM, one channel seed.

| SuperHAMDRM mode | Bits/cell | good | moderate | poor | flat |
|---|---|---|---|---|---|
| 0, BPSK 1/4 | 0.19 | -1.5 dB | -2.3 dB | -2.2 dB | -2.2 dB |
| 1, QPSK 1/4 | 0.38 | 1.6 | 1.3 | 1.2 | 1.5 |
| 3, QPSK 1/2 | 0.87 | 5.8 | 5.5 | 5.4 | 5.8 |
| 5, QPSK 2/3 | 1.31 | 9.3 | 9.5 | 9.1 | 9.8 |
| 6, 16-QAM 1/2 | 1.74 | 10.9 | 10.9 | 10.0 | 11.4 |
| 8, 16-QAM 3/4 | 2.89 | 16.5 | 17.0 | 16.0 | 17.6 |
| 10, 64-QAM 3/4 | 4.34 | 21.6 | 21.6 | 21.6 | 22.5 |

| HamDRM code | Bits/cell | good | moderate | poor | flat |
|---|---|---|---|---|---|
| 4-QAM 1/2 (ours) | 0.99 | 7.8 dB | 8.8 dB | 8.5 dB | 9.2 dB |
| 4-QAM 3/5 | 1.18 | 9.7 | 10.8 | 10.5 | 11.1 |
| 16-QAM prot 0 | 1.98 | 12.9 | 13.8 | 13.5 | 13.8 |
| 16-QAM prot 1 | 2.47 | 15.6 | 16.6 | 16.3 | 17.2 |
| 64-QAM prot 0 | 2.97 | 17.8 | 18.8 | 18.0 | 19.4 |
| 64-QAM prot 1 | 3.55 | 19.7 | 20.7 | 20.2 | 21.3 |

What the figures show:

- At a like rate SuperHAMDRM is 2 to 3.5 dB better on the poor channel: mode 3
  against 4-QAM 1/2 (5.4 and 8.5 dB), mode 6 against 16-QAM prot 0 (10.0 and
  13.5 dB), mode 8 against 64-QAM prot 0 (16.0 and 18.0 dB). Mode 5 has 11 % more
  data than 4-QAM 3/5 and needs 1.4 dB less.
- Modes 0 and 1 work 7 to 10 dB below the most robust HamDRM code.
- SuperHAMDRM gets all blocks at a high SNR. The HamDRM 64-QAM codes give wrong
  frames that pass as good at 20 dB on the poor channel (9 and 44 of 400).
- The good channel is not easier than the poor one: its fades are 10 s long, longer
  than a group. Only the fountain code (step 7) helps there.
- The loss against the cell-fading limit (*The codec*, plus 1.7 dB) is about 2 dB
  for modes 1 and 3. The parts of it are the channel estimation and the limited
  length of a group. Iterative channel estimation (step 6) aims at the first part.

**The averaged alignment monitor.** The first sweep showed a receiver fault. While
it tracks, the frame synchronisation compares the symbol of the largest time-pilot
correlation with the frame counter, and two wrong results in a row start a
resynchronisation. In noise or in a fade the single correlations point at random
symbols, so with `pilot_lock` the receiver resynchronised each few seconds and threw
frames away (mode 0 at -2 dB on the poor channel: 81 times in 300 s, 15 of 40 blocks
good). With `pilot_lock`, `FrameSync` now averages the correlation of each symbol
position over frames (time constant 5 frames) and reports a lost alignment when the
largest average is at a wrong symbol at the end of 4 successive frames. The same
case now gives 40 of 40 blocks with 2 resynchronisations. The HamDRM receiver keeps
its monitor. A true timing jump is found later than before (about 2 to 4 s); that
is not tested yet with `pilot_lock`.

Not done: more than one channel seed, the other guard intervals in fading, and
multipath longer than the guard.

### The fountain code (step 7)

The format is in `docs/spec/superfile.md`. In short:

- Each LDPC block carries one symbol of the file, with 7 bytes of header and a
  CRC-16 (9 of 384 bytes for the smallest block).
- The code is a systematic random linear code over GF(256). The first K symbols are
  the file itself. All later symbols are random sums of all K source symbols.
- The receiver needs any K good blocks (K + 1 in 0.4 % of the cases). It does not
  matter which blocks the channel took.
- The sender does not stop at the end of the file: it sends repair symbols. A
  repeat is more repair symbols, and one repeat serves all receivers, each with
  different losses.
- The object has the file name and a CRC-32, so a wrong file does not pass.

Why this code and not LT or Raptor codes: a file is 10 to 4096 symbols here, and
for so few symbols LT codes need 5 to 20 % more symbols than K. The dense code
needs none. Its cost is the Gaussian elimination, which the decoder does one symbol
at a time. The worst case (4096 symbols of 375 bytes, repair symbols only) takes
6.5 s in total; 1024 symbols take 0.2 s.

One fault found on the way: the first coefficient generator was a xorshift
register. It is linear over GF(2), so all coefficient vectors were in a space of 32
dimensions and no file with more than 32 lost symbols was complete. The generator
is now a multiply-and-shift mix, and a test with repair symbols only guards it.

A file of 20 000 bytes (24 symbols) through the whole modem, mode B at 2.5 kHz,
4 channel seeds (`file_sweep` in `tests/superloop.rs`). The figure is the number of
blocks on the air when the file was complete, as a multiple of K:

| Channel | Mode | 4 dB | 6 dB | 8 dB | 10 dB | 12 dB | 14 dB |
|---|---|---|---|---|---|---|---|
| good | 3, QPSK 1/2 | 1.48 | 1.17 | 1.03 | 1.00 | 1.00 | 1.00 |
| poor | 3, QPSK 1/2 | 1.47 | 1.01 | 1.00 | 1.00 | 1.00 | 1.00 |
| good | 6, 16-QAM 1/2 | no file | no file | 2.0 (3 of 4) | 1.44 | 1.17 | 1.02 |
| poor | 6, 16-QAM 1/2 | no file | no file | 2.8 (1 of 4) | 1.21 | 1.00 | 1.00 |

- In all 76 files that were complete, the receiver had K good blocks (K + 1 once).
- The 90 % points of *Fading tests* are 5.8 and 5.4 dB for mode 3, 10.9 and
  10.0 dB for mode 6. Below those points a file now costs air time and not a
  failure: mode 3 at 4 dB needs 1.5 times the file.
- On the good channel the long fades take whole groups. That is the case which
  only the fountain code helps: mode 3 needs 1.17 times the file at 6 dB.
- "No file" is within 3 times the file, the limit of the test.

Not done: a program that sends a file or a repeat request (step 10); a display of
the part of a picture that is there before the file is complete; objects above
4096 symbols (1.5 MB at rate 1/4, 6.7 MB at rate 5/6).

### Iterative channel estimation (step 6): measured, not built

The idea: after the first decode, the known cells (header, decoded blocks, soft
decisions of a failed block) are extra pilots. The error of the channel estimate at
a cell is fitted from the cells around it, the cells are corrected, and the block
decodes again.

Before the build, a test measured the limit. The receiver got the true value of
all cells of the group as the reference (a second pass cannot do better), and the
correction ran on each group. 40 or 60 blocks for each point, mode B at 2.5 kHz,
good blocks without and with the correction (window of 2 symbols and 3 carriers to
each side):

| Channel | Mode | SNR | First pass | With true cells |
|---|---|---|---|---|
| white noise | 3, QPSK 1/2 | 1.5 dB | 28 of 40 | 24 of 40 |
| white noise | 6, 16-QAM 1/2 | 6.5 dB | 1 of 40 | 4 of 40 |
| white noise | 8, 16-QAM 3/4 | 11 dB | 18 of 40 | 19 of 40 |
| white noise | 10, 64-QAM 3/4 | 16.5 dB | 58 of 60 | 60 of 60 |
| poor | 6, 16-QAM 1/2 | 9 dB | 20 of 40 | 22 of 40 |
| poor | 8, 16-QAM 3/4 | 15 dB | 21 of 40 | 23 of 40 |
| poor | 10, 64-QAM 3/4 | 20 dB | 26 of 60 | 30 of 60 |

- The difference is within the spread of the test, or 0.2 dB at most (64-QAM on
  the poor channel). Larger and smaller windows are not better; windows of fewer
  than 20 cells are worse.
- The reason: with the pilot lock the channel estimate is already good. Its error
  is about 3 % of the noise power at a cell in white noise.
- The chain in white noise is at the threshold of the code (mode 3: cells at about
  0 dB Es/N0 at 1.75 dB SNR). There is no estimation loss to get back.
- A real second pass has decisions in place of true cells and gains less. It also
  needs the soft output of the LDPC decoder, which `decsat-fec` does not give out.
- So the loss against the cell-fading limit in *Fading tests* is not the channel
  estimate. It is the limited length of a group: a fade is a large part of the 6.4 s.
  The fountain code helps there. A cell interleaver over more than one group is a
  second way, and is not done.

The amplitude of the channel estimate is 6 % low at 4 dB and 1 % high at 17 dB. A
scalar correction from the true cells changes no result.

The test code is not in the repository. `fading_sweep` now takes the channel name
`awgn`, for the first-pass figures.

### The window (step 10)

Rory chose from 5 mockups (2026-12-09): the HamDRM / SuperHAMDRM switch on the
transmit card, with the whole ladder below it, and a slider for the guard interval
that shows the fraction as DVB-T does.

- **Transmit card.** The switch keeps callsign, mode (A, B, E) and bandwidth, and
  changes the rest. SuperHAMDRM shows: the guard slider (the guards of the
  numerology from the shortest, as Tg/Tu with the length in ms), the share of
  repair blocks (0 to 100 %), and the ladder. Each ladder row has the mode, the SNR
  it works from (`hamdrm_super::THRESHOLD_DB`) and the speed. A line shows the SNR
  that the receiver measures now; the modes above the line are green.
- **Send more.** After a file, a number of blocks and a button send new repair
  blocks of it. A request from a receiver sets the number.
- **Receive.** The engine runs a `SuperReceiver` next to the HamDRM receiver on the
  same audio. While groups come, the receiver card shows the SuperHAMDRM receiver:
  mode, guard, the threshold of the mode, and an LDPC + BCH stage. *Receiving*
  shows the newest blocks (good or lost), the file progress and the button "Ask
  for N more blocks", which sends a request in the mode and guard of the file.
- **Engine.** `Command::SendSuperFiles`, `SendSuperMore`, `SendSuperRequest`;
  `View::superrx` and `View::super_sent`; `TxJob::super_groups`.

Checked: an engine test sends a file through the job and the receiver (mode 6,
guard 1/8). The window received a recording of that signal with noise at 7.6 dB
unattended (`--super 6` shows the card in such a run) and saved the same file.
The send path and the repeat are checked on a sound-card loop (VB-Audio cable A,
no noise) with two engines, `cargo run --release -p hamdrm-engine --example
super_loop`: A sends and stops at half of the blocks, B asks for more, A gets the
request and sends that number, B saves a file equal to the one sent. Passed with
mode 3 and guard 1/8, mode 6 and the HamDRM guard, mode 1 and guard 1/16.
Not checked: the buttons themselves by hand (the test sends the same commands),
a radio path, and a diversity (I/Q) input, which has no SuperHAMDRM receiver yet
(step 9).

### Peak reduction (step 11, 2026-12-09)

An OFDM signal has peaks about 10 dB above its mean power. An SSB transmitter is
limited by its peak power, so a lower peak lets the mean power go up.
`hamdrm_core::tx::Clip` is clip and filter (Armstrong 2002) on each OFDM symbol:

1. Clip the complex symbol at a level above the mean power.
2. Go to the frequency domain. Remove all energy outside the carriers. Give the
   pilot and FAC cells their exact values back.
3. Divide the MSC cells by the factor that the clip made them smaller by (if not,
   the receiver, which scales by the pilots, sees QAM points that are too small).
4. Do steps 1 to 3 again, 8 times in all, because the filter lets peaks grow again.

The receiver does not change. The signal stays in its band, and the pilots and the
FAC are exact, so a HamDRM receiver synchronises as before. The MSC cells get a
small error that the code corrects. The magnitude of the complex symbol is the
envelope of the SSB signal, because all carriers are above 0 Hz.

Measured with `papr_sweep` and `fading_sweep` in `tests/superloop.rs` (mode B,
guard 1/8, white noise, peak after a 250 to 2950 Hz sideband filter, 8 passes).
"Peak" is the level that the envelope is above for 1 sample in 10 000. Without the
clip it is 9.4 dB, and the largest sample is about 11 dB.

| Clip level | Peak | Largest | Peak gain |
|---|---|---|---|
| 8 dB | 8.4 dB | 8.8 dB | 1.0 dB |
| 7 dB | 7.6 dB | 8.0 dB | 1.8 dB |
| 6 dB | 6.9 dB | 7.7 dB | 2.5 dB |
| 5 dB | 6.3 dB | 7.3 dB | 3.1 dB |
| 4 dB | 5.9 dB | 7.2 dB | 3.5 dB |
| 3 dB | 5.7 dB | 7.0 dB | 3.7 dB |

Loss at the receiver (the move of the SNR where all blocks decode), in dB; "-" is
no decode in the range of the test, and an empty cell is not measured:

| Mode | 8 dB | 7 dB | 6 dB | 5 dB | 4 dB | 3 dB |
|---|---|---|---|---|---|---|
| 1, QPSK 1/4 | | | | 0.25 | 0.5 | |
| 3, QPSK 1/2 | | 0 | 0 | 0.25 | 0.5 | 1.25 |
| 4, QPSK 3/4 | | | 0 | 0.25 | | |
| 6, 16-QAM 1/2 | | 0.25 | 0.25 | 0.5 | 1.5 | - |
| 8, 16-QAM 3/4 | | 0.25 | 0.75 | 1.75 | - | - |
| 10, 64-QAM 2/3 | 0.25 | 0.5 | 2.5 | - | - | - |
| 11, 64-QAM 3/4 | 0 | 0.75 | | | | |

The levels in use (`SUPER_CLIP_DB`): 5 dB for modes 0 to 3, 6 dB for modes 4 to 6,
7 dB for modes 7 to 10, 8 dB for mode 11. The net gain (peak gain less the loss) is
about 2.8 dB for modes 0 to 3, 2.2 dB for 4 to 6, 1.3 to 1.5 dB for 7 to 10 and
0.9 dB for mode 11. The steps of the loss figures are 0.25 dB. Modes 0, 2, 5, 7
and 9 have the level of a neighbour and are not measured.

The peak reduction is on by default for the SuperHAMDRM modes; the window has the
switch *Peaks: reduce* and the preference `super_clip`. The HamDRM modes do not use
it (`TxConfig::clip` is there). The test `peak_reduction` found that the last frame
of a transmission had equal data cells, which made one peak of 12.9 dB; that frame
now has random QPSK cells.

**Payload scrambler.** The cable loop in mode 10 found a second fault. A request
block is 9 bytes and zero padding, so its code word was almost all zeros and
almost all cells were the same point. The sender did not decode the request
(modes 3 and 6 did decode, with a signal 4 dB too loud). `hamdrm_super::codec` now
does an XOR of the payload with the sequence of the DVB-S2 baseband scrambler
(1 + x¹⁴ + x¹⁵) before the BCH code, and after the decode. This changes the signal
format of all SuperHAMDRM modes. The loop passes in modes 3, 10 and 11.

**The TX button.** The window has a large red TX button below the voice card, and
the switch *TX sends: Files / Voice* (preference `tx_source`). TX sends the file
queue or starts the voice. The button says SEND or TALK as the switch is set; during a
transmission it says STOP.

**The transmit waterfall.** The engine wrote the waterfall rows when it put the
samples into the output buffer (1.5 s). The rows were thus 1.5 s in front of the
sound, they stopped 1.5 s before the end, and they came in steps as large as the
steps in which the sound device takes its data. Each row now waits until its
sound plays (a clock from the first sample of the transmission). The window flags
`--send-after S`, `--output DEVICE` and `--fps` are for tests of this.

**TX to file.** The button *TX to file…* writes the transmission of the queue
into a WAV file (48 kHz, mono, 16 bit) with `Command::ToFile`; nothing goes to the
sound output and nothing is keyed. It works for HamDRM and SuperHAMDRM files, not
for voice. Test flags: `--send-after S --send-to FILE.wav`.

Not checked: fading channels, and a real transmitter. The gain is real only if the
operator sets the drive by the peak (ALC at its start). The audio path of the
radio must not change the phase response much: a steep audio filter makes the
peaks grow again in part.

### Interleaver over groups (step 12, 2026-12-09)

A group is 6.4 s in mode B at 2.5 kHz (12.4 s for BPSK), and a slow fade takes a
large part of it. With a depth of D groups the data cells go through a
convolutional interleaver, as the long interleaver of DRM does over frames (ES 201
980 §7.6): the data cell in slot s of a group goes on the air s mod D groups later.

- The cells of one code block are spread evenly over D groups.
- The 2 spare bits of the group header name the depth: 1 (off), 2, 4 or 8 groups.
  The receiver follows the header; there is no setting.
- The header cells are not delayed, so the lock and the noise figure of each group
  work as before. Each cell keeps the noise figure of the group that it was in on
  the air.
- A transmission ends with D − 1 groups without data. The receiver gives the
  first blocks D − 1 groups after the lock.
- A group that is lost as a whole is a step of the interleaver too: its cells are
  erasures.
- A request is sent with depth 1, because it is short.

Measured with `SUPER_DEPTH=D` and `fading_sweep` (mode B, 2.5 kHz, HamDRM guard,
100 groups; good blocks in percent):

| Channel, mode | SNR | D = 1 | D = 2 | D = 4 | D = 8 |
|---|---|---|---|---|---|
| good, 1 (QPSK 1/4) | 1 dB | 79 | 84 | 93 | 96 |
| | 2 dB | 85 | 94 | 97 | 100 |
| | 4 dB | 98 | 100 | 100 | 100 |
| good, 3 (QPSK 1/2) | 5 dB | 75 | 82 | 86 | 88 |
| | 7 dB | 94 | 95 | 98 | 100 |
| good, 6 (16-QAM 1/2) | 11 dB | 83 | 89 | 96 | 99.5 |
| | 13 dB | 96 | 99 | 100 | 100 |
| good, 10 (64-QAM 3/4) | 20 dB | 74 | 83 | 89 | 93 |
| | 22 dB | 94 | 98 | 100 | 100 |
| | 24 dB | 98 | 100 | 100 | 100 |
| poor, 3 | 3 dB | 33 | 37 | 23 | 8 |
| | 5 dB | 95 | 100 | 100 | 100 |
| poor, 6 | 9 dB | 63 | 65 | 77 | 81 |
| | 11 dB | 98.5 | 100 | 100 | 100 |

The SNR for all blocks good goes down by 2 to 4 dB on the good channel (slow
fading) with D = 4 and by 1 to 2 dB on the poor channel. Below the threshold of
the code a deep interleaver gives fewer blocks (poor, mode 3, 3 dB): without it
some groups come in a good moment. The fountain code makes use of such blocks, so
for a signal below the threshold, depth 1 and more repair blocks can be better.

The window has *Interleave: off / 13 s / 26 s / 51 s* (the span for the mode and
layout); the default is 2 groups (preference `super_depth`). The cable loop passes
with mode 3 depth 4, mode 10 depth 2 and mode 0 depth 2.

Not checked: a radio path, and the moderate channel with fine SNR steps.

### SuperTEST: pilot message and BPSK FAC (2026-12-09)

A test of Rory's ideas: slow BPSK data on frequency pilots, as the TPS carriers
of DVB-T, and a FAC in BPSK. The window has the transmit choice *SuperTEST* and
a third constellation, *TEST*. Only DecHAMDRM reads these signals.

**The message on the pilots** (`hamdrm_core::testcarrier`)

- **The carriers** are the first and the last frequency pilot (725 Hz and
  1850 Hz in the audio). The middle one (1475 Hz) stays a plain tone. The two
  carriers have the same symbol; the receiver adds them.
- **The tones stay.** The frequency search (ours and that of EasyDRF, which we
  ported) needs three tones of about the same power, so pure BPSK is not possible
  there. The pilot cell P becomes P·(1 + j·0.7·a), a = ±1: the tone as before,
  and the BPSK symbol at 90° to it with half the power of the tone.
- **The power of the BPSK part comes out of the data cells.** With the full
  power of the tone, the blocks needed about 0.3 dB more. With half the power
  the cost is about 0.1 dB.
- **One bit is two OFDM symbols** in Manchester code, so the BPSK part has no
  mean: 18.75 bit/s with the HamDRM guard of modes A and B.
- **A message is 30 bits** (1.6 s): Barker code of 13 bits, mode (4 bits),
  interleaver depth (2 bits), the frame of the group in which the message starts
  (6 bits), CRC-5.
- **The receiver** uses the mean of the last 8 symbols of each carrier as the
  phase reference. It needs no channel estimate and no frame synchronisation.
  When it has the message, it takes the BPSK part out of the cells, so the
  stages after it get plain pilots.
- **The message finds the groups** (`GroupDecoder::sync`,
  `SuperReceiver::test_lock`): it gives the mode, the interleaver depth and the
  place of a frame in the group. It replaces a group lock at another place only
  after a bad header.

**The FAC in BPSK** (`hamdrm_core::testfac`)

- BPSK in the 45 FAC cells has room for 45 coded bits, and the HamDRM FAC has
  48 bits. So the block is smaller: 20 bits in a linear (45, 20) code.
- Content: frame in a cycle of 10 (4 bits), spectrum occupancy (1 bit), 7 bits
  (frames 0 to 8: one character of the label; frame 9: mode and interleaver
  depth), CRC-8.
- The decoder compares the cells with all 2²⁰ code words.
- The gain comes from the smaller block and this decoder. BPSK as such gives
  nothing (a 4-QAM cell is two BPSK cells), and a rotation by π/4 gives nothing
  in OFDM. The cells are ±1 on the real axis.
- The receiver reads the BPSK FAC only while it has the message on the pilots.
  Thus the first FACs of a transmission (about 3 s) are lost.

**Measured** with `test_carrier_sweep` (mode B, 2.5 kHz, white noise, 30 groups):

| Mode | SNR | Blocks, SuperTEST | Blocks, SuperHAMDRM | Messages | FAC BPSK | FAC 4-QAM |
|---|---|---|---|---|---|---|
| 1 | -2.5 dB | 0/30 | 1/30 | 22 % | 63 % | 0 % |
| 1 | -2.0 dB | 16/30 | 27/30 | 44 % | 70 % | 1 % |
| 1 | -1.5 dB | 24/30 | 28/30 | 48 % | 80 % | 1 % |
| 1 | -1.0 dB | 28/30 | 30/30 | 67 % | 86 % | 1 % |
| 1 | 0 dB | 30/30 | 30/30 | 77 % | 96 % | 4 % |
| 1 | 2 dB | 30/30 | 30/30 | 99 % | 98 % | 45 % |
| 3 | 2 dB | 30/30 | 30/30 | 98 % | 98 % | 44 % |
| 3 | 4 dB | 30/30 | 30/30 | 100 % | 98 % | 94 % |

- The BPSK FAC works about 5 dB lower than the 4-QAM FAC. The 2 % that it does
  not reach are the FACs at the start.
- The message lock changes no block count: the group header locks at a lower
  SNR than the message.
- The slowest modes lose 0.2 to 0.3 dB at their limit.
- HF channels, mode 3: blocks 13/20 against 13/20 (good, 4 dB), 12/20 against
  13/20 (poor, 4 dB), equal at 8 dB. Messages 59 to 95 %. BPSK FAC 89 to 96 %,
  4-QAM FAC 48 to 86 %.

Limits: the tones must be continuous (a guard interval that gives a phase step
at each frame start is not possible). Not checked: mode E, a radio path, and
EasyDRF, EasyPal and QSSTV with this signal.

**TX level.** The window has a *TX level* slider below the TX button (0 to
-30 dB). The engine applies it to the sound at the output (`Command::TxLevel`),
so it also changes a transmission in progress; the sound that is in the output
buffer (up to 1.5 s) keeps the old level.

### Mode change during a transmission (2026-12-09)

- **File layer.** The fountain symbol is now 125 bytes (250 or 375 for large
  files) in all modes, and a block carries 3 to 13 of them
  (`docs/spec/superfile.md`). Before, the symbol size came from the code rate,
  so a file was bound to one rate. The largest file is now 1.5 MB in all modes.
  A repeat can use any mode.
- **Transmitter.** `SuperTransmitter::set_mode` changes the mode between two
  groups; with an interleaver it first sends `depth - 1` groups in the old mode.
  The engine has `Command::SuperMode`; a click on a row of the mode table sends
  it during a transmission. The job keeps the bytes that are still to send.
- **Receiver.** The group decoder follows the header. For a change of the group
  length (BPSK modes: 31 frames, others: 16) it tests a header of the other
  length at the place where the last group ended.
- Test `super_job_carries_a_file`: one file with the modes 6, 9 and 0.
- The guard interval, the bandwidth and the OFDM mode cannot change without a
  break: they change the symbol length or the carrier layout.

Other changes of this date:

- The window shows the SuperHAMDRM receiver from the first FAC or SuperTEST
  message that names a mode. Before, it showed the HamDRM receiver until the
  first group decoded: "4-QAM", from the FAC for legacy receivers.
- *Reset* button below the receiver card (`Command::ResetRx`).
- Waterfall text: our own renderer (`wftext::render`). Filled letters, edges made
  smooth with the Scale2x rule, 16 rows of 200 ms: 3.2 s for all texts (EasyDRF's
  way took up to 17 s and gave lines 23 Hz apart).

### Guard interval change during a transmission (2026-12-09)

- **Without help the receiver is slow.** Measured: after a change of the guard
  interval it kept the old timing for 7 s, and a new lock took 15 s or more.
- **So the transmitter announces the change in the FAC** (`Fac::guard_note`). The
  last two frames of a group and one more frame without data have the frame
  identities 0, 1, 2 (the countdown) and the code of the new guard interval in
  the protection bit and the packet id, which a SuperHAMDRM signal does not
  use. The BPSK FAC of SuperTEST has the frame numbers 13, 14, 15 for this.
- **The receiver changes at the same frame** (`Receiver::switch_guard`): it keeps
  the frequency, the clock and the frame timing, and starts a symbol chain for
  the new guard with the frame position known. Event
  `ReceiverEvent::GuardChanged`.
- **The interleaver over groups continues**, because the number of data cells in
  a frame does not depend on the guard interval.
- Test `guard_change`: three changes (1/4 to 1/8 to 1/4 to 1/16) in one
  transmission, with and without interleaver, and with SuperTEST at 6 dB. No
  block is lost.
- One good FAC of the first two announcement frames is necessary. Without it,
  or with only the last one, the receiver starts a new search.
- `Command::SuperGuard`; the *Guard* slider sends it during a transmission. The
  change occurs after the group that starts next.
- **Mode shown from the FAC.** The window shows a new mode when two FACs in a
  row name it, and not at the end of the group.
- The bandwidth and the OFDM mode (A, B, E) still cannot change without a break.

### TUNE in SuperTEST (2026-12-09)

- With SuperTEST selected, *Tune* sends three continuous tones at the frequency
  pilots. In each OFDM symbol period of the selected guard interval the first
  and the last tone carry the SuperTEST message (mode, depth, frame offset 0),
  as in a transmission (`testcarrier::TuneSignal`). With HamDRM or SuperHAMDRM
  it sends the three plain tones of EasyDRF.
- The OFDM receiver finds no symbol timing on three carriers. The message has
  its own reader, `testcarrier::TuneReader`, which gets all input samples:
  - Each tone: a Hann window of 256 samples, one value in 32 samples.
  - The middle tone, as a mean over 22 ms, is the phase reference. A frequency
    error thus has no effect.
  - The reader tries each symbol length of the modes and guard intervals, and
    each timing. It takes the pair with the largest message part.
  - It adds the copies of the message in 5.2 s, then looks for the Barker code
    and the CRC. The first message needs the same result in two tries (0.4 s
    apart).
- The window shows the result in the TEST diagram, and the log has one line.
  `ReceiverEvent::Tune`.
- Test `test_tune`: modes A, B, E with four guard intervals, to 0 dB, with
  9 Hz of frequency offset. The message comes 3 s after the start. Plain tones
  and noise give no message.
- **Filter on the message.** With sharp steps between the symbols, the message
  had sidebands over the whole band. The message now goes through a Hann filter
  of one symbol, so a step is smooth over a half symbol on each side. The
  sidebands stay in about 75 Hz of each tone (mode B). The centre of a symbol
  keeps its full value; the reader still gets all messages at 0 dB.
- On a tune signal the receiver now waits and starts no timing search (see
  *Start of a transmission*), so there is no false lock.

### Callsign in the pilot message (2026-12-09)

- Each second pilot message carries one character of the callsign in place of
  the mode: the mode bits 11 (the modes 12 to 15 do not exist), 4 bits for the
  number of the character, 6 bits for the character (A to Z, 0 to 9, `/`, `-`,
  and an end mark). The format is in `testcarrier.rs`.
- A callsign of 6 characters needs 14 messages: 22 s in mode B.
- The mode message, which also gives the group timing, now comes each 3.2 s and
  not each 1.6 s.
- Both readers collect the characters (`TestState::call_text`), and the window
  shows the callsign below the mode. It is green when it is complete.
- The tune reader adds only the copies of the mode message; it reads each
  character one time.
- Tests: `test_carrier` (a transmission) and `test_tune` (the tune signal, to
  0 dB) get the complete callsign.

### Start of a transmission: tune, then frames without data (2026-12-09)

- Each SuperHAMDRM and SuperTEST transmission starts with one second of the
  three frequency pilots alone, then 3 frames with pilots and FAC and no data,
  then the first group (`SuperTransmitter::push_start`). In SuperTEST the tune
  has the pilot message.
- **The receiver waits on tones.** A tune before the data first made the result
  worse: the timing search took a wrong lock on the tones. The tune reader now
  compares the power between the tones with the power at the tones
  (`TuneReader::fill`: 0.3 for a tune at 0 dB, 0.8 or more for OFDM). While it
  sees tones alone, the receiver keeps the frequency and starts no timing
  search. A plain TUNE thus gives no false lock now.
- Measured (test `lead_in_sweep`, mode B, white noise, mode 1 = QPSK 1/4, blocks
  of the first group that decode):

  | SNR | no start | 1 s tune | 3 frames | 1 s tune + 3 frames |
  |---|---|---|---|---|
  | −2 dB | 0 of 24 | 0 of 24 | 3 of 24 | 19 of 24 |
  | −1 dB | 7 of 24 | 22 of 24 | 17 of 24 | 24 of 24 |

  At 0 dB and above all variants get the first group.
- **The decision must be safe on a real channel.** In an acoustic test (speaker
  to microphone) the receiver waited without end on an OFDM signal: the
  channel had a dip at 1100 Hz, one of the two places of the measurement. Now
  there are four places (750, 1875, 2062.5, 2250 Hz above the DC carrier) and
  the strongest one counts; the wait is 4 s at most; and the timing search
  starts new after the wait, without the samples of the tones. With a second
  path of 0.9 times the level (dips at 1091 Hz, or 2182 Hz, or 686 and
  2057 Hz) all first groups decode at 15 dB.
- The start adds 2.2 s to a transmission in mode B.

### Band-pass filter on the transmit signal (2026-12-09)

- An OFDM symbol has a sharp start and end, so the signal has sidebands that
  fall slowly: −16 dB at 120 Hz outside the band, −30 dB at 1500 Hz.
- All OFDM transmit jobs (HamDRM files, voice, SuperHAMDRM, SuperTEST) now go
  through `tx::BandFilter`: a linear-phase FIR with a Kaiser window, flat to one
  carrier outside the band, then 60 dB down after 50 Hz. Measured: −62 dB at
  120 Hz outside, below −100 dB at 600 Hz.
- In the band the filter is a plain delay of 35 ms. The MER of a clean signal
  with peak reduction stays near 14.7 dB (14.5 dB without the filter).
- Tune and waterfall text do not go through the filter.
- The receiver has no such filter of its own for this purpose; this is a
  transmit change only.

### The 4 kHz layout (2026-12-09)

For paths that pass audio to 4.4 kHz (the audio of an AM or FM transmitter).
SuperHAMDRM and SuperTEST only: a HamDRM FAC cannot say it.

- `Bandwidth::Four`: the same carrier spacing, DC carrier, pilots and FAC cells.
  The carriers go on to 94 (mode A), 85 (B) and 53 (E): 3917, 3984 and 3975 Hz
  above the DC carrier. With the DC carrier at 350 Hz the signal is from 400 Hz
  to 4.3 kHz.
- A fourth frequency pilot at 3375 Hz above DC (3725 Hz in the audio; carrier 81,
  72, 45). It is a plain tone, also in the tune signal. The SuperTEST message
  stays on the 725 Hz and 1850 Hz carriers.
- The FAC says the layout with bit `0x10` of the SuperHAMDRM extension byte; its
  spectrum occupancy bit says 2.5 kHz. The mode numbers are thus 0 to 15. The
  BPSK FAC of SuperTEST says it with another CRC (`testfac::FOUR_CRC`).
- The receiver does not wait for the FAC: the frequency search looks at the
  fourth pilot and starts with the 4 kHz carriers when it is there. The FAC
  corrects a wrong start. Without this the frames before the first good FAC
  were lost (the groups are shorter: 9 frames in place of 16 in mode B).
- A frame has about 1.8 times the MSC cells (mode A: 1202 in place of 704,
  B: 940 in place of 530, E: 684 in place of 369), so a group has fewer frames. Mode B, guard 1/4: 427 bit/s (mode 0) to 10 960 bit/s
  (mode 11); mode 6 gives 3907 bit/s.
- SNR: the reference stays 2.5 kHz. The same level of each carrier gives 2.2 dB
  more SNR in mode B, so each threshold is 2.2 dB higher (`threshold_db`). Mode 3
  passed at 5 dB (computed: 4.2 dB). The other thresholds are not measured.
- The time synchronisation still uses the band to 2.75 kHz only.
- The transmit band-pass filter follows the layout.
- Not tested: a real AM path, the diversity receiver, and fading channels.

### Compression of SuperHAMDRM files (2026-12-09)

- The file layer of SuperHAMDRM compresses a file before the fountain code:
  LZMA2 and PPMd (variant I, five model orders), and it keeps the smallest
  result. The module is `hamdrm-data/src/compress.rs`, from DecDSSS.
- A file that does not get smaller goes plain. The format is in
  `docs/spec/superfile.md`, section 2.1.
- The first 60 000 bytes of this document go as 17 838 bytes (PPMd): 199 s in
  place of about 600 s in mode 3. The received file was equal.
- The window shows the two sizes in the queue. The engine log names the method.
- HamDRM transmissions do not change: EasyPal and EasyDRF must read them.
- A receiver of version 0.3.0 or older cannot read a compressed file.
- A picture that gets smaller is compressed too (a test JPEG of 6680 bytes went
  as 4684 bytes).

### Radiogram pages: statistics, `.rnei` files and carousels (2026-12-14)

A port of the RNEI work of DecDSSS. The detail is in `docs/RXSTATS.md`. Rory's
decisions:

- One `.rnei` format for both programs (`RNEI 2` with a `modem` line). Each program
  refuses the file of the other modem with a message.
- A new DecHAMDRM `.rnei` file starts with SuperHAMDRM mode 3 on the 4 kHz layout.
- The carousel order is that of DecDSSS: pass 1 of all files, then pass 2.
- The window: a *Report* tab in the middle and a *Carousel* transmit kind (picked
  from five mockups).
- The RNEI maker is a separate program for both modems, in its own repository
  (RNEI-Maker), with optional AVIF and WebP pictures fitted to an air time.

The SuperHAMDRM file receiver keeps up to 16 transfers in progress. Thus pass 2 of a
file adds its blocks to those of pass 1, also when other files came between them.

## Open items

- A recording of a real EasyPal (or QSSTV) transmission for RX interop.
- EasyDRF's Speex voice mode and the text message in voice frames.
- A BSR request that is repeated on air is reported once per copy.
- Receiver status after the signal ends keeps the last figures (MER from noise-only
  symbols); show "signal lost" instead.
- Diversity: one common synchronisation for all branches; automatic search for the
  AM carrier; live I/Q from two devices at the same time.
