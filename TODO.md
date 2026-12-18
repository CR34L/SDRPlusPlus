# Open items (as of 2026-12-17)

State: branch `feature/tetra-multi-instance-ui`. Everything listed under "Done" in the
commits is installed in `SDR++.app` and loads, but most new decoders were only tested
with synthetic signals, not on air.

## Verify on real signals / in the GUI
- [ ] digital_voice_decoder (DMR/dPMR/NXDN/P25): first real transmissions. Test vectors
      were self-generated (same agent wrote encoder and decoder); check P25 RS order,
      NXDN puncturing, dPMR CCH layout against real traffic.
- [ ] The 4FSK 4800 Bd bursts on 467.306 MHz (labelled "P25 Phase 1 (C4FM)" by the
      classifier): run Identify with a digital_voice_decoder instance loaded.
- [ ] ISM decoder: VFO, menu, tune buttons and the rtl_433 restart on frequency changes
      inside SDR++.
- [ ] APRS decoder on 144.800 MHz; POCSAG on a real pager channel.
- [ ] TETRA probe interface: MCC/MNC/CC detail path never saw a CRC pass in tests.
- [ ] Signal Analysis UI: waterfall box clicks, captures/on-air list context menus,
      Identify panel, settle progress, restore of decoder VFOs.
- [ ] Auto Lock: enable on a VFO, check catching of short pulses, AFC, hold time,
      that several VFOs never pick the same signal.
- [ ] Frequency display right click -> "Save as bookmark".
- [ ] Control bar: radio "More..." popup, squelch Set, volume/mute per VFO.

## Known gaps / follow-ups
- [ ] Auto-lock has no suspend API: Identify can't pause it while probing a VFO
      (add `autolock::suspend(vfo, bool)` in core/src/gui/auto_lock.h and use it in
      signal_analysis/src/identify.h).
- [ ] Control bar: only the radio module registers own controls. Add decoder controls
      (DMR mode selector, TETRA status, ISM tune buttons, POCSAG baud) via
      `gui::controlBar.registerControls`.
- [ ] digital_voice_decoder: dPMR "version != 0" is treated as encrypted (may mute some
      clear calls); only the first active DMR timeslot is played (no slot selector);
      no P25 CQPSK/LSM, no trunking control channels, no talker alias; probe SET_MODE
      changes VFO bandwidth without the GUI lock.
- [ ] POCSAG: no automatic baud detection; numeric/alpha guess for functions 1/2;
      ±4.5 kHz deviation fixed. FLEX is still a stub (not selectable).
- [ ] APRS: no single-bit error repair; third-party inner packet positions not in the
      station list.
- [ ] ISM: probe settle time 15 s may miss sensors with 30-60 s intervals; RSSI/SNR are
      uncalibrated; rtl_433 path not configurable in the menu.
- [ ] Classifier: GMSK at 10 dB often called analog FM; 8PSK at 10 dB half "unknown";
      16APSK reported as 16QAM; analog FM with steady tones may look like 4FSK; LoRa and
      most system-table entries untested on recordings.
- [ ] Identify advances only from waterfall input / visible panels (pauses when the
      waterfall is locked and no panel is shown).
- [ ] TETRA: remove or quieten the `TETRA_STATS` debug log (every 5 s).
- [ ] TETRA probe framesOk counts only SYNC and NORM_2 bursts (library hides NORM_1 CRC).
- [ ] First SDR++ start after re-signing a dylib is slow (macOS assessment); harmless.
- [ ] `extras/bundle_install.sh` is in the ignored `extras/` folder; move to `tools/` if
      it should be versioned. `make_macos_bundle.sh` does not copy `libmbe.1.dylib`
      into Frameworks yet (bundle_install.sh does).

## Project rules (reminder)
- Clear (unencrypted) traffic only; never touch `decoder_modules/tetra_demodulator/src/decoder/src/crypto/`;
  no decryption, no key recovery; show encryption only.
- §89 TKG: don't record/share third-party contents; probe/identify results carry metadata only.
