# CLAUDE.md – SDR++ (Markos Fork, macOS / Apple Silicon)

## Kontext
Privates Hobbyprojekt von Marko. Fork von SDR++ (`origin` = github.com/CR34L/SDRPlusPlus) mit
eigenen Modulen und Anpassungen (Menü-Tabs, Radio, APT/Meteor/Sat-Module, TETRA).
Prosa mit Marko auf **Deutsch**, Code/Kommentare/Commits auf **Englisch**.

## Verzeichnisse
- `build/` – CMake-Build (nicht committen).
- `SDR++.app/` – das App-Bundle, aus dem Marko SDR++ startet. Module liegen in
  `Contents/Plugins`, Libraries (inkl. `libsdrpp_core.dylib`, volk, portaudio …) in
  `Contents/Frameworks`. Bundle-Skript: `make_macos_bundle.sh`.
- `extras/` (in `.gitignore`, nicht Teil des Forks):
  - `extras/tetra-kit/` – separater TETRA-Decoder (larryth/tetra-kit) mit lokalen Änderungen.
  - `extras/install-tetra-codec/` – ETSI-Codec-Installer (sq5bpf).
  - `extras/plugin-backup/` – Sicherungen ersetzter Bundle-dylibs.
  - `extras/archive/` – Archive: das frühere eigenständige Plugin-Repo
    `sdrpp-tetra-demodulator` (inkl. `.git`, Branch `macos-build-audio-fixes`) und der alte
    Installationsort `~/.local/lib/sdrpp`.
- SDR++-Konfiguration: `~/Library/Application Support/sdrpp/` (nicht verschieben).
- Recorder-Standardordner: `~/Music/sdr++/recordings` (fest im Recorder-Modul).

## Bauen und ins Bundle bringen
```sh
make -C build -j            # alles
make -C build <target> -j   # z. B. tetra_demodulator, audio_sink
```
Ein gebautes Modul ins Bundle kopieren und umlinken wie die vorhandenen Plugins:
Homebrew-Pfade (`/opt/homebrew/opt/...`) per `install_name_tool -change` auf `@rpath/...`,
alle LC_RPATH entfernen, `@loader_path/../Frameworks` hinzufügen, `codesign --force -s -`.
Vorher die alte dylib nach `extras/plugin-backup/` sichern. Neue Module nur gegen einen Core
mit denselben Exporten wie `SDR++.app/Contents/Frameworks/libsdrpp_core.dylib`.

**Nach jeder Änderung im Bundle SDR++ neu starten** (erst normal beenden, damit die Konfig
gespeichert wird: `osascript -e 'tell application id "oorg.sdrpp.sdrpp" to quit'`, dann
`open SDR++.app`).

## Bekannte Fallen
- `sink_modules/portaudio_sink` wird als `audio_sink.dylib` gebaut und ist der Sink „Audio“.
  CoreAudio bedient alle Streams eines Geräts aus **einem** IO-Thread: Der Callback darf nie
  blockieren (sonst Deadlock bei zwei Streams, z. B. Radio + TETRA). Gefixt auf Branch
  `fix/portaudio-nonblocking-callback`.
- DSP-Blöcke dürfen den IQ-Splitter nicht zurückstauen: Ein hängender Verbraucher eines VFOs
  stoppt alle VFOs.

## TETRA-Demodulator (`decoder_modules/tetra_demodulator`)
Basierend auf cropinghigh/sdrpp-tetra-demodulator. Kette: VFO → π/4-DQPSK-Demod →
Symbol-Extractor → Bit-Unpacker → osmo-tetra-Decoder (`src/dsp/osmotetra_dec.h`, ACELP-Codec)
→ Ringpuffer/Feeder-Thread → Resampler 8 kHz → Mono→Stereo → SDR++-Audio-Stream.
Die GUI (Zusammenfassung + aufklappbare Details) steht komplett im Menü, kein eigenes Fenster.

### Einsatzrahmen (nicht verhandelbar)
- Nur **unverschlüsselter** Verkehr („clear“-Netze). Marko hat Afu-Lizenz.
- **Nicht anfassen/erweitern:** `src/decoder/src/crypto/` (tea1/2/3, taa1). Keine
  Schlüsselrückgewinnung, kein Brute-Force, nichts, um verschlüsselten Verkehr hörbar zu machen.
  Verschlüsselung höchstens anzeigen.
- §89 TKG: fremde Inhalte nicht mitschneiden/weitergeben/verwerten.

### Mögliche Verbesserungen (nur auf Marko-Wunsch, je eigener Commit)
- Stations-/Rufliste (SSI, letzte Aktivität), Klick → VFO/Info.
- Klartext-/Verschlüsselt-Indikator pro Ruf (nur anzeigen).
- Squelch zwischen Rufen.
- Mehrere Downlink-Träger gleichzeitig (Rufe laufen oft auf Zusatzträgern der Zelle).
