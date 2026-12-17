# SDR++ by Alexandre Rouma – CR34L Build for MacOS Silicon

> This is a personal fork of [SDR++](https://github.com/AlexandreRouma/SDRPlusPlus) by Alexandre Rouma,
> tuned for an RTL-SDR stick on macOS (Apple Silicon), with a band scanner.
> All credit for SDR++ goes to its authors; the original README follows below.
> [Deutsche Version weiter unten](#deutsch).

## What's different (English)

### Band scanner (Scanner menu, shown by default)
<img src="wiki/scanner.png" width="100%">

- **Band**: pick one of the built-in bands or a custom range. The bands are the same as in
  the CR34L UV-K5 firmware, limited to what an RTL-SDR receives: 11m CB, 10m, 6m, 4m, BOS 4m,
  FM broadcast, NAV, AIR (8.33 kHz raster), Weather SAT, 2m, Freenet, Marine, BOS 2m, MIL air,
  TETRA, 70cm, PMR446, SRD 868, 23cm. A band sets range, channel raster, mode and bandwidth
  (AM / NFM / WFM). A band narrower than the receiver bandwidth (e.g. CB) is centred and zoomed
  in to fill the display; wider bands are scanned window by window.
- **Play** scans the band you are tuned to right now, starts the RTL-SDR if it isn't running,
  and sets the level from the band's noise floor (+10 dB).
- **Level = squelch**: while scanning and when stopped, the level decides what you hear. Below it the audio is
  muted, above it the signal opens. A live readout shows signal, noise and OPEN/muted. **Noise** (behind the slider) takes the noise on the tuned
  channel as the level (+3 dB).
- **Catches every new conversation**: the scanner watches every channel in view, not only the
  one it is on. *Minimum time per signal* (default 5 s): it stays at least this long. After that, a
  new transmission anywhere in view takes over at once; otherwise it scans on as soon as the signal
  has ended plus *Wait after the signal ends* (default 3 s, so the answer is heard too).
- **Ignore steady signals after** (default 60 s): a channel on air longer than this without a pause
  (carrier, beacon, interference) is skipped until it goes quiet. 0 = off.
- A signal just left is skipped until the next pass.
- **Radar icon** in the menu header: still when idle, a rotating sweep while scanning, plus a
  pulse ring while on a signal.
- **Stop** stays on what you heard: if the scan moved on in the last 5 s, it tunes back there.
  Tuning by hand (click in the waterfall, frequency display, mouse wheel) also stops the scan.
- Big player-style buttons: `<<` | play / stop | `>>`.
- **Activity**: every frequency a signal was found on, with hits and time; click to tune there.
  **Scan list** scans only these frequencies, so the list can be refined pass by pass.
  Right click: Tune here, *Save to Frequency Manager* (into a list named after the band,
  with mode and bandwidth), Copy frequency, Block frequency, Remove.
- **Record transmissions**: records every received transmission with the Recorder.
- While receiving: **Block** (red) and **Save** (green, into the band's list in the Frequency
  Manager) in one row; stopped, **Save** stores the tuned frequency.
- **Blocked**: frequencies to skip (constant carriers, interference); saved, editable. The spectrum
  marks them with a red *blocked* badge, and the signal just left with a grey *skipped* badge.
- Settings, blocklist and band are saved in `scanner_config.json`.

### Auto Tune (menu "Auto Tune", checkbox in the control bar)
- Tunes a VFO to every new transmission in the spectrum window and stays there for at least the
  minimum time. Made for voice on open bands (amateur radio, PMR, airband): every new conversation
  is caught. Steady signals (carriers, beacons, and anything already on air when it starts) are
  ignored; VFOs never share a signal.
- **Trigger level** in dB over the noise, with **Auto**: measures the noise now and sets the level
  just above its peaks. A live line shows "Noise now X dB -> tunes to signals above Y dB".
- **Minimum time per signal**, **Wait after the signal ends**, **Ignore steady signals after**,
  **Signal width** (from / to in kHz; narrower spikes and wider noise or data are skipped).
  *More*: AFC (follow the signal) and rounding to a channel raster.
- Shown everywhere: animated radar icon in the menu header, *TUNED* / *AUTO* badge on the VFO,
  state in the status bar.
- **Scanner and Auto Tune together**: while the scanner runs it owns the VFO; Auto Tune pauses
  ("paused, Scanner is scanning") and goes on by itself when the scanner stops.
- Settings are saved per VFO.

### Signal Analysis (module "Signal Analysis")

<img src="wiki/signal_analysis.png" width="100%">

<img src="wiki/signal_analysis_captures.png" width="320" align="right">

- Guesses the modulation of the signal on the selected VFO from the spectrum (occupied
  bandwidth, carrier, position): NFM, WFM, AM, USB/LSB, CW. A rule of thumb, not a decoder.
- Quick select buttons for the demodulator: blue = in use, green = suggestion. A click switches
  and remembers the demodulator for this frequency; it comes back whenever you or the scanner
  tune there, and the previous one when you leave. The scanner's Activity list shows it.
- **Digital signals**: from the IQ samples of the signal it finds the modulation (2FSK, 4FSK,
  GMSK/MSK, BPSK, QPSK, pi/4-DQPSK, 8PSK, PSK/QAM, OFDM, chirp, OOK), the symbol rate, the FSK
  deviation and bursts, and names the systems that match: DMR, P25, NXDN, YSF, M17, dPMR,
  D-STAR, TETRA, TETRAPOL, POCSAG, FLEX, AIS, ACARS, VDL2, GSM, DAB, DVB-T, LTE, LoRa,
  Meteor LRPT, radiosondes, wireless M-Bus, ADS-B, ISM remotes and more. It needs about 12 dB
  above the noise. Hover the result for the raw features. Rules of thumb: it narrows a signal
  down, it doesn't decode it.
- **Burst recorder**: keeps the last seconds of the whole received band in memory and cuts out
  every signal that appears anywhere, with its beginning, without tuning first. Each capture is
  classified, saved as cf32 (signal at 0 Hz, rate in the file name) and run through
  [rtl_433](https://github.com/merbanan/rtl_433) if installed (`brew install rtl_433`): 250+
  device protocols (weather sensors, remotes, meters...) are decoded, unknown ones get a pulse
  analysis with bit codes. The "Captures" window lists them; per capture: decoded values,
  modulation, bits, amplitude and frequency over time, rtl_433's pulse analysis, tune here,
  ignore, show file. Triangles in the spectrum mark recent captures. Trigger (dB above the
  noise of each frequency) and merge distance are adjustable; carriers that stay on are
  recorded once and then fade into the noise estimate.
  On/off signals get a pulse check: coded transmissions use a few pulse lengths, interference
  and broken packets don't ("Random pulses ... no data"). **Own decoders**: for a signal
  rtl_433 doesn't know, it measures the pulses and suggests a flex decoder; give it a name and
  "Create decoder" - from then on every capture of that sender is decoded into bits under that
  name (list and delete under "Own decoders"). A decoder can also carry
  **fields**: in the field editor below the bits you name what the bits mean (id, button,
  temperature, ...) with start, length, type (uint/int/bool/hex), scale, offset and unit,
  optionally gated by a prefix and a minimum length; a live preview shows the result on the
  selected capture, and from then on every matching burst is shown as readable values.
  **Listen** plays a capture demodulated as NFM, AM or WFM, at 1x, 0.5x or 0.25x speed and
  repeated up to ~3 s, to hear whether it is data tones, digital voice or speech.

### TETRA decoder (module "TETRA Demodulator")
- Built in from [sdrpp-tetra-demodulator](https://github.com/cropinghigh/sdrpp-tetra-demodulator) by
  cropinghigh (GPL-3.0, based on osmo-tetra). Put its VFO on a TETRA carrier.
- The **TETRA** window shows everything the decoder knows: network (MCC/country, MNC, colour code),
  **encryption yes/no**, cell DL/UL frequency and usage, constellation, signal quality, frame
  numbers, timeslots, access codes and cell flags. Voice of networks in clear mode is played.
- No keys are loaded: encrypted traffic stays encrypted.
- Note: in Germany listening to radio traffic not meant for you is prohibited (§ 5 TDDDG), even
  if it is not encrypted.
- The ETSI TETRA speech codec is not part of this repository; `build-mac.sh` downloads it from
  etsi.org, checks it and applies the patches.

### Satellite imagery viewer (module "Satellite Imagery")
- A small viewer for ready-made **public weather-satellite images** — whole-earth views and
  cloud cover. It does not receive anything; it downloads the latest public picture over the
  internet (needs `curl`, present on macOS/Linux and Windows 10+) and shows it.
- Sources: GOES-East / GOES-West full disk (GeoColor and clean IR), GOES-East CONUS (USA),
  Himawari full disk (Asia/Pacific), and a whole-earth true-colour image from NASA Worldview.
- Pick a source, press **Load / Refresh**, or turn on **Auto refresh** with an interval. The
  image opens in its own window. All sources are public and need no login.

### Meteor-M LRPT (module "Meteor Demodulator")
- For the Russian **Meteor-M** satellites (137 MHz, LRPT, QPSK at 72000 symbols/s). Put the
  "Meteor Demodulator" VFO on the signal during a pass (use the Satellite Predictor for the
  times), press **Record**, and it writes the soft symbols to a `.s` file in the chosen folder.
- Turn that `.s` file into a picture with an **LRPT decoder** such as
  [SatDump](https://github.com/SatDump/SatDump) or `meteor_decode`. The full in-app
  LRPT-to-image chain (Viterbi, CCSDS framing, Reed-Solomon, image decompression) is a large
  separate project and is intentionally left to those tools.
- For the easier, fully in-app path, use the NOAA APT decoder below instead.

### NOAA APT decoder (module "APT Decoder")
- Decodes the classic **NOAA 137 MHz APT** weather image live during a pass. Put the
  "APT Decoder" VFO on the satellite (use the Satellite Predictor to catch a pass),
  open **Show image**, and the picture builds up line by line.
- It FM-demodulates the signal, recovers the 2400 Hz subcarrier, syncs on the line
  pulses and assembles the two-channel image (visible | telemetry | infrared) with
  adaptive contrast. **Save PNG** writes the picture out.
- The decoder core was validated offline against a real NOAA pass recording.

### Satellite pass predictor (module "Satellite Predictor")
- Tells you **when the weather satellites are overhead** so you can catch an APT/LRPT pass.
  Loads TLEs from Celestrak (needs `curl`) and propagates them with an in-tree SGP4
  implementation, verified against the python `sgp4` library and `skyfield`.
- Enter your location (lat/lon/alt) once. The table then shows, per satellite
  (NOAA 15/18/19, Meteor-M2 3/4, ISS): whether it is **up now** (green, with live
  elevation, direction and Doppler), or the **next pass** (countdown, clock time, rise→set
  direction) and the **maximum elevation** (higher = better pass).
- **Tune** jumps the radio to that satellite's downlink frequency.
- TLEs are cached and auto-refreshed; press **Refresh TLEs** to force an update.

### RTL-SDR and general
- **Volume and squelch stand out**: the volume slider fills up to its value and shows the percentage.
  The squelch slider shows the live signal level inside it; border and *SQL* turn green when the
  squelch is open, orange when shut. The squelch level set by hand is kept over a restart (the
  scanner's own opening and shutting is no longer saved as your level).
- **Receiver gain in the Radio panel**: Tuner AGC, RTL AGC and Gain of the selected source are shown
  under the squelch, so they are at hand where you listen.
- **Status bar** at the bottom: source, sample rate, running / stopped, Auto Tune state, CPU load.
- **Signal names in the waterfall**: every capture of Signal Analysis carries the same name as in
  its list ("Carrier / CW", "OOK/ASK", decoded text, ...). A signal on air now gets a pulsing box
  from its start, with the name that frequency had last time.
- New RTL-SDR devices start at full gain (0 dB was silence); RTL AGC, Bias-T and Offset Tuning
  off, IQ correction on.
- Offset Tuning is only shown for E4000 tuners; Invert IQ is hidden for the RTL-SDR.
- Short explanations under the options. **Display → Show Hints** turns them on or off,
  **Hint Language** picks English or Deutsch.
- **Last state on restart**: frequency, VFO, zoom and whether the source was running come back,
  also when the scanner or a plugin tuned.
- Recorder default folder on macOS: `~/Music/sdr++/recordings`.
- Hidden or removed: Rigctl Server (hidden by default), SpyServer, RFspace and Hermes sources,
  developer test entries in the Debug menu.
- Frequency Manager: **Export all / Import all** saves or loads all lists as one JSON file; a
  module interface lets other modules add bookmarks.

### Build on macOS (Apple Silicon)
```sh
brew install cmake pkgconf fftw glfw volk zstd portaudio librtlsdr libusb
./build-mac.sh bundle     # builds and creates SDR++.app
open SDR++.app
```

<a id="deutsch"></a>
## Was ist anders (Deutsch)

### Band-Scanner (Menü „Scanner“, standardmäßig eingeblendet)
<img src="wiki/scanner.png" width="100%">

- **Band**: eines der eingebauten Bänder oder ein eigener Bereich. Die Bänder entsprechen der
  CR34L-UV-K5-Firmware, soweit ein RTL-SDR sie empfängt: 11m CB, 10m, 6m, 4m, BOS 4m, UKW-Rundfunk,
  NAV, AIR (8,33-kHz-Raster), Wettersatelliten, 2m, Freenet, Seefunk, BOS 2m, MIL-Flugfunk, TETRA,
  70cm, PMR446, SRD 868, 23cm. Ein Band setzt Bereich, Kanalraster, Modus und Bandbreite
  (AM / NFM / WFM). Ein Band, das schmaler ist als die Empfängerbandbreite (z. B. CB), wird
  mittig dargestellt und so gezoomt, dass es die Anzeige füllt; breitere Bänder werden Fenster für
  Fenster gescannt.
- **Play** scannt das Band, auf dem du gerade stehst, startet den RTL-SDR, falls er nicht läuft,
  und setzt den Pegel nach dem Grundrauschen des Bands (+10 dB).
- **Level = Rauschsperre**: Beim Scannen und im Stand entscheidet der Pegel, was du hörst. Darunter ist der Ton
  stumm, darüber öffnet das Signal. Eine Live-Anzeige zeigt Signal, Rauschen und OPEN/muted. **Noise** (hinter dem Regler) nimmt das Rauschen auf dem
  eingestellten Kanal als Pegel (+3 dB).
- **Verpasst keine neue Unterhaltung**: Der Scanner beobachtet alle Kanäle im Bild, nicht nur den,
  auf dem er steht. *Minimum time per signal* (Standard 5 s): So lange bleibt er mindestens. Danach
  übernimmt sofort eine neue Sendung irgendwo im Bild; sonst scannt er weiter, sobald das Signal
  vorbei ist plus *Wait after the signal ends* (Standard 3 s, damit auch die Antwort zu hören ist).
- **Ignore steady signals after** (Standard 60 s): Ein Kanal, der länger ohne Pause sendet (Träger,
  Bake, Störer), wird übersprungen, bis er verstummt. 0 = aus.
- Ein gerade verlassenes Signal wird bis zum nächsten Durchlauf übersprungen.
- **Radar-Icon** im Menükopf: ruhig im Stand, kreisender Zeiger beim Scannen, dazu ein pulsierender
  Ring, solange er auf einem Signal steht.
- **Stop** bleibt auf dem Gehörten: Ist der Scan in den letzten 5 s weitergelaufen, springt er
  dorthin zurück. Auch Abstimmen von Hand (Klick in den Wasserfall, Frequenzanzeige, Mausrad)
  stoppt den Scan.
- Große Buttons wie bei einem Player: `<<` | Play / Stop | `>>`.
- **Activity**: jede Frequenz, auf der etwas gefunden wurde, mit Treffern und Uhrzeit; Klick stimmt
  dorthin ab. **Scan list** scannt nur diese Frequenzen, so lässt sich die Liste Runde für Runde
  verfeinern. Rechtsklick: Tune here, *Save to Frequency Manager* (in eine Liste mit dem Bandnamen,
  mit Modus und Bandbreite), Copy frequency, Block frequency, Remove.
- **Record transmissions**: nimmt jede empfangene Aussendung mit dem Recorder auf.
- Beim Empfang: **Block** (rot) und **Save** (grün, in die Bandliste des Frequency Managers) in
  einer Zeile; im Stand speichert **Save** die eingestellte Frequenz.
- **Blocked**: Frequenzen, die übersprungen werden (Dauerträger, Störer); gespeichert, editierbar.
  Das Spektrum markiert sie mit einem roten Badge *blocked*, das gerade verlassene Signal mit einem
  grauen *skipped*.
- Einstellungen, Sperrliste und Band werden in `scanner_config.json` gespeichert.

### Auto Tune (Menü „Auto Tune“, Häkchen in der Steuerleiste)
- Stimmt einen VFO auf jede neue Aussendung im Spektrumfenster ab und bleibt mindestens die
  Mindestzeit dort. Gedacht für Sprechfunk auf offenen Bändern (Amateurfunk, PMR, Flugfunk): Jede
  neue Unterhaltung wird mitgenommen. Dauersignale (Träger, Baken und alles, was beim Einschalten
  schon sendet) werden ignoriert; zwei VFOs teilen sich nie ein Signal.
- **Trigger level** in dB über dem Rauschen, mit **Auto**: misst jetzt das Rauschen und legt den
  Pegel knapp über dessen Spitzen. Eine Live-Zeile zeigt „Noise now X dB -> tunes to signals above Y dB“.
- **Minimum time per signal**, **Wait after the signal ends**, **Ignore steady signals after**,
  **Signal width** (von / bis in kHz; schmalere Spitzen und breiteres Rauschen oder Daten werden
  übersprungen). *More*: AFC (dem Signal folgen) und Runden auf ein Kanalraster.
- Überall sichtbar: animiertes Radar-Icon im Menükopf, Badge *TUNED* / *AUTO* am VFO, Zustand in
  der Statusleiste.
- **Scanner und Auto Tune zusammen**: Solange der Scanner läuft, gehört ihm der VFO; Auto Tune
  pausiert („paused, Scanner is scanning“) und macht von selbst weiter, wenn der Scanner stoppt.
- Einstellungen werden je VFO gespeichert.

### Signal-Analyse (Modul „Signal Analysis“)

<img src="wiki/signal_analysis.png" width="100%">

<img src="wiki/signal_analysis_captures.png" width="320" align="right">

- Schätzt aus dem Spektrum die Modulation des Signals auf dem gewählten VFO (belegte Bandbreite,
  Träger, Lage): NFM, WFM, AM, USB/LSB, CW. Eine Faustregel, kein Decoder.
- Schnellwahl-Buttons für den Demodulator: blau = aktiv, grün = Vorschlag. Ein Klick schaltet um
  und merkt sich den Demodulator für diese Frequenz; er kommt wieder, sobald du oder der Scanner
  dorthin abstimmen, und beim Verlassen der vorherige. Die Activity-Liste des Scanners zeigt ihn.
- **Digitale Signale**: aus den IQ-Daten des Signals bestimmt es Modulation (2FSK, 4FSK, GMSK/MSK,
  BPSK, QPSK, pi/4-DQPSK, 8PSK, PSK/QAM, OFDM, Chirp, OOK), Symbolrate, FSK-Hub und Bursts und
  nennt die passenden Systeme: DMR, P25, NXDN, YSF, M17, dPMR, D-STAR, TETRA, TETRAPOL, POCSAG,
  FLEX, AIS, ACARS, VDL2, GSM, DAB, DVB-T, LTE, LoRa, Meteor LRPT, Radiosonden, Wireless M-Bus,
  ADS-B, ISM-Fernbedienungen u. a. Braucht etwa 12 dB über dem Rauschen. Mit der Maus über dem
  Ergebnis erscheinen die Rohwerte. Faustregeln: es grenzt ein Signal ein, es dekodiert nichts.
- **Burst-Recorder**: hält die letzten Sekunden des ganzen Empfangsbandes im Speicher und schneidet
  jedes Signal, das irgendwo auftaucht, samt Anfang heraus, ohne vorher abzustimmen. Jeder
  Mitschnitt wird eingeordnet, als cf32 gespeichert (Signal bei 0 Hz, Rate im Dateinamen) und,
  falls installiert (`brew install rtl_433`), durch [rtl_433](https://github.com/merbanan/rtl_433)
  geschickt: über 250 Geräteprotokolle (Wettersensoren, Fernbedienungen, Zähler …) werden
  dekodiert, unbekannte bekommen eine Pulsanalyse mit Bitfolgen. Das Fenster „Captures“ listet
  alles; je Mitschnitt: dekodierte Werte, Modulation, Bits, Amplitude und Frequenz über die Zeit,
  Pulsanalyse von rtl_433, hierhin abstimmen, ignorieren, Datei zeigen. Dreiecke im Spektrum
  markieren die letzten Mitschnitte. Trigger (dB über dem Rauschen der jeweiligen Frequenz) und
  Zusammenfass-Abstand sind einstellbar; Dauerträger werden einmal aufgenommen und verschwinden
  dann im Rauschschätzer.
  Ein/Aus-Signale bekommen eine Pulsprüfung: kodierte Sendungen nutzen wenige Pulslängen,
  Störungen und kaputte Pakete nicht („Random pulses … no data“). **Eigene Decoder**: für ein
  Signal, das rtl_433 nicht kennt, vermisst es die Pulse und schlägt einen Flex-Decoder vor;
  Namen vergeben, „Create decoder“ – ab dann wird jeder Mitschnitt dieses Senders unter dem
  Namen zu Bits dekodiert (Liste und Löschen unter „Own decoders“). Ein Decoder kann auch
  **Felder** tragen: im Feld-Editor unter den Bits benennst du, was die Bits bedeuten (ID, Taste,
  Temperatur …) mit Start, Länge, Typ (uint/int/bool/hex), Skalierung, Offset und Einheit,
  optional abgesichert durch ein Präfix und eine Mindestlänge; eine Live-Vorschau zeigt das
  Ergebnis am gewählten Mitschnitt, und ab dann wird jeder passende Burst als lesbare Werte angezeigt.
  **Listen** spielt einen Mitschnitt als NFM, AM oder WFM ab, mit 1x, 0,5x oder 0,25x
  Geschwindigkeit und auf etwa 3 s wiederholt – so hört man, ob es Datentöne, digitale Sprache
  oder Sprache ist.

### TETRA-Decoder (Modul „TETRA Demodulator“)
- Eingebaut aus [sdrpp-tetra-demodulator](https://github.com/cropinghigh/sdrpp-tetra-demodulator)
  von cropinghigh (GPL-3.0, basiert auf osmo-tetra). Dessen VFO auf einen TETRA-Träger setzen.
- Das Fenster **TETRA** zeigt alles, was der Decoder weiß: Netz (MCC/Land, MNC, Colour Code),
  **Verschlüsselung ja/nein**, Zelle mit DL/UL-Frequenz und Nutzung, Konstellation, Signalqualität,
  Rahmennummern, Zeitschlitze, Zugangscodes und Zellen-Flags. Sprache unverschlüsselter Netze
  (Clear Mode) wird wiedergegeben.
- Es werden keine Schlüssel geladen: verschlüsselter Verkehr bleibt verschlüsselt.
- Hinweis: In Deutschland ist das Abhören von Funkverkehr, der nicht für dich bestimmt ist,
  verboten (§ 5 TDDDG), auch wenn er unverschlüsselt ist.
- Der ETSI-TETRA-Sprachcodec ist nicht Teil dieses Repositorys; `build-mac.sh` lädt ihn von
  etsi.org, prüft ihn und wendet die Patches an.

### Satellitenbild-Betrachter (Modul „Satellite Imagery“)
- Ein kleiner Betrachter für fertige **öffentliche Wettersatellitenbilder** — Ganzerd-Ansichten
  und Wolkenbedeckung. Es empfängt nichts selbst, sondern lädt das aktuellste öffentliche Bild
  aus dem Internet (braucht `curl`, unter macOS/Linux und Windows 10+ vorhanden) und zeigt es an.
- Quellen: GOES-East / GOES-West Full Disk (GeoColor und Clean IR), GOES-East CONUS (USA),
  Himawari Full Disk (Asien/Pazifik) und ein Ganzerd-Echtfarbbild von NASA Worldview.
- Quelle wählen, **Load / Refresh** drücken oder **Auto refresh** mit Intervall einschalten. Das
  Bild öffnet sich in einem eigenen Fenster. Alle Quellen sind öffentlich und ohne Login.

### Meteor-M LRPT (Modul „Meteor Demodulator“)
- Für die russischen **Meteor-M**-Satelliten (137 MHz, LRPT, QPSK mit 72000 Symbolen/s). Den
  VFO „Meteor Demodulator“ während eines Überflugs auf das Signal setzen (Zeiten per Satellite
  Predictor), **Record** drücken — die Soft-Symbole werden als `.s`-Datei in den gewählten
  Ordner geschrieben.
- Aus der `.s`-Datei wird ein Bild mit einem **LRPT-Decoder** wie
  [SatDump](https://github.com/SatDump/SatDump) oder `meteor_decode`. Die vollständige
  In-App-Kette LRPT→Bild (Viterbi, CCSDS-Framing, Reed-Solomon, Bilddekompression) ist ein
  eigenes Großprojekt und bleibt bewusst diesen Werkzeugen überlassen.
- Für den einfacheren, komplett in der App laufenden Weg den NOAA-APT-Decoder darunter nutzen.

### NOAA-APT-Decoder (Modul „APT Decoder“)
- Dekodiert das klassische **NOAA-137-MHz-APT**-Wetterbild live während eines Überflugs.
  Den VFO „APT Decoder“ auf den Satelliten setzen (mit dem Satellite Predictor den Überflug
  erwischen), **Show image** öffnen — das Bild baut sich Zeile für Zeile auf.
- FM-demoduliert das Signal, gewinnt den 2400-Hz-Unterträger zurück, synchronisiert auf die
  Zeilenpulse und setzt das Zweikanalbild zusammen (sichtbar | Telemetrie | infrarot) mit
  adaptivem Kontrast. **Save PNG** speichert das Bild.
- Der Dekodier-Kern wurde offline gegen eine echte NOAA-Aufnahme verifiziert.

### Satelliten-Vorhersage (Modul „Satellite Predictor“)
- Zeigt, **wann die Wettersatelliten über dir sind**, damit du einen APT/LRPT-Überflug
  erwischst. Lädt TLE-Bahndaten von Celestrak (braucht `curl`) und rechnet sie mit einer
  eigenen SGP4-Implementierung weiter, geprüft gegen die python-Bibliothek `sgp4` und `skyfield`.
- Standort einmal eingeben (Breite/Länge/Höhe). Die Tabelle zeigt dann je Satellit
  (NOAA 15/18/19, Meteor-M2 3/4, ISS): ob er **jetzt** oben ist (grün, mit Elevation,
  Richtung und Doppler) oder den **nächsten Überflug** (Countdown, Uhrzeit, Aufgang→Untergang)
  und die **maximale Elevation** (höher = besserer Überflug).
- **Tune** stimmt das Radio auf die Downlink-Frequenz des Satelliten ab.
- TLEs werden zwischengespeichert und automatisch erneuert; **Refresh TLEs** erzwingt ein Update.

### RTL-SDR und Allgemeines
- **Lautstärke und Rauschsperre hervorgehoben**: Der Lautstärkeregler ist bis zum Wert gefüllt und
  zeigt die Prozent. Der Squelch-Regler zeigt den Signalpegel live im Regler; Rand und *SQL* werden
  grün, wenn die Sperre offen ist, orange, wenn sie zu ist. Der von Hand gesetzte Squelch-Pegel bleibt
  über einen Neustart erhalten (das Öffnen und Schließen durch den Scanner wird nicht mehr als dein
  Pegel gespeichert).
- **Empfänger-Verstärkung im Radio-Panel**: Tuner AGC, RTL AGC und Gain der gewählten Quelle stehen
  unter der Rauschsperre, also dort, wo du zuhörst.
- **Statusleiste** unten: Quelle, Abtastrate, läuft / gestoppt, Zustand von Auto Tune, CPU-Last.
- **Signalnamen im Wasserfall**: Jede Aufnahme der Signal-Analyse trägt denselben Namen wie in ihrer
  Liste („Carrier / CW“, „OOK/ASK“, dekodierter Text, …). Ein Signal, das gerade sendet, bekommt
  einen pulsierenden Kasten ab seinem Beginn, mit dem Namen, den die Frequenz zuletzt hatte.
- Neue RTL-SDR-Geräte starten mit voller Verstärkung (0 dB war Stille); RTL AGC, Bias-T und
  Offset Tuning aus, IQ-Korrektur an.
- Offset Tuning erscheint nur bei E4000-Tunern; Invert IQ ist beim RTL-SDR ausgeblendet.
- Kurze Erklärungen unter den Optionen. **Display → Show Hints** schaltet sie ein oder aus,
  **Hint Language** wählt English oder Deutsch.
- **Letzter Zustand beim Neustart**: Frequenz, VFO, Zoom und ob die Quelle lief, kommen wieder –
  auch wenn der Scanner oder ein Plugin abgestimmt hat.
- Standard-Aufnahmeordner unter macOS: `~/Music/sdr++/recordings`.
- Ausgeblendet oder entfernt: Rigctl Server (standardmäßig aus), die Quellen SpyServer, RFspace und
  Hermes, Entwickler-Testeinträge im Debug-Menü.
- Frequency Manager: **Export all / Import all** speichert oder lädt alle Listen als eine JSON-Datei;
  über eine Modul-Schnittstelle legen andere Module Lesezeichen an.

### Bauen unter macOS (Apple Silicon)
```sh
brew install cmake pkgconf fftw glfw volk zstd portaudio librtlsdr libusb
./build-mac.sh bundle     # baut und erzeugt SDR++.app
open SDR++.app
```

---

# SDR++, The bloat-free SDR software<br>

![Screenshot](https://i.imgur.com/Ter2MQJ.png)
SDR++ is a cross-platform and open source SDR software with the aim of being bloat free and simple to use.

![Build](https://github.com/AlexandreRouma/SDRPlusPlus/workflows/Build%20Binaries/badge.svg)

* [Patreon](https://patreon.com/ryzerth)
* [Discord Server](https://discord.gg/aFgWjyD)
* [Reddit](https://www.reddit.com/r/sdrpp/)
* IRC: `#sdrpp` ([libera.chat](https://libera.chat)) __**NO LONGER ACTIVE, JOIN DISCORD INSTEAD**__

## Features

* Multi VFO
* Wide hardware support (both through SoapySDR and dedicated modules)
* SIMD accelerated DSP
* Cross-platform (Windows, Linux, MacOS and BSD)
* Full waterfall update when possible. Makes browsing signals easier and more pleasant
* Modular design (easily write your own plugins)

# Installing

## Nightly Builds

Nightly builds contain the very latest features and bugfixes. They are usually just stable as [normal releases](https://github.com/AlexandreRouma/SDRPlusPlus/releases) but are available basically minutes to hours after a change has been pushed to the code.

You can download them [here](https://www.sdrpp.org/nightly). It'll redirect you to the latest nightly on GitHub, scroll down to "Artifacts" and click on the version for your OS.

GitHub currently requires an account for the files to be downloadable so make sure you are logged in.

## Windows

Download the latest release from [the Releases page](https://github.com/AlexandreRouma/SDRPlusPlus/releases) and extract to the directory of your choice.

To create a desktop shortcut, rightclick the exe and select `Send to -> Desktop (create shortcut)`, then, rename the shortcut on the desktop to whatever you want.

## Linux

### Debian-based (Ubuntu, Mint, etc)

**Warning: DO NOT** use the `sdrpp` package from the package manager. The package is incompete and incompatible with all official and out-of-tree modules.

Download the latest release from [the Releases page](https://github.com/AlexandreRouma/SDRPlusPlus/releases) and extract to the directory of your choice.

Then, use apt to install it:

```sh
sudo apt install path/to/the/sdrpp_debian_amd64.deb
```

**IMPORTANT: You must install the drivers for your SDR. Follow instructions from your manufacturer as to how to do this on your particular distro.**

### Arch-based

Install from source following the instructions below.

**WARNING: The sdrpp-git AUR package is no longer official, it is not recommended to use it.**

### Other

There are currently no existing packages for other distributions, for these systems you'll have to [build from source](https://github.com/AlexandreRouma/SDRPlusPlus#building-on-linux--bsd).

## MacOS

Download the app bundle from the latest [nightly build](https://www.sdrpp.org/nightly)

## BSD

There are currently no BSD packages, refer to [Building on Linux / BSD](https://github.com/AlexandreRouma/SDRPlusPlus#building-on-linux--bsd) for instructions on building from source.

# Building on Windows

The preferred IDE is [VS Code](https://code.visualstudio.com/) in order to have similar development experience across platforms and to build with CMake using the command line.

## Install dependencies

* [cmake](https://cmake.org)
* [vcpkg](https://vcpkg.io)
* [PothosSDR](https://github.com/pothosware/PothosSDR) (This will install libraries for most SDRs. You have to install it in `C:/Program Files/PothosSDR`)
* [RtAudio](https://www.music.mcgill.ca/~gary/rtaudio/) (You have to build and install it in `C:/Program Files (x86)/RtAudio/`)

After this, install the following dependencies using vcpkg:

* fftw3
* glfw3
* zstd

You are probably going to build in 64 bit so make sure vcpkg installs the correct versions using `.\vcpkg.exe install <package>:x64-windows`

## Building using the command line

**IMPORTANT:** Replace `<vcpkg install directory>` with vcpkg's install directory.

```
mkdir build
cd build
cmake .. "-DCMAKE_TOOLCHAIN_FILE=<vcpkg install directory>/scripts/buildsystems/vcpkg.cmake" -G "Visual Studio 16 2019"
cmake --build . --config Release
```

## Running for development

### Create a new configuration root directory

```bat
./create_root.bat
```

This will create the `root_dev` directory that will be used to save the configs of sdrpp and the modules.

You will next need to edit the `root_dev/config.json` file to point to the modules that were built. If the file is missing in your folder run the application once and it will create one with default value -- see later on how to run the application.

### Run SDR++ from the command line

From the top directory, you can simply run:

```bat
./build/Release/sdrpp.exe -r root_dev -c
```

Or, if you wish to run from the build directory e.g. `build/Release` and adapt the relative path to the `root_dev` folder:

```bat
./sdrpp.exe -r ../../root_dev -c
```

The optional `-c` argument is for keeping the console active in order to see the error messages.

Because all the paths are relative, for the rest of the command line instructions we are going to assume you are running from the top directory using the former command.
As mentioned previously you need to edit `root_dev/config.json` to add the modules that were built. From the default configuration file you need to add the paths in the `modules` section. Add to this list all the modules you wish to use.

```json
...
"modules": [
    "./build/radio/Release/radio.dll",
    "./build/recorder/Release/recorder.dll",
    "./build/rtl_tcp_source/Release/rtl_tcp_source.dll",
    "./build/audio_sink/Release/audio_sink.dll"
]
...
```

You also need to change the location of the resource and module directories, for development, I recommend:

```json
...
"modulesDirectory": "root_dev/modules",
...
"resourcesDirectory": "root_dev/res",
...
```

Remember that these paths will be relative to the run directory.

## Installing SDR++

If you choose to run SDR++ for development, you do not need this step.
First, copy over the exe and DLLs from `build/Release/` to `root_dev`.

Next you need to copy over all the modules that were compiled. To do so, copy the DLL file of the module (located in its build folder given below) to the `root_dev/modules` directory and other DLLs (that do not have the exact name of the module) to the `root_dev` directory.

The modules built will be some of the following (Repeat the instructions above for all you wish to use):

* `build/radio/Release/`
* `build/recorder/Release/`
* `build/rtl_tcp_source/Release/`
* `build/spyserver_source/Release/`
* `build/airspyhf_source/Release/`
* `build/plutosdr_source/Release/`
* `build/audio_sink/Release/`

# Building on Linux / BSD

## Select which modules you wish to build

Depending on which module you want to build, you will need to install some additional dependencies.
Please refer to the module list table further down in this readme for the names, dependencies and build options of each module.

The build options are then passed to the cmake command as such `cmake .. -DOPTION_NAME_HERE=ON -DANOTHER_OPTION_HERE=OFF` etc...

## Install dependencies

* cmake
* fftw3
* glfw
* libvolk
* zstd

Next install dependencies based on the modules you wish to build (See previous step)

Note: make sure you're using GCC 8 or later as older versions do not have `std::filesystem` built-in.

## Building

replace `<N>` with the number of threads you wish to use to build

```sh
mkdir build
cd build
cmake ..
make -j<N>
```

## Create a new root directory

```sh
sh ./create_root.sh
```

## Running for development

If you wish to install SDR++, skip to the next step

First run SDR++ from the build directory to generate a default config file

```
./sdrpp -r ../root_dev/
```

Then, you will need to edit the `root_dev/config.json` file to point to the modules that were built. Here is an example of what it should look like:

```json
...
"modules": [
    "./build/radio/radio.so",
    "./build/recorder/recorder.so",
    "./build/rtl_tcp_source/rtl_tcp_source.so",
    "./build/audio_sink/audio_sink.so"
]
...
```

Note: You can generate this list automatically by running `find . | grep '\.so' | sed 's/^/"/' | sed 's/$/",/' | sed '/sdrpp_core.so/d'` in the build directory.

You also need to change the location of the resource and module directories, for development, I recommend:

```json
...
"modulesDirectory": "./root_dev/modules",
...
"resourcesDirectory": "./root_dev/res",
...
```

Remember that these paths will be relative to the run directory.

Of course, remember to add entries for all modules that were built and that you wish to use.

Next, from the top directory, you can simply run:

```
./build/sdrpp -r root_dev
```

Or, if you wish to run from the build directory, you will need to correct the directories in the config.json file, and then run:

```
./sdrpp -r ../root_dev
```

## Installing SDR++

To install SDR++, run the following command in your ``build`` folder:

```sh
sudo make install
```

# Building on MacOS

Warning: This is not for the faint of heart and the instructions are mostly untested. It is recommended to use the [nightly builds](https://www.sdrpp.org/nightly) instead.

## Install dependencies

The dependencies are exactly the same as for linux, see that section for the core dependencies as well as the module list for the per-module dependencies.
You will need to install the dependencies using Homebrew.

Make sure to install portaudio as it'll be needed later.

An example install command would be:

```sh
brew install libusb fftw glfw airspy airspyhf portaudio hackrf rtl-sdr libbladerf codec2 zstd volk
pip3 install mako
```

## Build

You will need a few special cmake argument on top of the linux ones. You will need to enable the portaudio sink modules `-DOPT_BUILD_PORTAUDIO_SINK=ON -DOPT_BUILD_NEW_PORTAUDIO_SINK=ON` and disable the usual rtaudio sink `-DOPT_BUILD_AUDIO_SINK=OFF` as well as the option to tell SDR++ that it will run as a MacOS bundle `-DUSE_BUNDLE_DEFAULTS=ON`. On MacOS versions older than Catalina (10.15), you will also need to use the internal std::filesystem as the OS can't provide it `-DOPT_OVERRIDE_STD_FILESYSTEM=ON`.

Here is an example of build commands that will build almost all modules at the time of writing. You can always check the CI scripts for the latest arguments just in case but this should work. From the top of the SDRPlusPlus directory:

```sh
mkdir build
cd build
cmake .. -DOPT_BUILD_SOAPY_SOURCE=OFF -DOPT_BUILD_BLADERF_SOURCE=ON -DOPT_BUILD_AUDIO_SOURCE=OFF -DOPT_BUILD_AUDIO_SINK=OFF -DOPT_BUILD_PORTAUDIO_SINK=ON -DOPT_BUILD_NEW_PORTAUDIO_SINK=ON -DOPT_BUILD_M17_DECODER=ON -DUSE_BUNDLE_DEFAULTS=ON -DCMAKE_BUILD_TYPE=Release
make -j<N>
```

## Create bundle and install

From the top of the SDRPlusPlus directory:

```sh
sh make_macos_bundle.sh ./build ./SDR++.app
```

This will create a `SDR++.app` bundle that you can instal like any other MacOS app by dragging it into Applications.

# Module List

Not all modules are built by default. I decided to disable the build of those with large libraries, libraries that can't be installed through the package manager (or pothos) and those that are still in beta.
Modules in beta are still included in releases for the most part but not enabled in SDR++ (need to be instantiated).

## Sources

| Name                 | Stage      | Dependencies      | Option                         | Built by default| Built in Release        | Enabled in SDR++ by default |
|----------------------|------------|-------------------|--------------------------------|:---------------:|:-----------------------:|:---------------------------:|
| airspy_source        | Working    | libairspy         | OPT_BUILD_AIRSPY_SOURCE        | ✅              | ✅                     | ✅                         |
| airspyhf_source      | Working    | libairspyhf       | OPT_BUILD_AIRSPYHF_SOURCE      | ✅              | ✅                     | ✅                         |
| audio_source         | Working    | rtaudio           | OPT_BUILD_AUDIO_SOURCE         | ✅              | ✅                     | ✅                         |
| bladerf_source       | Working    | libbladeRF        | OPT_BUILD_BLADERF_SOURCE       | ⛔              | ✅ (not Debian Buster) | ✅                         |
| file_source          | Working    | -                 | OPT_BUILD_FILE_SOURCE          | ✅              | ✅                     | ✅                         |
| fobossdr_source      | Working    | libfobos          | OPT_BUILD_FOBOSSDR_SOURCE      | ✅              | ✅                     | ✅                         |
| hackrf_source        | Working    | libhackrf         | OPT_BUILD_HACKRF_SOURCE        | ✅              | ✅                     | ✅                         |
| harogic_source       | Beta       | htra_api          | OPT_BUILD_HAROGIC_SOURCE       | ⛔              | ⛔                     | ✅                         |
| hermes_source        | Beta       | -                 | OPT_BUILD_HERMES_SOURCE        | ✅              | ✅                     | ✅                         |
| kcsdr_source         | Unfinished | libkcsdr          | OPT_BUILD_KCSDR_SOURCE         | ⛔              | ⛔                     | ⛔                         |
| limesdr_source       | Working    | liblimesuite      | OPT_BUILD_LIMESDR_SOURCE       | ⛔              | ✅                     | ✅                         |
| network_source       | Beta       | -                 | OPT_BUILD_NETWORK_SOURCE       | ✅              | ✅                     | ✅                         |
| perseus_source       | Beta       | libperseus-sdr    | OPT_BUILD_PERSEUS_SOURCE       | ⛔              | ✅                     | ✅                         |
| plutosdr_source      | Working    | libiio, libad9361 | OPT_BUILD_PLUTOSDR_SOURCE      | ✅              | ✅                     | ✅                         |
| rfnm_source          | Beta       | librfnm           | OPT_BUILD_RFNM_SOURCE          | ⛔              | ✅                     | ✅                         |
| rfspace_source       | Working    | -                 | OPT_BUILD_RFSPACE_SOURCE       | ✅              | ✅                     | ✅                         |
| rtl_sdr_source       | Working    | librtlsdr         | OPT_BUILD_RTL_SDR_SOURCE       | ✅              | ✅                     | ✅                         |
| rtl_tcp_source       | Working    | -                 | OPT_BUILD_RTL_TCP_SOURCE       | ✅              | ✅                     | ✅                         |
| sdrplay_source       | Working    | SDRplay API       | OPT_BUILD_SDRPLAY_SOURCE       | ⛔              | ✅                     | ✅                         |
| sdrpp_server_source  | Working    | -                 | OPT_BUILD_SDRPP_SERVER_SOURCE  | ✅              | ✅                     | ✅                         |
| soapy_source         | Deprecated | soapysdr          | OPT_BUILD_SOAPY_SOURCE         | ⛔              | ⛔                     | ⛔                         |
| spectran_source      | Unfinished | RTSA Suite        | OPT_BUILD_SPECTRAN_SOURCE      | ⛔              | ⛔                     | ⛔                         |
| spectran_http_source | Beta       | -                 | OPT_BUILD_SPECTRAN_HTTP_SOURCE | ✅              | ✅                     | ✅                         |
| spyserver_source     | Working    | -                 | OPT_BUILD_SPYSERVER_SOURCE     | ✅              | ✅                     | ✅                         |
| usrp_source          | Beta       | libuhd            | OPT_BUILD_USRP_SOURCE          | ⛔              | ⛔                     | ✅                         |

## Sinks

| Name               | Stage      | Dependencies | Option                       | Built by default| Built in Release | Enabled in SDR++ by default |
|--------------------|------------|--------------|------------------------------|:---------------:|:----------------:|:---------------------------:|
| android_audio_sink | Working    | -            | OPT_BUILD_ANDROID_AUDIO_SINK | ⛔              | ✅              | ✅ (Android only)          |
| audio_sink         | Working    | rtaudio      | OPT_BUILD_AUDIO_SINK         | ✅              | ✅              | ✅                         |
| network_sink       | Working    | -            | OPT_BUILD_NETWORK_SINK       | ✅              | ✅              | ✅                         |
| new_portaudio_sink | Working    | portaudio    | OPT_BUILD_NEW_PORTAUDIO_SINK | ⛔              | ✅              | ⛔                         |
| portaudio_sink     | Working    | portaudio    | OPT_BUILD_PORTAUDIO_SINK     | ⛔              | ✅              | ⛔                         |

## Decoders

| Name                | Stage      | Dependencies | Option                        | Built by default| Built in Release | Enabled in SDR++ by default |
|---------------------|------------|--------------|-------------------------------|:---------------:|:----------------:|:---------------------------:|
| atv_decoder         | Unfinished | -            | OPT_BUILD_ATV_DECODER         | ⛔              | ⛔              | ⛔                         |
| dab_decoder         | Unfinished | -            | OPT_BUILD_DAB_DECODER         | ⛔              | ⛔              | ⛔                         |
| falcon9_decoder     | Unfinished | ffplay       | OPT_BUILD_FALCON9_DECODER     | ⛔              | ⛔              | ⛔                         |
| kgsstv_decoder      | Unfinished | -            | OPT_BUILD_KGSSTV_DECODER      | ⛔              | ⛔              | ⛔                         |
| m17_decoder         | Working    | -            | OPT_BUILD_M17_DECODER         | ⛔              | ✅              | ⛔                         |
| meteor_demodulator  | Working    | -            | OPT_BUILD_METEOR_DEMODULATOR  | ✅              | ✅              | ⛔                         |
| pager_decoder       | Unfinished | -            | OPT_BUILD_PAGER_DECODER       | ⛔              | ⛔              | ⛔                         |
| radio               | Working    | -            | OPT_BUILD_RADIO               | ✅              | ✅              | ✅                         |
| radio               | Unfinished | -            | OPT_BUILD_VOR_RECEIVER        | ⛔              | ⛔              | ⛔                         |
| weather_sat_decoder | Unfinished | -            | OPT_BUILD_WEATHER_SAT_DECODER | ⛔              | ⛔              | ⛔                         |

## Misc

| Name                | Stage      | Dependencies | Option                      | Built by default | Built in Release | Enabled in SDR++ by default |
|---------------------|------------|--------------|-----------------------------|:----------------:|:----------------:|:---------------------------:|
| discord_integration | Working    | -            | OPT_BUILD_DISCORD_PRESENCE  | ✅              | ✅               | ⛔                         |
| frequency_manager   | Working    | -            | OPT_BUILD_FREQUENCY_MANAGER | ✅              | ✅               | ✅                         |
| iq_exporter         | Working    | -            | OPT_BUILD_IQ_EXPORTER       | ✅              | ✅               | ⛔                         |
| recorder            | Working    | -            | OPT_BUILD_RECORDER          | ✅              | ✅               | ✅                         |
| rigctl_client       | Unfinished | -            | OPT_BUILD_RIGCTL_CLIENT     | ✅              | ✅               | ⛔                         |
| rigctl_server       | Working    | -            | OPT_BUILD_RIGCTL_SERVER     | ✅              | ✅               | ✅                         |
| scanner             | Beta       | -            | OPT_BUILD_SCANNER           | ✅              | ✅               | ⛔                         |
| scheduler           | Unfinished | -            | OPT_BUILD_SCHEDULER         | ⛔              | ⛔               | ⛔                         |

# Troubleshooting

First, please make sure you're running the latest automated build. If your issue is linked to a bug it is likely that is has already been fixed in later releases

## SDR++ crashes then it won't start again no matter what

This is a bug in 1.0.0 that was fixed in 1.0.1

In some cases, if a crash happened while the config was being saved, the config file would be corrupted and SDR++ would refuse to start because of it.

This has now been fixed. If a config file is corrupted it'll just reset it to its default state.

## "hash collision" error when starting

You likely installed the `soapysdr-module-all` package on Ubuntu/Debian. If not it's still a SoapySDR bug caused by multiple soapy modules coming in conflict. Uninstall anything related to SoapySDR then install soapysdr itself and only the soapy modules you actually need.

## "I don't see -insert module name here-, what's going on?"

If the module was included in a later update, it's not enabled in the config. The easiest way to fix this is just to delete the `config.json` file and let SDR++ recreate it (you will lose your setting relating to the main UI like VFO colors, zoom level and theme).
The best option however is to edit the config file to add an instance of the module you wish to have enabled (see the Module List).

## SDR++ crashes when stopping a RTL-SDR

This is a bug recently introduced by libusb1.4
To solve, this, simply downgrade to libusb1.3

## SDR++ crashes when starting a HackRF

If you also have the SoapySDR module enabled, this is a bug in libhackrf. It's caused by libhackrf not checking if it's already initialized.
The solution until a fixed libhackrf version is released is to disable the soapy_source module from SDR++. For this, go into the "Module Manager" menu and click the `-` button next to the row with "soapy_source". After that, restart SDR++.

## Issue not listed here?

If you still have an issue, please open an issue about it or ask on the discord. I'll try to respond as quickly as I can. Please avoid trying to contact me on every platform imaginable thinking I'll respond faster though...

# Contributing

Feel free to submit band plans via the GitHub issue tracker.
For code changes, please create a feature request instead.

# Credits

## Patrons

* Bob Logan
* [Christian Häusler](https://github.com/corvus-ch)
* Croccydile
* Dale L Puckett (K0HYD)
* [Daniele D'Agnelli](https://linkedin.com/in/dagnelli)
* [David Taylor (GM8ARV)](https://twitter.com/gm8arv)
* D. Jones
* Dexruus
* [EB3FRN](https://www.eb3frn.net/)
* Eric Johnson
* Ernest Murphy (NH7L)
* Flinger Films
* [Frank Werner (HB9FXQ)](https://twitter.com/HB9FXQ)
* gringogrigio
* Jandro
* Jeff Moe
* Joe Cupano
* KD1SQ
* Kezza
* Krys Kamieniecki
* Lee Donaghy
* Lee (KD1SQ)
* .lozenge. (Hank Hill)
* Martin Herren (HB9FXX)
* NeoVilsonWong
* Nitin (VU2JEK)
* ON4MU
* [Passion-Radio.com](https://passion-radio.com/)
* Paul Maine
* Peter Betz
* [Scanner School](https://scannerschool.com/)
* Scott Palmer
* [SignalsEverywhere](https://signalseverywhere.com/)
* Syne Ardwin (WI9SYN)
* [W4IPA](https://twitter.com/W4IPAstroke5)
* William Arcand (W1WRA)
* William Pitchford
* [Yves Rougy](https://www.twitch.tv/yorzian)
* [Zipper](https://github.com/reppiZ)

## Contributors

* [Aang23](https://github.com/Aang23)
* [Alexsey Shestacov](https://github.com/wingrime)
* [Aosync](https://github.com/aosync)
* [Benjamin Kyd](https://github.com/benkyd)
* [Benjamin Vernoux](https://github.com/bvernoux)
* [Cropinghigh](https://github.com/cropinghigh)
* [Fred F4EED](http://f4eed.wordpress.com/)
* [Howard0su](https://github.com/howard0su)
* John Donkersley
* [Joshua Kimsey](https://github.com/JoshuaKimsey)
* [Manawyrm](https://github.com/Manawyrm)
* [Martin Hauke](https://github.com/mnhauke)
* [Marvin Sinister](https://github.com/marvin-sinister)
* [Maxime Biette](https://github.com/mbiette)
* [Paulo Matias](https://github.com/thotypous)
* [Raov](https://twitter.com/raov_birbtog)
* [Cam K.](https://github.com/Starman0620)
* [Shuyuan Liu](https://github.com/shuyuan-liu)
* [Syne Ardwin (WI9SYN)](https://esaille.me/)
* [Szymon Zakrent](https://github.com/zakrent)
* Youssef Touil
* [Zimm](https://github.com/invader-zimm)


## Libraries used

* [SoapySDR (PothosWare)](https://github.com/pothosware/SoapySDR)
* [Dear ImGui (ocornut)](https://github.com/ocornut/imgui)
* [json (nlohmann)](https://github.com/nlohmann/json)
* [rtaudio](http://www.portaudio.com/)
* [Portable File Dialogs](https://github.com/samhocevar/portable-file-dialogs)
