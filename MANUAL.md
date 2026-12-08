# QMX Dial — User Manual & Key Features

Updated December 8, 2026 · AH6K

QMX Dial turns an M5Stack Dial into a knob-and-touchscreen front panel for the QRP Labs QMX, and bridges the radio to WSJT-X over Wi-Fi.

## Key features

- **Plug-and-play USB host:** no PC needed; plug the QMX into the Dial's USB port and it controls the radio over CAT.
- **Tuning:** big frequency readout, knob tuning on a step grid, tap a digit to pick the step, and buttons for band (20–10 m), mode, VFO A/B/Split and RIT.
- **Mode-aware screens:** the CW screen appears only in CW, the SSB screen only in LSB/USB.
- **CW controls:** keyer speed, CW center (500–900 Hz), filter width from the radio's enabled filters, sidetone volume and keyer mode display.
- **SSB controls:** RX and TX filter width (2500–3200 Hz) with the current VFO frequency.
- **Audio controls:** volume, RF gain and SSB compression.
- **Panadapter:** IQ spectrum with an adjustable range of ±3 to ±12 kHz around the dial, tap-to-tune, plus a 3D waterfall view.
- **Wi-Fi:** joins your network, or starts its own access point with a setup page.
- **WSJT-X over Wi-Fi:** a rigctld-compatible CAT server plus VBAN audio both ways — FT8 without a USB cable to the PC.
- **Clean TX audio (BOOST):** regenerates a pure tone from Wi-Fi audio so the QMX keys reliably; PASS mode is available too.
- **Settings remembered:** Wi-Fi details, last frequencies per band, BOOST/PASS and the panadapter range survive power-off.

## What you need

- M5Stack Dial v1.1 (ESP32-S3) running the QMX Dial firmware.
- QRP Labs QMX (Rev 5, 20–10 m), with its own power supply — the Dial does not power the radio.
- A USB cable from the Dial's USB port to the QMX.
- For WSJT-X over Wi-Fi: a Windows PC with WSJT-X, VB-Audio VBAN Receptor and Talkie, and two virtual audio cables (CABLE-A and CABLE-B).

### First start

1. Power the QMX, connect it to the Dial, then power the Dial.
2. The INFO screen appears, identifies the radio and its bands, then switches to the VFO screen after about 3 seconds.
3. If the Dial has no saved Wi-Fi, it starts the access point **QMX-Dial** — see Wi-Fi setup below.

To flash new firmware, hold the G0 button while connecting the Dial to the PC to enter download mode. A merged release binary is flashed at address 0x0, e.g. `esptool.py --chip esp32s3 write_flash 0x0 qmx_dial.bin`.

## Getting around

Screens run in a loop: **VFO → CW or SSB → AUDIO → PAN → INFO → VFO**. The dots at the bottom show where you are and count only the screens available in the current mode.

| Action | What it does |
| --- | --- |
| Swipe left / right | Next / previous screen |
| Hold the knob | Next screen |
| Turn the knob | The screen's main control (tune, speed or volume) |
| Press the knob | Screen-specific (step, split target, test TX) |
| Tap | Buttons and digits on the screen |
| Long-touch | Screen-specific (RIT edit, Wi-Fi setup) |

CW appears only in CW/CW-R, SSB only in LSB/USB; DIGI shows neither. If you change mode while on one of them, the Dial switches to the other or back to VFO.

The outer ring turns red while the radio transmits.

## Screens

On the CW, SSB and AUDIO screens, values that are QMX menu settings turn yellow while you change them; the Dial saves them to the radio about 0.8 s after your last tap.

### VFO

- **Knob:** tunes on the current step grid; the first click from an off-grid frequency lands on the grid.
- **Tap a digit:** makes that digit the step (underlined). **Press the knob:** next step preset.
- **Top buttons:** band (20/17/15/12/10 m, returns to the last frequency used on that band), mode, and VFO A → B → SPLIT.
- **Split:** the big readout is the frequency the knob tunes (yellow = TX); the other one is on the top line. Press the knob to swap between TX and RX tuning.
- **RIT:** tap to switch on/off; long-touch to edit with the knob; long-touch again to zero; press the knob or wait 5 s to finish.
- **Top line while transmitting:** output power, e.g. "TX 4.2 W".

### CW (CW and CW-R only)

- **Knob:** keyer speed.
- **− / + rows:** speed (wpm), CW center (500–900 Hz in 50 Hz steps), filter width (steps only through filters already enabled on the QMX), sidetone volume.
- The keyer mode is shown at the bottom.

**How CW filter selection works:** the Dial never enables or disables filters. When the radio connects, it reads the full list under the QMX menu CW → Choose filters and notes which are enabled; the − / + buttons then choose the active filter from that enabled set only. To change the choices, enable or disable filters in the QMX menu; the Dial picks them up at the next connection. If the list could not be read, opening the CW screen retries it, and "Filter ..." means the read is still in progress.

### SSB (LSB and USB only)

- **Knob:** tunes, as on the VFO screen; the VFO in use and, in split, the other frequency are shown.
- **− / + rows:** RX filter and TX filter, 2500 / 2700 / 2900 / 3200 Hz.

### AUDIO

- **Knob:** volume (1 dB per click).
- **− / + rows:** volume, RF gain, SSB mic compression.

### PAN

- **PAN / 3D button** (top) switches between the spectrum and the 3D waterfall.
- **Knob:** tunes. **Tap the spectrum or waterfall:** tunes to that spot, rounded to the step.
- In 3D view, tap the speed button, then turn the knob to change scroll speed.
- While on this screen the QMX runs in IQ mode; headphone audio still works.

**Range:** tap the left edge label (e.g. −6k) to narrow the view, the right one (+6k) to widen it, in steps of ±3, ±6, ±9 and ±12 kHz, always centred on the dial. The labels dim at either end of the range. It works in both views and is remembered after power-off; changing it clears the 3D history.

- At ±12 kHz the left edge shows a peak from the radio's I/Q centre (DC spike). This is normal: the QMX's I/Q stream is 48 kHz wide but centred 12 kHz below the dial, so ±12 kHz is the widest symmetric view.
- At ±3 kHz the trace looks slightly stepped, because the screen is finer (25 Hz per column) than the FFT (about 47 Hz per bin).
- The 3D floor grid is 1 kHz at ±3 kHz and 2 kHz at wider ranges.

### INFO

- Shows the radio's bands, Wi-Fi status and IP address, USB status and TX audio diagnostics.
- **BOOST / PASS button:** chooses how Wi-Fi TX audio is sent to the radio (saved). BOOST is the default and the most reliable.
- **Press the knob:** 10-second test transmission with the Dial's own tone (press again to stop).
- **Long-touch:** starts the QMX-Dial access point for Wi-Fi setup.

## Wi-Fi and WSJT-X

### Wi-Fi setup

1. With no saved network (or after a long-touch on INFO), the Dial starts the access point **QMX-Dial**, password **qmxdial73** unless changed in `secrets.h`.
2. Join it from a phone or PC and open **http://192.168.4.1**.
3. Enter your network name and password and save. The Dial joins your network and shows its IP address on the INFO screen.

### WSJT-X CAT control

In WSJT-X Settings → Radio, choose **Hamlib NET rigctl**, set the network server to **&lt;Dial IP&gt;:4532**, and set PTT method to **CAT**. Then press Test CAT.

### Audio over Wi-Fi (VBAN)

| Direction | PC software | Settings |
| --- | --- | --- |
| Receive (radio → PC) | VBAN Receptor → CABLE-A → WSJT-X input | Stream **Stream1**, from the Dial's IP, UDP port **6980** (12 kHz mono) |
| Transmit (PC → radio) | WSJT-X output → CABLE-B → VBAN Talkie | Send to the Dial's IP, UDP port **6981**, 16-bit |

- The Dial sends receive audio to the PC that is connected for CAT, and accepts transmit audio only from that PC.
- Receive audio pauses while the PAN screen is open (the QMX is in IQ mode there).
- Leave the INFO screen's TX audio button on **BOOST**. PASS also works if Talkie's gain is set to about −2 to −1 dB.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| "Waiting for QMX" stays on | Cable and QMX power; reconnect the QMX after the Dial has started |
| A CW or SSB row shows "n/a" | The radio rejected that menu path (for the CW filter, also check at least one filter is enabled in the QMX menu); check it in a terminal, e.g. `MMSSB\|Filter RX;` |
| No CW or SSB screen | The radio is in another mode; change mode on the VFO screen |
| WSJT-X can't connect | Dial and PC on the same network; IP on INFO; port 4532 |
| No receive audio in WSJT-X | Receptor set to port 6980 and the Dial's IP; leave the PAN screen |
| QMX shows "E" or drops out on TX | Use BOOST on the INFO screen, or raise Talkie gain in PASS |
| Transmit stops by itself | The Dial returns to receive if PC audio stops for 1 s while keyed — check Talkie and Wi-Fi |
| PAN screen blank | Leave and re-enter the screen |
