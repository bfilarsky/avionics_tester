# Avionics Tester

A command-line tool for generating aviation navigation test signals using a [HackRF One](https://greatscottgadgets.com/hackrf/one/) software-defined radio.

## Supported Signals

- **VOR (VHF Omnidirectional Range)** — Transmits a VOR test signal on a user-specified frequency (108.00–117.95 MHz) with configurable radial (0–360°). Generates both the 30 Hz reference and variable signals along with a 9960 Hz FM subcarrier and 1020 Hz ident tone.
- **ILS Localizer** — Transmits a localizer signal on frequencies 108.10–111.95 MHz (odd first decimal digit) with 90 Hz and 150 Hz modulation lobes.
- **ILS Glideslope** — Transmits the paired glideslope signal (329–335 MHz range) for a given localizer frequency, using the standard localizer/glideslope frequency pairing table.
- **Outer Marker** — 75 MHz marker beacon with 400 Hz tone, keyed in a dash pattern.
- **Middle Marker** — 75 MHz marker beacon with 1300 Hz tone, keyed in a dot-dash pattern.
- **Inner Marker** — 75 MHz marker beacon with 3000 Hz tone, keyed in a rapid dot pattern.

## Requirements

- [HackRF One](https://greatscottgadgets.com/hackrf/one/) SDR
- [libhackrf](https://github.com/greatscottgadgets/hackrf) (HackRF host library)
- C++ compiler with C++11 support
- libusb

## Building

```sh
g++ -o avionics_tester main.cpp hackrf.c -lhackrf -lusb-1.0
```

## Usage

1. Connect the HackRF One to your computer.
2. Run the program:
   ```sh
   ./avionics_tester
   ```
3. Select a test function from the menu:
   ```
   Select Function:
   1) VOR Test
   2) Localizer
   3) Glideslope
   4) Outer Marker
   5) Middle Marker
   6) Inner Marker
   q to quit
   ```
4. Follow the prompts to set frequency, radial, or other parameters.

## Disclaimer

Transmitting on aviation frequencies without proper authorization is illegal in most jurisdictions. This tool is intended for use in shielded/enclosed test environments only. The user is solely responsible for compliance with all applicable laws and regulations.

## License

This project is licensed under the [MIT License](LICENSE).

The HackRF library header (`hackrf.h`) and source (`hackrf.c`) are Copyright © 2012–2013 Jared Boone, Benjamin Vernoux, and Michael Ossmann, distributed under a BSD-style license. See the file headers for details.
