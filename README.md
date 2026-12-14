# tvh-decap-air

Radio from the air as transport streams: a plugin for
[tvh-decap](https://github.com/hctlnet/tvh-decap) whose stages receive DAB, FM
and AM from the I/Q samples of a software defined radio (an RTL-SDR stick). A
host, such as tvheadend-ng, tunes the radio to a window of the spectrum. The
stages turn what is in that window into transport streams with radio services.

| Stage | Turns | Address | Its probe finds |
| --- | --- | --- | --- |
| `dab-air` | IQ into TS | none | the DAB block in the middle of the window and the number of its subchannels |
| `fm` | IQ into TS | `khz=<n>`, optionally `;audio=aac`, `;deemph=75` | the FM stations of the window, on the 50 kHz raster; stereo or mono |
| `am` | IQ into TS | `khz=<n>`, optionally `;audio=aac` | the AM stations of the window (long, medium and short wave), each at its kHz |

The samples are unsigned bytes at 2.048 Msps (`DECAP_IQ_CU8`).

- **DAB:** `dab-air` gives the ensemble as ETI frames in a TS (TS NI, PID 256).
  The DAB plugin of tvh-decap makes the radio services of it:

  ```
  dab-air / dab-tsni pid=256
  ```

  Ensembles received so are listed, with the ones by satellite, in
  [libdvbdab docs/tested-muxes.md](https://github.com/hctlnet/libdvbdab/blob/main/docs/tested-muxes.md#from-the-air).

- **FM:** each station is a TS with one radio service in stereo. It carries
  RDS: the name, radio text, RadioText Plus and the programme type.
- **AM:** each station is a TS with one radio service, named by its frequency.
- **Audio:** MPEG-1 Layer II, or AAC-LC with `;audio=aac`.
- **Service ids:** the frequency of the station, so they are the same at every
  start.

## Requirements

- a C++17 compiler and GNU make;
- tvh-decap with ABI 4 (0.5.0 or later), found by pkg-config;
- libavcodec and libavutil (FFmpeg), for the audio of FM and AM. Without them
  the plugin has DAB only.

## Building

```sh
make            # air.so and the tools; pkg-config must find tvh-decap
make check      # the receivers, with signals made in the tests
make install    # air.so into the plugin directory of tvh-decap, the tools beside decap-run
```

`make check CASES=<file> PLUGINS=<dir>` also runs chains over recordings with
`decap-run` of tvh-decap. `tests/run.sh` describes the lines of the file. With
`DVBDAB_REF=<prefix>` it also compares the output with the receivers' earlier
form in libdvbdab.

The version of the plugin is 0.1.0 (`VERSION` in the Makefile).

## Trying it without a host

```sh
decap-run --plugins <tvh-decap plugins> --plugins build --iq=2048000:223936000 --probe window.cu8
decap-run --plugins build --iq=2048000:100000000 window.cu8 fm 'khz=100100' > station.ts
```

`window.cu8` is a recording as `rtl_sdr` writes it, at 2.048 Msps around the
given frequency.

The tools work without a host:

| Tool | What it does |
| --- | --- |
| `iq2eti` | writes the ETI frames of a recording to a file |
| `fm2wav` | writes an FM station to a WAV file, with what RDS says |
| `am2wav` | writes an AM station to a WAV file |

## Documentation

[docs/receivers.md](docs/receivers.md) covers:
- how each receiver works and what it puts out;
- when an FM station gets its name from RDS;
- what the stages count and report about reception;
- what happens when samples are lost;
- where the code comes from.

## License

GPL-3.0-or-later, as Tvheadend. See [COPYING](COPYING).
