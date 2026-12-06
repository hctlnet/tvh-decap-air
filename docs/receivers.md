# The receivers

How the three stages receive, what they put out, and what they do when
samples are lost.

## DAB: an ETI output

`dab-air` receives the block (DAB mode I: OFDM, the fast information
channel, the subchannels with their error correction) and puts it out in the
form DAB has for that: ETI frames (ETSI EN 300 799, ETI(NI), 6144 bytes
every 24 ms). They go out in a transport stream, in the packets of PID 256,
the way feeds carry an ensemble ("TS NI": a frame starts a payload unit, and
its sync bytes are left out).

The stage knows nothing of services, labels or audio codecs. Making a TS
with radio services of an ensemble is the work of another stage; the DAB
plugin of tvh-decap reads TS NI:

```
dab-air / dab-tsni pid=256
```

Its probe finds the ensemble in the output of `dab-air` as in any TS that
carries one, so a scan gets from the window to the ensemble by itself. The
TS between the two stages only wraps the frames: `dab-air` flags its find
accordingly (`DECAP_FOUND_WRAP`), and a host makes one mux of the chain and
none of the block alone.

`iq2eti` writes the frames of a recording to a file, for any other software
that takes ETI.

## Start time, reception and counters

A stage says how long it may take to its first packet (`start_ms`):
`dab-air` six seconds, `fm` and `am` three. A host that scans waits that
long.

The stages report their reception with `signal()`:

- `dab-air`: whether it is locked to the frames, the signal to noise ratio
  from the null symbol, the code bits the Viterbi decoder corrected, and the
  information blocks that came wrong;
- `fm`: the signal to noise ratio of the audio, and the RDS blocks that came
  wrong;
- `am`: the carrier to noise ratio.

A host shows this as it shows what a tuner reports. A find of a probe says
what is there, not how well it is received: that only holds for the moment.

What each stage counted since its `open()` it reports with `stats()`:

| Stage | in | out | lost | errors | resyncs |
| --- | --- | --- | --- | --- | --- |
| `dab-air` | IQ units | TS packets | gaps: the times samples were missing before a unit (one each, however many samples) | information blocks (FIBs) with a wrong CRC | the frames found again after their sync was lost |
| `fm` | IQ units | TS packets | gaps, as `dab-air` | RDS blocks dropped: wrong, or with one or two wrong bits (which are not corrected) | the RDS blocks found again after their sync was lost |
| `am` | IQ units | TS packets | gaps, as `dab-air` | - | - |

- A unit is counted when its samples are in the form the stage takes
  (2.048 Msps, `DECAP_IQ_CU8`).
- A gap is a unit whose first sample does not follow the last one of the
  unit before, or that the host marked. It counts one, as the gaps of other
  stages do, and in step with `in`: a host adds what the stages of a chain
  lost to the errors it shows for the stream.
- `fm` also reports the dropped RDS blocks as lost in `signal()`.
- After a gap `fm` drops the sync of RDS and finds it again, and `dab-air`
  its frames after a long one: that is a resync too.

The receiver decodes all subchannels of the block, because it does not know
which services someone takes (a host tells that only the last stage of a
chain, with `out_pids()`). That costs processing time.

## FM and AM

`fm` and `am` give one station each, as a TS with one radio service:

- FM in stereo, with the radio text, RadioText Plus and the programme type
  on a PID of RDS data;
- AM (long, medium and short wave), named by its frequency.

The service id of a station is its frequency (FM in 10 kHz, AM in kHz), and
so are the ids of its TS. They are the same at every start, whatever RDS
says and however soon. The programme identification of RDS is logged, not
used (see [Logging](#logging)).

The audio is MPEG-1 Layer II (FM 256 kbit/s, AM 64 kbit/s mono), or AAC-LC
with `;audio=aac`.

A service comes when the station is there: an FM station as soon as the
demodulator finds it, an AM station after one second of carrier with
sidebands. Where there is no station, nothing comes.

### The name of an FM station

An FM station starts without a name: its PAT, PMT and audio come at once,
without an SDT. RDS names it when it can:

- by its long name, where the station sends one;
- else by its name (PS), once that has come whole three times in a row with
  no other one between.

The first name goes out in the first SDT, and each new one in a new version
of it, which a host takes over. A station with a long name is therefore
named twice at every start: by its PS after some three seconds, and by the
long name once that has come whole, which takes longer.

A name sent in turns (a dynamic PS: "ANTENNE", "BAYERN", "HITS") names
nothing while each word is on for only a reading or two; the service keeps
the name it has. A name that stays (three readings) and then another one that
stays renames it, and so does each word of a dynamic PS that is on that
long. A station that RDS never names sends no SDT at all.

### Stations in a window

A window holds several stations. Each is a chain of its own, and they share
the radio. The address is the frequency of the station, not its place in
the window (the samples say where the window is), so the window may be
moved.

The probes take a spectrum of the window five times, a second apart, so that
a radio that was just tuned can settle. A receiver at each frequency where
something is then tells a station from mere power. The probes only look
where such broadcasting is, FM from 64 to 108 MHz and AM up to 26.1 MHz,
because a receiver takes many a signal of another band for a station.

FM is looked for on the 50 kHz raster, which has the frequencies of the
100 kHz raster in it. A spectrum cannot tell which of two such neighbours a
station is at, but the receiver can: it follows the carrier and says how far
off it is. A station found beside its frequency is tried again where its
carrier is.

Without libavcodec the plugin has no audio encoder: `fm` and `am` then open
nowhere, and their probes find nothing.

## Logging

The host an instance is opened with is used only from its `open()` to its
`close()`. What a stage logs goes to the host of its instance, with a level
as in syslog:

- errors and warnings;
- information: a station found, its programme identification, its first
  name;
- debugging: each name of a station after its first one (a name sent in
  turns renames it every few seconds).

The host decides what it shows.

## Lost samples

Samples may be lost before a stage. The host then marks the unit after them
with `DECAP_UNIT_GAP`, or the number of its first sample does not follow the
unit before (`decap_iq_t.sample`, ABI 4).

### DAB

`dab-air` takes lost samples as it takes a fade. The frames go on in their
raster behind a gap of up to three frames, whose length the sample numbers
tell, and the frames in the gap are CIFs of which nothing is known.

- A logical frame is spread over 16 CIFs. One that lost so many that what is
  left is a weaker code than the weakest a subchannel may have (rate 4/5) is
  not decoded: its place in the ETI frame is left empty, rather than filled
  with what a decoder would make of it. With a subchannel of rate 1/2, one
  lost frame is decoded over, two are not.
- After a longer gap, or one whose length is not known, the frames are found
  anew and the decoders start anew.
- No logical frame is put together from before and after a gap as if the
  two followed each other.

### FM and AM

`fm` and `am` keep the time line of their audio: the lost samples become
silence of the same length.

- The demodulator drops what it holds from before the gap: the samples in
  its filters, the phase of the pilot loop, the de-emphasis, and for RDS its
  blocks.
- It keeps what it learnt of the station: that it is there and how it is
  received, the offset of its carrier, the frequencies of the pilot and the
  RDS subcarrier, and for AM the level of its carrier.
- What the demodulator needs before it gives audio again (FM 0.9 ms, AM
  4 ms) is silence too, so the audio after the gap is where the samples say.
- The audio before the gap is faded out and the audio after it faded in,
  5 ms each, so that no click is heard. RDS puts no group together from
  blocks before and after the gap.
- A gap of more than five seconds, or one whose numbers went back, gets no
  silence: the audio starts anew where it is.

### Another window

When the radio was retuned to another window, each of the three stages
starts its receiver anew: `dab-air` has the block of the new window and
nothing of the one before, and `fm` and `am` also start their TS anew.
Nothing is filled in then.

## Where the code comes from

The receivers were written for libdvbdab (its branch `feat/sdr-dab`, never
released) and are here in the namespace `tvhair`:

- `src/rx`: the DAB receiver (`ofdm`, `fic`, `coding`, `receiver`,
  `air_tables`), `fm`, `rds`, `am`, and `radio_scan` with the spectrum;
  `dsp` has what they share (the FFT, low pass filters).
- `src/ts`: what FM and AM need to become a TS, also from libdvbdab: its TS
  writer with the RDS data (`ts_muxer`, `ts_tables`, `rds_uecp`,
  `charsets`), the audio encoder, `fm_stream`, `am_stream`. That is a copy,
  cut to what a station uses (no EIT, TDT, slides or DAB tables); libdvbdab
  keeps its own for the services of DAB.

New here: `src/ts/tsni.*` (ETI frames into TS NI), `src/ts/radio_service.*`
(what FM and AM share) and `src/plugin.cpp` (the stages).

`tests/ref-air.c` is the earlier way: the same receivers through the
interface of that libdvbdab branch. The ETI frames of the recordings are the
same byte for byte, and so are the TS of FM and AM stations. Where the
receivers were corrected since (a signal with a clock off by many ppm, lost
frames, an organisation of subchannels that changes), `tests/test_air_dab.cpp`
has a signal made for that case.
