<!-- made by CasualArclamp -->
# Radiogram pages: reception statistics, `.rnei` files and carousels

A radiogram page is an HTML file that a station sends with its pictures. The page can
show how well the listener received it. The receiver writes the numbers to a
JavaScript file beside the page. The page loads that file again each second.

The idea is from [EasyDRF](https://github.com/DazDSP/EasyDRF) by Daz Man
(`Logging.cpp`). The pages of the [RNEI-RRR broadcasts](https://dazdsp.org/tech/RRR/index.html)
use it. DecHAMDRM writes the same line as EasyDRF, so those pages work with no change.
DecHAMDRM also writes a second object with more data. This is a port of the same work
in [DecDSSS](https://github.com/CasualArclamp/DecDSSS) (`docs/RXSTATS.md` there).

The code:

- `crates/hamdrm-data/src/rxstats.rs`: the statistics of each file and the `.js` text.
- `crates/hamdrm-engine/src/rnei.rs`: the `.rnei` file, the page helpers, and the
  link from the receivers to the statistics.
- `crates/hamdrm-engine/tests/carousel.rs`: a carousel through noise, end to end.

## Which files get statistics

The rule is that of EasyDRF. The name of the file must start with `RNEI`, `RCAR` or
`SWRG`, in capital letters.

| Received file | Statistics file | Objects |
|---|---|---|
| `RNEI31.html` | `RNEI31.js` | `data00`, `dechamdrm00` |
| `RCAR-x.htm` | `RCAR-x.js` | `data00`, `dechamdrm00` |
| `SWRG-123-07.jpg` | `SWRG-123.js` | `data00` to `data20`, and `dechamdrm07` |

- For `RNEI` and `RCAR`, the statistics file has the name on disk with `.js` in place
  of the extension.
- If a file of that name is there already and has the same bytes, DecHAMDRM keeps the
  name. A carousel sends a file again, and a page finds its pictures by name.
- If the file there has different bytes, DecHAMDRM saves the new file as `NAME-1.html`.
- For `SWRG`, the two digits after the last `-` are the object number.

### Names with Reed–Solomon

With Reed–Solomon (RS1 to RS4), HamDRM sends the EasyPal file scheme. That scheme keeps
only 3 characters of the extension. Thus `RNEI-demo.html` arrives as `RNEI-demo.htm`.
The page still works, because its pictures have names with 3-character extensions.
Do not give a picture a longer extension (`.avif`, `.webp`) if you send with
Reed–Solomon.

## The units: segments and blocks

| Modem | Unit | `ts` | Made again |
|---|---|---|---|
| HamDRM | MOT segment | segments of the file (data and RS parity) | data segments that RS rebuilt |
| SuperHAMDRM | block of the fountain code | the larger of the blocks received and the blocks needed | blocks lost before the file was complete |

- HamDRM with RS: the file needs `floor(total × k / 255)` segments, where `k / 255`
  is the data share of the RS level.
- The MOT lead-in sends the last segment early. A segment is *lost* only when a
  later segment came after it.
- SuperHAMDRM: any `need` good blocks rebuild the file. A pass 2 sends new blocks.
  In the example below, 5 blocks rebuild the page, and 13 blocks came in two passes.

## When the file is written

- The receiver knows the name when the first segment or the first source block with
  the name decodes.
- The receiver writes the file again after each new unit, at most one time a second.
- After 20 s with no data, or at the end of a recording, all files end
  (`time.ended`).
- A page that did not arrive complete also has a statistics file (`ok:0`).
- The receiver writes a temporary file and renames it. Thus a page never reads half
  of a file.

## The EasyDRF object

```js
data00={ok:1,SNRav:16.4,SNRmax:17.2,ts:13,gs:13,ps:13};
```

| Field | Meaning |
|---|---|
| `ok` | 1 when the file is saved |
| `SNRav`, `SNRmax` | mean and maximum SNR of the units, dB (the receiver SNR) |
| `ts` | units of the file (see the table above) |
| `gs` | good units |
| `ps` | one more than the number of the newest unit |

## The DecHAMDRM object

```js
dechamdrm00={v:1,rx:"DecHAMDRM 0.4.0",file:"RNEI-demo.html",saved:true,bytes:8846,
call:"RNEI",mode:"Super 3 (QPSK 1/2)",band:"4 kHz",bitrate:1953.3,units:"blocks",sources:[""],
snr:{av:16.4,max:17.2,min:15.9,last:16.0,needs:4.2,measured:true,margin:12.2},
frames:{total:13,good:13,lost:0,need:5,pos:13,rebuilt:0,map:"ggggggggggggg"},
time:{first:3.1,last:21.6,written:1796809154,ended:true},
hist:{t:[...],snr:[...],good:[...],lost:[...],src:[...]}};
```

The fields have the names of the `decdsss00` object, so one page reads both. The
DecDSSS fields that DecHAMDRM has no value for (`carrier`, `paths`, `snr.es`,
`snr.ebn0`) are not there.

| Field | Meaning |
|---|---|
| `units` | `segments` (HamDRM) or `blocks` (SuperHAMDRM) |
| `snr.needs` | SNR that the mode needs, dB; `measured` tells if that is a measurement |
| `snr.margin` | `av` minus `needs`, dB, or `null` |
| `frames.map` | one character for each unit: `g` good, `x` lost, `r` made again, `.` not come |

## A carousel

A station sends a page and then its pictures, all files in pass 1, then all files
again in pass 2.

- HamDRM: each file is a MOT object with a transport ID from its name. A receiver
  joins the segments of the two passes. The lead-in goes only in pass 1.
- SuperHAMDRM: each file is a fountain-code transfer. Pass 2 sends new blocks, so a
  listener who lost blocks in pass 1 gets other blocks that help.
- The receiver keeps up to 16 transfers in progress at the same time.

## The `.rnei` file

One `.rnei` file holds the page, its pictures and the transmit settings. DecDSSS and
DecHAMDRM use the same format. A `modem` line tells which program sends it. Each
program refuses the file of the other modem with a message that names it.

```
RNEI 2
modem=hamdrm
call=RNEI
ofdm=B
bandwidth=4k
super=3
guard=standard
depth=2
extra=20
qam=4
protection=1
interleave=long
rs=4
repeat=2
wfid=0
file=8846 4668a090 RNEI-demo.html
file=8777 62d0cbf7 RNEI-demo-1.jpg

(8846 bytes, then 8777 bytes)
```

- `super=off` sends HamDRM with `qam`, `protection`, `interleave` and `rs`. A
  `super` value (the index in the SuperHAMDRM ladder) sends SuperHAMDRM with
  `guard`, `depth` and `extra`.
- `bandwidth` is `narrow` (2.3 kHz), `wide` (2.5 kHz) or `4k` (SuperHAMDRM only).
- A `file` line has the length, the CRC-32 in hexadecimal and the name. The loader
  refuses a file that is cut short or damaged.
- A key that this version does not know is ignored.

### Make a `.rnei` file

- **RNEI maker**: a separate program for DecDSSS and DecHAMDRM, in its own repository
  ([RNEI-Maker](https://github.com/CasualArclamp/RNEI-Maker)). It can also make the
  pictures smaller (AVIF or WebP) to fit an air time.
- **Command line**:

```
dechamdrm pack docs/radiogram/RNEI-demo.html -o show.rnei
dechamdrm tx show.rnei -o show.wav
```

- `pack` adds the pictures that the page names, if they are beside the page.
  `--no-scan` stops this. More files can follow the page.
- The defaults are those for RNEI: callsign `RNEI`, SuperHAMDRM mode 3 on the 4 kHz
  layout, mode B, depth 2, 20 % extra, 2 passes.
- Options: `--call`, `--super N|off`, `--mode`, `--bw`, `--guard`, `--depth`,
  `--extra`, `--qam`, `--prot`, `--short`, `--rs`, `--repeat`, `--wfid`.
- `pack` prints the size of each file, its seconds in each pass and the total. It
  also tells if a name gets no statistics.
- A page that was saved from a browser has lost the first value of `data00`, and its
  script stops. `pack` puts the value back in the copy in the `.rnei` file. Your file
  does not change.

### Send it

- GUI: pick the *Carousel* kind in the Transmit panel, then *Open .rnei…*. You can
  also drop a `.rnei` file on the window. A bar shows each file in each pass. *SEND*
  or *TX to file…* sends it. *Change in RNEI maker* opens the file in the RNEI maker,
  if `rnei-maker.exe` is beside `dechamdrm-gui.exe`.
- CLI: `dechamdrm tx FILE.rnei` uses the settings in the file.

## See the numbers

- GUI: the *Report* tab in the middle shows one row for each received file: its
  map, good, lost and made-again units, SNR and margin. *Open page* opens the
  received page in the browser.
- CLI: `dechamdrm rx` prints the report when it stops. `dechamdrm rx --engine FILE.wav`
  runs the recording through the same engine as the GUI (SuperHAMDRM too).
- [radiogram/RNEI-demo.html](radiogram/RNEI-demo.html) is the example page from
  DecDSSS. It reads `decdsss00` or `dechamdrm00`.

*Measured* (`tests/carousel.rs`, 2026-12-14): the demo page and three pictures, two
passes. SuperHAMDRM mode 3, 4 kHz, at 12 dB SNR: all four files saved, no unit lost.
HamDRM 2.5 kHz with RS2 at 15 dB: all saved, the page as `.htm`. SuperHAMDRM at 8 dB
with 12 s of silence in pass 1: all saved in pass 2, with lost blocks in the report.

All text from the air (callsign, file name) is escaped in the file.
