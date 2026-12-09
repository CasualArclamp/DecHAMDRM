# SuperHAMDRM file layer — specification

Scope: how a file goes into the blocks of the SuperHAMDRM groups. The groups, the
modes and the codes are in `docs/DESIGN.md`, section *SuperHAMDRM*. This layer is our
own design; it replaces the MOT segments, the RS file code and the BSR of HamDRM
(`app.md`). Code: `crates/hamdrm-data/src/fountain.rs` and `superfile.rs`.

All numbers of more than one byte have the most significant byte first.

## 1. The block

One LDPC block of a group carries P payload bytes (`Modcod::payload_bytes`: 384 for
rate 1/4, 654 for 1/3, 879 for 1/2, 1194 for 3/5, 1329 for 2/3, 1464 for 3/4, 1644
for 5/6). Each block is:

| Bytes | Field |
|---|---|
| 1 | Kind: 1 = symbol, 2 = repeat request. Other values: not a block of this layer. |
| 1 | Transfer number. The sender changes it for each new file. |
| 3 | Object length L in bytes (5 to 1 536 000). |
| 2 | Kind 1: the number (ESI) of the first symbol. Kind 2: the number of symbols asked for. |
| P - 9 | Kind 1: floor((P - 9) / T) symbols of T bytes, with successive numbers; zeros fill the rest. Kind 2: zeros. |
| 2 | CRC-16 CCITT over all bytes before (preset ones, inverted, as for DRM packets). |

The symbol size T does not depend on P, so the mode can change in the middle of
a file. T = 125 · m bytes, with m = ceil(L / 512 000), 1 to 3. A block thus has 3
(rate 1/4), 5, 6, 9, 10, 11 or 13 (rate 5/6) symbols of 125 bytes.

A transfer is the set of blocks with the same transfer number and object length.
A receiver that sees a block of another transfer drops the transfer in progress.
Blocks of a transfer that is complete are ignored.

## 2. The object

| Bytes | Field |
|---|---|
| 1 | Length n of the file name. |
| n | File name, UTF-8. |
| L - n - 5 | The file. |
| 4 | CRC-32 (IEEE 802.3, as in zip) over all bytes before. |

### 2.1 Compressed object

The sender compresses the file with LZMA2 and with PPMd (variant I, model orders
3, 4, 6, 8 and 16) and keeps the smallest result. If the object is then shorter,
it has this form. A file that does not get smaller (JPEG, JPEG 2000, ZIP) stays
in the plain form, so a picture can still show while it arrives. Files above
2 MiB stay plain.

| Bytes | Field |
|---|---|
| 1 | 0 (a plain object with a file name never starts with 0). |
| 1 | 0xC5. |
| 1 | Method: 1 = LZMA2, 2 = PPMd variant I. |
| 2 | LZMA2: log2 of the dictionary size, then 0. PPMd: the model order, then log2 of the model memory. Sizes from 2^12 to 2^26. |
| 4 | Length of the file, big endian. |
| 1 | Length n of the file name. |
| n | File name, UTF-8. |
| … | The compressed bytes: a raw LZMA2 stream, or a PPMd stream without end mark (restore method: restart). |
| 4 | CRC-32 over all bytes before. |

A receiver that cannot expand the bytes reads the object as a plain one. The code
is `crates/hamdrm-data/src/compress.rs`, from DecDSSS. A receiver of version
0.3.0 or older shows a compressed object as a file without a name.

## 3. The fountain code

The object is K = ceil(L / T) source symbols of T bytes; zeros fill the last one. K
is 4096 at most. The code is a systematic random linear code over GF(256), field
polynomial 0x11D (x⁸ + x⁴ + x³ + x² + 1), the field of the EasyPal RS code.

- ESI < K: the symbol is source symbol number ESI.
- ESI ≥ K: a repair symbol. Byte i of it is the sum over j of c(j) · (byte i of
  source symbol j) in GF(256).

Coefficient c(j), j = 0 to K - 1, is the low byte of
`mix(ESI · 0x9E3779B1 + K · 0x85EBCA6B + j)`, all modulo 2³², with

```
mix(x): x ^= x >> 16; x *= 0x85EBCA6B; x ^= x >> 13; x *= 0xC2B2AE35; x ^= x >> 16
```

(the last step of MurmurHash3). Test values: ESI 4, K 4 gives 55, 87, 5, 178; ESI
65 535, K 3 gives 243, 120, 246.

The receiver needs K symbols that are linearly independent. K received symbols are
enough with a probability of 99.6 %, K + 1 with 99.998 %. The object is the first L
bytes of the source symbols.

## 4. The sender

The sender sends ESI 0, 1, 2, … in the blocks of successive groups: first the file
itself, then repair symbols for as long as it likes. It fills all blocks of a group.
After 65 535 the number starts again at 0.

A repeat is more symbols with numbers above those already sent. The repeat can use
any mode.

The sender can change the mode between two groups. With an interleaver over D
groups it first sends D - 1 groups without data in the old mode. The receiver
follows the group header; a change between a BPSK mode and another mode changes
the group length (31 and 16 frames), and the receiver then looks for a header of
the other length where the last group ended.

The sender can also change the guard interval after a group. The FAC of the last
two frames of the group and of one more frame without data announce it
(`docs/DESIGN.md`, *Guard interval change during a transmission*).

## 5. The repeat request

A receiver that is not complete can send one block of kind 2 with the transfer
number, the object length and the number of symbols it asks for. Our receiver asks
for (missing symbols) / (share of good blocks so far, 1/4 at least), plus one. The
request names no symbols: any new symbols do.
