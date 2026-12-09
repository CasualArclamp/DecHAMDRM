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
| 3 | Object length L in bytes (5 to 16 777 215). |
| 2 | Kind 1: the symbol number (ESI). Kind 2: the number of symbols asked for. |
| T = P - 9 | Kind 1: the symbol. Kind 2: zeros. |
| 2 | CRC-16 CCITT over all bytes before (preset ones, inverted, as for DRM packets). |

A transfer is the set of blocks with the same transfer number, object length and P.
A receiver that sees a block of another transfer drops the transfer in progress.
Blocks of a transfer that is complete are ignored.

## 2. The object

| Bytes | Field |
|---|---|
| 1 | Length n of the file name. |
| n | File name, UTF-8. |
| L - n - 5 | The file. |
| 4 | CRC-32 (IEEE 802.3, as in zip) over all bytes before. |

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
another mode with the same P: the modes with the same code rate (QPSK, 16-QAM and
64-QAM at 3/5; 16-QAM and 64-QAM at 3/4; QPSK and 16-QAM at 1/2; BPSK and QPSK at
1/4).

## 5. The repeat request

A receiver that is not complete can send one block of kind 2 with the transfer
number, the object length and the number of symbols it asks for. Our receiver asks
for (missing symbols) / (share of good blocks so far, 1/4 at least), plus one. The
request names no symbols: any new symbols do.
