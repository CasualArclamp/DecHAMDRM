//! The file layer of the SuperHAMDRM modes: a file in the blocks of the groups,
//! with the fountain code of [`crate::fountain`] (`docs/spec/superfile.md`).
//!
//! Each LDPC block of a group carries one fountain symbol of the file, with a small
//! header and a CRC. A block that does not decode is one lost symbol, and any other
//! symbol replaces it: the sender only sends more symbols. There are no segment
//! numbers to ask for. A receiver that is not complete at the end asks for a number
//! of symbols ([`FileReceiver::request`]), and the sender continues
//! ([`FileSender::next_block`]).
//!
//! This layer replaces the MOT segments, the RS file code and the BSR of HamDRM.

use crate::crc16;
use crate::fountain::{Decoder, Encoder, MAX_SYMBOLS};

/// Bytes of a block that are not symbol data: 7 of header, 2 of CRC.
pub const BLOCK_OVERHEAD: usize = 9;
/// The largest object (the length field has 24 bits).
pub const MAX_OBJECT: usize = (1 << 24) - 1;

const KIND_SYMBOL: u8 = 1;
const KIND_REQUEST: u8 = 2;

/// CRC-32 (IEEE 802.3: polynomial 0x04C11DB7 reflected, preset ones, inverted), as
/// in zip and PNG.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 & (!(crc & 1)).wrapping_add(1));
        }
    }
    !crc
}

/// A file with its name.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SuperFile {
    pub name: String,
    pub data: Vec<u8>,
}

impl SuperFile {
    /// The object that the fountain code carries: name length (1 byte), name
    /// (UTF-8, 255 bytes at most), file bytes, CRC-32 of all of that.
    pub fn to_object(&self) -> Vec<u8> {
        let mut name = self.name.as_str();
        while name.len() > 255 {
            let mut cut = 255;
            while !name.is_char_boundary(cut) {
                cut -= 1;
            }
            name = &name[..cut];
        }
        let mut o = Vec::with_capacity(self.data.len() + name.len() + 5);
        o.push(name.len() as u8);
        o.extend_from_slice(name.as_bytes());
        o.extend_from_slice(&self.data);
        let crc = crc32(&o);
        o.extend_from_slice(&crc.to_be_bytes());
        o
    }

    /// `None` on a bad CRC or a bad name.
    pub fn from_object(o: &[u8]) -> Option<Self> {
        let n = o.len().checked_sub(4)?;
        if crc32(&o[..n]).to_be_bytes() != o[n..] {
            return None;
        }
        let name_len = usize::from(*o.first()?);
        let name = std::str::from_utf8(o.get(1..1 + name_len)?).ok()?;
        Some(Self {
            name: name.to_string(),
            data: o.get(1 + name_len..n)?.to_vec(),
        })
    }
}

/// What a block says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Block {
    /// One fountain symbol of a transfer.
    Symbol {
        id: u8,
        object_len: usize,
        esi: u16,
        symbol: Vec<u8>,
    },
    /// A receiver asks the sender of transfer `id` for `count` more symbols.
    Request {
        id: u8,
        object_len: usize,
        count: u16,
    },
}

impl Block {
    /// The block of `block_bytes` bytes. A symbol must have `block_bytes` -
    /// [`BLOCK_OVERHEAD`] bytes.
    pub fn to_bytes(&self, block_bytes: usize) -> Vec<u8> {
        let (kind, id, len, number, data): (u8, u8, usize, u16, &[u8]) = match self {
            Block::Symbol {
                id,
                object_len,
                esi,
                symbol,
            } => (KIND_SYMBOL, *id, *object_len, *esi, symbol),
            Block::Request {
                id,
                object_len,
                count,
            } => (KIND_REQUEST, *id, *object_len, *count, &[]),
        };
        let mut b = Vec::with_capacity(block_bytes);
        b.push(kind);
        b.push(id);
        b.extend_from_slice(&(len as u32).to_be_bytes()[1..]);
        b.extend_from_slice(&number.to_be_bytes());
        b.extend_from_slice(data);
        b.resize(block_bytes - 2, 0);
        let crc = crc16(&b);
        b.extend_from_slice(&crc.to_be_bytes());
        b
    }

    /// `None` on a bad CRC or an unknown kind.
    pub fn parse(b: &[u8]) -> Option<Self> {
        let n = b.len().checked_sub(2)?;
        if n < 7 || crc16(&b[..n]).to_be_bytes() != b[n..] {
            return None;
        }
        let id = b[1];
        let object_len = u32::from_be_bytes([0, b[2], b[3], b[4]]) as usize;
        let number = u16::from_be_bytes([b[5], b[6]]);
        match b[0] {
            KIND_SYMBOL => Some(Block::Symbol {
                id,
                object_len,
                esi: number,
                symbol: b[7..n].to_vec(),
            }),
            KIND_REQUEST => Some(Block::Request {
                id,
                object_len,
                count: number,
            }),
            _ => None,
        }
    }
}

/// Makes the blocks of one file, without end.
#[derive(Debug, Clone)]
pub struct FileSender {
    enc: Encoder,
    id: u8,
    object_len: usize,
    block_bytes: usize,
    next: u16,
}

impl FileSender {
    /// `block_bytes` is the payload of one LDPC block
    /// (`hamdrm_super::Modcod::payload_bytes`); `id` tells this transfer from the
    /// one before. `None` if the file is too large for this block size
    /// ([`MAX_SYMBOLS`] symbols, [`MAX_OBJECT`] bytes).
    pub fn new(file: &SuperFile, block_bytes: usize, id: u8) -> Option<Self> {
        let object = file.to_object();
        if object.len() > MAX_OBJECT {
            return None;
        }
        let enc = Encoder::new(&object, block_bytes.checked_sub(BLOCK_OVERHEAD)?)?;
        Some(Self {
            enc,
            id,
            object_len: object.len(),
            block_bytes,
            next: 0,
        })
    }

    /// Source symbols of the file: the receiver needs this number of good blocks.
    pub fn symbols(&self) -> usize {
        self.enc.k()
    }

    /// The block size this sender was made for.
    pub fn block_bytes(&self) -> usize {
        self.block_bytes
    }

    /// Blocks made so far.
    pub fn sent(&self) -> u16 {
        self.next
    }

    /// Continue at symbol `esi` (a repeat after the sender started again: use a
    /// number above all that went out before).
    pub fn set_next(&mut self, esi: u16) {
        self.next = esi;
    }

    /// The next block. The first [`Self::symbols`] blocks are the file itself, all
    /// later ones are repair symbols.
    pub fn next_block(&mut self) -> Vec<u8> {
        let esi = self.next;
        self.next = self.next.wrapping_add(1);
        Block::Symbol {
            id: self.id,
            object_len: self.object_len,
            esi,
            symbol: self.enc.symbol(esi),
        }
        .to_bytes(self.block_bytes)
    }

    /// Is `block` a request for this transfer? Returns the number of symbols.
    pub fn requested(&self, block: &[u8]) -> Option<u16> {
        match Block::parse(block)? {
            Block::Request {
                id,
                object_len,
                count,
            } if id == self.id && object_len == self.object_len => Some(count),
            _ => None,
        }
    }
}

/// The transfer that a block belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Key {
    id: u8,
    object_len: usize,
    block_bytes: usize,
}

/// What [`FileReceiver::push`] reports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FileEvent {
    /// The first block of a new transfer: `symbols` good blocks are necessary.
    Started { id: u8, symbols: usize },
    /// The file is complete.
    Done(SuperFile),
    /// All symbols are there but the file CRC is bad. The transfer starts again.
    Failed,
}

/// Collects the blocks of a transfer and gives the file.
#[derive(Debug, Default)]
pub struct FileReceiver {
    key: Option<Key>,
    dec: Option<Decoder>,
    /// The transfer that is complete: its later blocks are not a new transfer.
    done: Option<Key>,
    good: usize,
    lost: usize,
}

impl FileReceiver {
    pub fn new() -> Self {
        Self::default()
    }

    /// (independent symbols, necessary symbols) of the transfer in progress.
    pub fn progress(&self) -> Option<(usize, usize)> {
        self.dec.as_ref().map(|d| (d.rank(), d.k()))
    }

    /// (good blocks, lost blocks) since the transfer started.
    pub fn blocks(&self) -> (usize, usize) {
        (self.good, self.lost)
    }

    /// One block of a group: its payload, or `None` if it did not decode.
    pub fn push(&mut self, block: Option<&[u8]>) -> Option<FileEvent> {
        let parsed = block.and_then(|b| Some((b.len(), Block::parse(b)?)));
        let Some((
            block_bytes,
            Block::Symbol {
                id,
                object_len,
                esi,
                symbol,
            },
        )) = parsed
        else {
            if self.dec.is_some() {
                self.lost += 1;
            }
            return None;
        };
        let key = Key {
            id,
            object_len,
            block_bytes,
        };
        if self.done == Some(key) {
            return None;
        }
        let mut event = None;
        if self.key != Some(key) {
            let k = object_len.div_ceil(symbol.len().max(1));
            if object_len < 5 || k > MAX_SYMBOLS {
                return None;
            }
            self.dec = Decoder::new(k, symbol.len());
            self.dec.as_ref()?;
            self.key = Some(key);
            self.done = None;
            (self.good, self.lost) = (0, 0);
            event = Some(FileEvent::Started { id, symbols: k });
        }
        self.good += 1;
        let dec = self.dec.as_mut()?;
        dec.push(esi, &symbol);
        if let Some(mut object) = dec.object() {
            object.truncate(object_len);
            self.dec = None;
            self.key = None;
            event = Some(match SuperFile::from_object(&object) {
                Some(f) => {
                    self.done = Some(key);
                    FileEvent::Done(f)
                }
                None => FileEvent::Failed,
            });
        }
        event
    }

    /// The block that asks the sender for the symbols that are still necessary,
    /// with a margin for the share of blocks that were lost so far, plus one.
    /// `None` if no transfer is in progress.
    pub fn request(&self) -> Option<Vec<u8>> {
        let (key, dec) = (self.key?, self.dec.as_ref()?);
        let seen = (self.good + self.lost).max(1);
        // Blocks to send so that `missing` of them arrive, at the loss so far (at
        // most 3 of 4).
        let pass = (self.good as f64 / seen as f64).max(0.25);
        let count = (dec.missing() as f64 / pass).ceil() as usize + 1;
        Some(
            Block::Request {
                id: key.id,
                object_len: key.object_len,
                count: count.min(usize::from(u16::MAX)) as u16,
            }
            .to_bytes(key.block_bytes),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn file(n: usize) -> SuperFile {
        let mut s = 7u32;
        SuperFile {
            name: "picture.jp2".into(),
            data: (0..n)
                .map(|_| {
                    s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    (s >> 24) as u8
                })
                .collect(),
        }
    }

    #[test]
    fn crc32_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn object_round_trip() {
        let f = file(1234);
        let mut o = f.to_object();
        assert_eq!(SuperFile::from_object(&o), Some(f));
        o[100] ^= 1;
        assert_eq!(SuperFile::from_object(&o), None);
        // A long name is cut at a character.
        let long = SuperFile {
            name: "é".repeat(200),
            data: vec![1, 2, 3],
        };
        let back = SuperFile::from_object(&long.to_object()).unwrap();
        assert_eq!(back.name, "é".repeat(127));
        assert_eq!(back.data, [1, 2, 3]);
    }

    #[test]
    fn block_round_trip() {
        let b = Block::Symbol {
            id: 9,
            object_len: 70_000,
            esi: 300,
            symbol: vec![5; 375],
        };
        let mut bytes = b.to_bytes(384);
        assert_eq!(bytes.len(), 384);
        assert_eq!(Block::parse(&bytes), Some(b));
        bytes[20] ^= 4;
        assert_eq!(Block::parse(&bytes), None);
        assert_eq!(Block::parse(&[0u8; 384]), None);
    }

    /// Every third block is lost; the sender only continues.
    #[test]
    fn file_with_lost_blocks() {
        let f = file(20_000);
        let mut tx = FileSender::new(&f, 384, 1).unwrap();
        let k = tx.symbols();
        assert_eq!(k, (20_000 + 12 + 4usize).div_ceil(375));
        let mut rx = FileReceiver::new();
        let mut got = None;
        let mut sent = 0;
        while got.is_none() {
            let b = tx.next_block();
            sent += 1;
            assert!(sent < 2 * k, "no file after {sent} blocks");
            let ev = rx.push((sent % 3 != 0).then_some(&b[..]));
            match ev {
                Some(FileEvent::Done(f)) => got = Some(f),
                Some(FileEvent::Started { id, symbols }) => assert_eq!((id, symbols), (1, k)),
                Some(FileEvent::Failed) => panic!("failed"),
                None => {}
            }
        }
        assert_eq!(got, Some(f));
        // 3 blocks for each 2 symbols, and no more than 2 symbols extra.
        assert!(sent <= (k + 2) * 3 / 2 + 2, "{sent} blocks for {k} symbols");
        // The later blocks of the same transfer do not start it again.
        assert_eq!(rx.push(Some(&tx.next_block())), None);
        assert_eq!(rx.progress(), None);
    }

    #[test]
    fn repeat_request() {
        let f = file(6000);
        let mut tx = FileSender::new(&f, 384, 4).unwrap();
        let k = tx.symbols();
        let mut rx = FileReceiver::new();
        assert_eq!(rx.request(), None);
        // The first pass: the file once, half of the blocks lost.
        for i in 0..k {
            let b = tx.next_block();
            rx.push((i % 2 == 0).then_some(&b[..]));
        }
        let (have, need) = rx.progress().unwrap();
        assert_eq!((have, need), (k.div_ceil(2), k));
        let req = rx.request().unwrap();
        let count = tx.requested(&req).unwrap();
        // Half of the blocks pass: twice the missing symbols, plus one.
        assert_eq!(usize::from(count), (k - have) * 2 + 1);
        // A request for another transfer is not for this sender.
        let other = FileSender::new(&f, 384, 5).unwrap();
        assert_eq!(other.requested(&req), None);
        // The repeat, with the same loss.
        let mut done = None;
        for i in 0..count {
            let b = tx.next_block();
            if let Some(FileEvent::Done(f)) = rx.push((i % 2 == 0).then_some(&b[..])) {
                done = Some(f);
            }
        }
        assert_eq!(done, Some(f));
    }

    #[test]
    fn a_new_transfer_replaces_the_old_one() {
        let (a, b) = (file(3000), file(4000));
        let mut ta = FileSender::new(&a, 384, 1).unwrap();
        let mut tb = FileSender::new(&b, 384, 2).unwrap();
        let mut rx = FileReceiver::new();
        for _ in 0..4 {
            rx.push(Some(&ta.next_block()));
        }
        assert_eq!(rx.progress().map(|p| p.0), Some(4));
        let mut done = None;
        for _ in 0..tb.symbols() {
            if let Some(FileEvent::Done(f)) = rx.push(Some(&tb.next_block())) {
                done = Some(f);
            }
        }
        assert_eq!(done, Some(b));
    }

    #[test]
    fn too_large() {
        let f = file(375 * MAX_SYMBOLS);
        assert!(FileSender::new(&f, 384, 0).is_none());
        assert!(FileSender::new(&f, 879, 0).is_some());
        assert!(FileSender::new(&file(10), 9, 0).is_none());
    }
}
