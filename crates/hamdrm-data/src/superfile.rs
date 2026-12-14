//! The file layer of the SuperHAMDRM modes: a file in the blocks of the groups,
//! with the fountain code of [`crate::fountain`] (`docs/spec/superfile.md`).
//!
//! Each LDPC block of a group carries some fountain symbols of the file (3 to 13,
//! as the code rate gives room), with a small header and a CRC. The symbol size
//! does not depend on the mode, so the mode can change in the middle of a file.
//! A block that does not decode is some lost symbols, and any other symbols
//! replace them: the sender only sends more symbols. There are no segment
//! numbers to ask for. A receiver that is not complete at the end asks for a number
//! of symbols ([`FileReceiver::request`]), and the sender continues
//! ([`FileSender::next_block`]).
//!
//! This layer replaces the MOT segments, the RS file code and the BSR of HamDRM.

use crate::compress::{self, Method};
use crate::crc16;
use crate::fountain::{Decoder, Encoder, MAX_SYMBOLS};

/// Bytes of a block that are not symbol data: 7 of header, 2 of CRC.
pub const BLOCK_OVERHEAD: usize = 9;
/// The unit of the fountain symbol size, bytes ([`symbol_bytes`]).
pub const UNIT: usize = 125;
/// The largest object: [`MAX_SYMBOLS`] symbols of three units.
pub const MAX_OBJECT: usize = 3 * UNIT * MAX_SYMBOLS;

/// The second byte of a compressed object ([`SuperFile::to_object`]); the first
/// one is 0.
const PACKED_MARK: u8 = 0xC5;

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
    /// The object that the fountain code carries, in the shorter of its two
    /// forms.
    ///
    /// - Plain: name length (1 byte), name (UTF-8, 255 bytes at most), file
    ///   bytes, CRC-32 of all of that.
    /// - Compressed: 0, [`PACKED_MARK`], the method (3 bytes,
    ///   `compress::Method::to_bytes`), the length of the file (4 bytes, big
    ///   endian), name length, name, the compressed bytes, CRC-32 of all of
    ///   that. LZMA2 or PPMd, whichever is smallest (`compress::best`).
    ///
    /// A file that does not get smaller (JPEG, JPEG 2000, ZIP) stays plain.
    pub fn to_object(&self) -> Vec<u8> {
        self.to_object_with().0
    }

    /// [`Self::to_object`], and the compression method if there is one.
    pub fn to_object_with(&self) -> (Vec<u8>, Option<Method>) {
        let plain = self.plain_object();
        if let Some((m, packed)) = compress::best(&self.data) {
            let name = &plain[1..1 + usize::from(plain[0])];
            let mut o = Vec::with_capacity(packed.len() + name.len() + 14);
            o.extend_from_slice(&[0, PACKED_MARK]);
            o.extend_from_slice(&m.to_bytes());
            o.extend_from_slice(&(self.data.len() as u32).to_be_bytes());
            o.push(name.len() as u8);
            o.extend_from_slice(name);
            o.extend_from_slice(&packed);
            let crc = crc32(&o);
            o.extend_from_slice(&crc.to_be_bytes());
            if o.len() < plain.len() {
                return (o, Some(m));
            }
        }
        (plain, None)
    }

    fn plain_object(&self) -> Vec<u8> {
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
        if let Some(f) = Self::from_packed(&o[..n]) {
            return Some(f);
        }
        let name_len = usize::from(*o.first()?);
        let name = std::str::from_utf8(o.get(1..1 + name_len)?).ok()?;
        Some(Self {
            name: name.to_string(),
            data: o.get(1 + name_len..n)?.to_vec(),
        })
    }
}

impl SuperFile {
    /// A compressed object without its CRC. `None` if it is not one (a plain
    /// file with no name can start with the same two bytes).
    fn from_packed(o: &[u8]) -> Option<Self> {
        if o.get(..2)? != [0, PACKED_MARK] {
            return None;
        }
        let method = Method::from_bytes(o.get(2..5)?.try_into().ok()?)?;
        let len = u32::from_be_bytes(o.get(5..9)?.try_into().ok()?) as usize;
        let name_len = usize::from(*o.get(9)?);
        let name = std::str::from_utf8(o.get(10..10 + name_len)?).ok()?;
        Some(Self {
            name: name.to_string(),
            data: compress::expand(method, o.get(10 + name_len..)?, len)?,
        })
    }
}

/// Bytes of one fountain symbol for an object of `object_len` bytes.
///
/// The size does not depend on the SuperHAMDRM mode, so a transmission can change
/// its mode in the middle of a file and a repeat can use another mode. It is
/// [`UNIT`] bytes, or 2 or 3 times that for an object that is too large for
/// [`MAX_SYMBOLS`] symbols of the smaller size. Three units fill the smallest
/// block (384 bytes).
pub fn symbol_bytes(object_len: usize) -> usize {
    UNIT * object_len.div_ceil(UNIT * MAX_SYMBOLS).clamp(1, 3)
}

/// Symbols in one block of `block_bytes` bytes, for an object of `object_len`.
pub fn symbols_per_block(object_len: usize, block_bytes: usize) -> usize {
    block_bytes.saturating_sub(BLOCK_OVERHEAD) / symbol_bytes(object_len)
}

/// What a block says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Block {
    /// Fountain symbols of a transfer: `symbols` is a whole number of symbols of
    /// [`symbol_bytes`] bytes, with the numbers `esi`, `esi + 1`, …
    Symbol {
        id: u8,
        object_len: usize,
        esi: u16,
        symbols: Vec<u8>,
    },
    /// A receiver asks the sender of transfer `id` for `count` more symbols.
    Request {
        id: u8,
        object_len: usize,
        count: u16,
    },
}

impl Block {
    /// The block of `block_bytes` bytes. The symbols must fit in `block_bytes` -
    /// [`BLOCK_OVERHEAD`] bytes; the rest is zero.
    pub fn to_bytes(&self, block_bytes: usize) -> Vec<u8> {
        let (kind, id, len, number, data): (u8, u8, usize, u16, &[u8]) = match self {
            Block::Symbol {
                id,
                object_len,
                esi,
                symbols,
            } => (KIND_SYMBOL, *id, *object_len, *esi, symbols),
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
            KIND_SYMBOL => {
                let t = symbol_bytes(object_len);
                let count = (n - 7) / t;
                Some(Block::Symbol {
                    id,
                    object_len,
                    esi: number,
                    symbols: b[7..7 + count * t].to_vec(),
                })
            }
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
    next: u16,
    method: Option<Method>,
}

impl FileSender {
    /// `id` tells this transfer from the one before. `None` if the file is too
    /// large ([`MAX_OBJECT`] bytes).
    pub fn new(file: &SuperFile, id: u8) -> Option<Self> {
        let (object, method) = file.to_object_with();
        if object.len() > MAX_OBJECT {
            return None;
        }
        let enc = Encoder::new(&object, symbol_bytes(object.len()))?;
        Some(Self {
            enc,
            id,
            object_len: object.len(),
            next: 0,
            method,
        })
    }

    /// The compression method of the file, if it is compressed, and the
    /// length of the object that goes on the air.
    pub fn packed(&self) -> (Option<Method>, usize) {
        (self.method, self.object_len)
    }

    /// Source symbols of the file: the receiver needs this number of symbols.
    pub fn symbols(&self) -> usize {
        self.enc.k()
    }

    /// Symbols in one block of `block_bytes` bytes.
    pub fn per_block(&self, block_bytes: usize) -> usize {
        symbols_per_block(self.object_len, block_bytes)
    }

    /// Symbols made so far.
    pub fn sent(&self) -> u16 {
        self.next
    }

    /// Continue at symbol `esi`.
    pub fn set_next(&mut self, esi: u16) {
        self.next = esi;
    }

    /// The next block, of `block_bytes` bytes (the payload of one LDPC block,
    /// `hamdrm_super::Modcod::payload_bytes`; it can change from block to block).
    /// The first [`Self::symbols`] symbols are the file itself, all later ones
    /// are repair symbols.
    pub fn next_block(&mut self, block_bytes: usize) -> Vec<u8> {
        let esi = self.next;
        let mut symbols = Vec::new();
        for _ in 0..self.per_block(block_bytes) {
            symbols.extend(self.enc.symbol(self.next));
            self.next = self.next.wrapping_add(1);
        }
        Block::Symbol {
            id: self.id,
            object_len: self.object_len,
            esi,
            symbols,
        }
        .to_bytes(block_bytes)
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

/// The transfer that a block belongs to: the sender's number for the file and
/// the length of its object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Key {
    pub id: u8,
    pub object_len: usize,
}

impl Block {
    /// The transfer of a symbol block.
    pub fn key(&self) -> Option<Key> {
        match self {
            Block::Symbol { id, object_len, .. } => Some(Key {
                id: *id,
                object_len: *object_len,
            }),
            Block::Request { .. } => None,
        }
    }
}

/// Transfers in progress that a receiver keeps at most. A carousel sends pass 1
/// of every file, then pass 2 of every file: the symbols of pass 1 must still be
/// there when pass 2 of the same file comes. The oldest transfer goes first.
pub const LIVE_TRANSFERS: usize = 16;
/// Complete transfers that a receiver remembers, so that their later blocks
/// (the next pass of a carousel) do not start them again.
const DONE_KEPT: usize = 64;

/// What [`FileReceiver::push`] reports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FileEvent {
    /// The first block of a new transfer: `symbols` symbols are necessary.
    Started { id: u8, symbols: usize },
    /// The file is complete.
    Done(SuperFile),
    /// All symbols are there but the file CRC is bad. The transfer starts again.
    Failed,
}

/// One transfer in progress.
#[derive(Debug)]
struct Transfer {
    key: Key,
    dec: Decoder,
    good: usize,
    lost: usize,
    /// The first source symbol (ESI 0), once it came: the front of the object,
    /// with the name of the file.
    front: Option<Vec<u8>>,
}

/// Collects the blocks of the transfers and gives the files.
///
/// Several transfers can be in progress at one time ([`LIVE_TRANSFERS`]). The
/// newest transfer that sent a block is the *current* one: [`Self::progress`],
/// [`Self::blocks`] and [`Self::request`] are about it, and a lost block counts
/// against it (a block that does not decode does not tell its transfer).
#[derive(Debug, Default)]
pub struct FileReceiver {
    /// Oldest first.
    live: Vec<Transfer>,
    current: Option<Key>,
    /// Complete transfers, oldest first.
    done: std::collections::VecDeque<Key>,
    /// The last complete transfer: its key, good and lost blocks.
    finished: Option<(Key, usize, usize)>,
}

impl FileReceiver {
    pub fn new() -> Self {
        Self::default()
    }

    fn current(&self) -> Option<&Transfer> {
        let key = self.current?;
        self.live.iter().find(|t| t.key == key)
    }

    /// The transfer of the newest good block, if it is in progress or complete.
    pub fn current_key(&self) -> Option<Key> {
        self.current
    }

    /// (independent symbols, necessary symbols) of the current transfer.
    pub fn progress(&self) -> Option<(usize, usize)> {
        self.current().map(|t| (t.dec.rank(), t.dec.k()))
    }

    /// (good blocks, lost blocks) since the current transfer started.
    pub fn blocks(&self) -> (usize, usize) {
        match (self.current(), self.finished) {
            (Some(t), _) => (t.good, t.lost),
            (None, Some((k, good, lost))) if Some(k) == self.current => (good, lost),
            _ => (0, 0),
        }
    }

    /// The name of the file of transfer `key`, if its first source symbol came
    /// and holds all of the name.
    pub fn name(&self, key: Key) -> Option<String> {
        let t = self.live.iter().find(|t| t.key == key)?;
        name_in_front(t.front.as_deref()?)
    }

    /// One block of a group: its payload, or `None` if it did not decode.
    pub fn push(&mut self, block: Option<&[u8]>) -> Option<FileEvent> {
        let Some(Block::Symbol {
            id,
            object_len,
            esi,
            symbols,
        }) = block.and_then(Block::parse)
        else {
            let key = self.current;
            if let Some(t) = self.live.iter_mut().find(|t| Some(t.key) == key) {
                t.lost += 1;
            }
            return None;
        };
        let key = Key { id, object_len };
        if self.done.contains(&key) {
            self.current = Some(key);
            return None;
        }
        let t = symbol_bytes(object_len);
        let mut event = None;
        let at = match self.live.iter().position(|x| x.key == key) {
            Some(i) => i,
            None => {
                let k = object_len.div_ceil(t);
                if object_len < 5 || k > MAX_SYMBOLS {
                    return None;
                }
                let dec = Decoder::new(k, t)?;
                if self.live.len() == LIVE_TRANSFERS {
                    self.live.remove(0);
                }
                self.live.push(Transfer {
                    key,
                    dec,
                    good: 0,
                    lost: 0,
                    front: None,
                });
                event = Some(FileEvent::Started { id, symbols: k });
                self.live.len() - 1
            }
        };
        self.current = Some(key);
        let tr = &mut self.live[at];
        tr.good += 1;
        for (i, symbol) in symbols.chunks_exact(t).enumerate() {
            let e = esi.wrapping_add(i as u16);
            if e == 0 {
                tr.front = Some(symbol.to_vec());
            }
            tr.dec.push(e, symbol);
        }
        if let Some(mut object) = tr.dec.object() {
            object.truncate(object_len);
            self.finished = Some((key, tr.good, tr.lost));
            self.live.remove(at);
            event = Some(match SuperFile::from_object(&object) {
                Some(f) => {
                    if self.done.len() == DONE_KEPT {
                        self.done.pop_front();
                    }
                    self.done.push_back(key);
                    FileEvent::Done(f)
                }
                None => FileEvent::Failed,
            });
        }
        event
    }

    /// The block (of `block_bytes` bytes) that asks the sender for the symbols
    /// that the current transfer still needs, with a margin for the share of
    /// blocks that were lost so far, plus one. `None` if no transfer is in
    /// progress.
    pub fn request(&self, block_bytes: usize) -> Option<Vec<u8>> {
        let tr = self.current()?;
        let seen = (tr.good + tr.lost).max(1);
        // Symbols to send so that `missing` of them arrive, at the loss so far (at
        // most 3 of 4).
        let pass = (tr.good as f64 / seen as f64).max(0.25);
        let count = (tr.dec.missing() as f64 / pass).ceil() as usize + 1;
        Some(
            Block::Request {
                id: tr.key.id,
                object_len: tr.key.object_len,
                count: count.min(usize::from(u16::MAX)) as u16,
            }
            .to_bytes(block_bytes),
        )
    }
}

/// The file name at the front of an object ([`SuperFile::to_object`]), if the
/// front is long enough to hold all of it.
fn name_in_front(front: &[u8]) -> Option<String> {
    let (at, len) = if front.get(..2) == Some(&[0, PACKED_MARK]) {
        (10, usize::from(*front.get(9)?))
    } else {
        (1, usize::from(*front.first()?))
    };
    let name = std::str::from_utf8(front.get(at..at + len)?).ok()?;
    (!name.is_empty()).then(|| name.to_string())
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
    fn text_goes_compressed_and_comes_back() {
        let text: String = (0..400)
            .map(|i| {
                format!(
                    "<tr><td>VK{}ABC</td><td>7.0{:02}</td></tr>
",
                    i % 10,
                    i % 97
                )
            })
            .collect();
        let f = SuperFile {
            name: "log.html".into(),
            data: text.into_bytes(),
        };
        let (o, method) = f.to_object_with();
        assert!(method.is_some());
        assert!(
            o.len() * 4 < f.data.len(),
            "{} of {}",
            o.len(),
            f.data.len()
        );
        assert_eq!(SuperFile::from_object(&o), Some(f.clone()));
        // Through the fountain code.
        let mut tx = FileSender::new(&f, 1).unwrap();
        assert_eq!(tx.packed(), (method, o.len()));
        let mut rx = FileReceiver::new();
        let mut got = None;
        for _ in 0..200 {
            if let Some(FileEvent::Done(g)) = rx.push(Some(&tx.next_block(384))) {
                got = Some(g);
                break;
            }
        }
        assert_eq!(got, Some(f));
        // A plain file with no name that starts with the mark stays a plain file.
        let odd = SuperFile {
            name: String::new(),
            data: vec![PACKED_MARK, 1, 20, 0, 0, 0, 0, 9, 0, 1, 2, 3],
        };
        assert_eq!(SuperFile::from_object(&odd.to_object()), Some(odd));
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
    fn symbol_sizes() {
        assert_eq!(symbol_bytes(10), 125);
        assert_eq!(symbol_bytes(125 * MAX_SYMBOLS), 125);
        assert_eq!(symbol_bytes(125 * MAX_SYMBOLS + 1), 250);
        assert_eq!(symbol_bytes(375 * MAX_SYMBOLS), 375);
        // Symbols in the blocks of the code rates 1/4 to 5/6.
        let per: Vec<usize> = [384, 654, 879, 1194, 1329, 1464, 1644]
            .iter()
            .map(|&b| symbols_per_block(10, b))
            .collect();
        assert_eq!(per, [3, 5, 6, 9, 10, 11, 13]);
    }

    #[test]
    fn block_round_trip() {
        let b = Block::Symbol {
            id: 9,
            object_len: 70_000,
            esi: 300,
            symbols: vec![5; 375],
        };
        let mut bytes = b.to_bytes(384);
        assert_eq!(bytes.len(), 384);
        assert_eq!(Block::parse(&bytes), Some(b));
        bytes[20] ^= 4;
        assert_eq!(Block::parse(&bytes), None);
        assert_eq!(Block::parse(&[0u8; 384]), None);
    }

    /// Every third block is lost; the sender only continues. The block size
    /// changes in the middle of the file (a change of the mode).
    #[test]
    fn file_with_lost_blocks_and_a_mode_change() {
        let f = file(20_000);
        let mut tx = FileSender::new(&f, 1).unwrap();
        let k = tx.symbols();
        assert_eq!(k, (20_000 + 12 + 4usize).div_ceil(125));
        let mut rx = FileReceiver::new();
        let mut got = None;
        let mut blocks = 0;
        while got.is_none() {
            let size = if blocks < 20 { 384 } else { 1194 };
            let b = tx.next_block(size);
            assert_eq!(b.len(), size);
            blocks += 1;
            assert!(
                usize::from(tx.sent()) < 2 * k,
                "no file after {blocks} blocks"
            );
            let ev = rx.push((blocks % 3 != 0).then_some(&b[..]));
            match ev {
                Some(FileEvent::Done(f)) => got = Some(f),
                Some(FileEvent::Started { id, symbols }) => assert_eq!((id, symbols), (1, k)),
                Some(FileEvent::Failed) => panic!("failed"),
                None => {}
            }
        }
        assert_eq!(got, Some(f));
        // 3 symbols sent for each 2 that arrive, and no more than 2 blocks extra.
        let sent = usize::from(tx.sent());
        assert!(sent <= (k + 2) * 3 / 2 + 3 * 9, "{sent} symbols for {k}");
        // The later blocks of the same transfer do not start it again.
        assert_eq!(rx.push(Some(&tx.next_block(384))), None);
        assert_eq!(rx.progress(), None);
    }

    #[test]
    fn repeat_request() {
        let f = file(6000);
        let mut tx = FileSender::new(&f, 4).unwrap();
        let k = tx.symbols();
        let mut rx = FileReceiver::new();
        assert_eq!(rx.request(384), None);
        // The first pass: the file once, half of the blocks lost.
        let blocks = 2 * k.div_ceil(6);
        for i in 0..blocks {
            let b = tx.next_block(384);
            rx.push((i % 2 == 0).then_some(&b[..]));
        }
        let (have, need) = rx.progress().unwrap();
        assert_eq!(need, k);
        assert_eq!(have, 3 * blocks / 2);
        let req = rx.request(654).unwrap();
        assert_eq!(req.len(), 654);
        let count = tx.requested(&req).unwrap();
        // Half of the blocks pass: twice the missing symbols, plus one.
        assert_eq!(usize::from(count), (k - have) * 2 + 1);
        // A request for another transfer is not for this sender.
        let other = FileSender::new(&f, 5).unwrap();
        assert_eq!(other.requested(&req), None);
        // The repeat in another mode, with the same loss.
        let mut done = None;
        for i in 0..usize::from(count).div_ceil(5) {
            let b = tx.next_block(654);
            if let Some(FileEvent::Done(f)) = rx.push((i % 2 == 0).then_some(&b[..])) {
                done = Some(f);
            }
        }
        assert_eq!(done, Some(f));
        // The counts of the complete file stay for the log.
        let (good, lost) = rx.blocks();
        assert!(good > 0 && lost > 0, "{good} good, {lost} lost");
    }

    #[test]
    fn a_new_transfer_becomes_the_current_one() {
        let (a, b) = (file(3000), file(4000));
        let mut ta = FileSender::new(&a, 1).unwrap();
        let mut tb = FileSender::new(&b, 2).unwrap();
        let mut rx = FileReceiver::new();
        for _ in 0..4 {
            rx.push(Some(&ta.next_block(384)));
        }
        assert_eq!(rx.progress().map(|p| p.0), Some(12));
        let mut done = None;
        for _ in 0..tb.symbols().div_ceil(3) {
            if let Some(FileEvent::Done(f)) = rx.push(Some(&tb.next_block(384))) {
                done = Some(f);
            }
        }
        assert_eq!(done, Some(b));
    }

    /// A carousel: pass 1 of two files with half of the blocks lost, then pass 2
    /// of each. The symbols of pass 1 still count in pass 2.
    #[test]
    fn a_carousel_keeps_the_symbols_of_the_first_pass() {
        let files = [file(3000), file(5000)];
        let mut tx: Vec<FileSender> = files
            .iter()
            .enumerate()
            .map(|(i, f)| FileSender::new(f, i as u8 + 1).unwrap())
            .collect();
        let mut rx = FileReceiver::new();
        // Pass 1: each file once (k symbols), every second block lost.
        for t in tx.iter_mut() {
            for i in 0..t.symbols().div_ceil(3) {
                let b = t.next_block(384);
                if let Some(FileEvent::Done(_)) = rx.push((i % 2 == 0).then_some(&b[..])) {
                    panic!("half of pass 1 is not enough");
                }
            }
        }
        // The name is known from the first source symbol.
        let key = Key {
            id: 1,
            object_len: files[0].to_object().len(),
        };
        assert_eq!(rx.name(key).as_deref(), Some("picture.jp2"));
        // Pass 2: half of each file again (new symbols), nothing lost.
        let mut done = Vec::new();
        for t in tx.iter_mut() {
            for _ in 0..t.symbols().div_ceil(6) + 1 {
                if let Some(FileEvent::Done(f)) = rx.push(Some(&t.next_block(384))) {
                    done.push(f);
                }
            }
        }
        assert_eq!(done, files);
        // A third pass does not start a complete file again.
        assert_eq!(rx.push(Some(&tx[0].next_block(384))), None);
    }

    #[test]
    fn the_name_of_a_compressed_file_is_in_its_front() {
        let f = SuperFile {
            name: "RNEI31.html".into(),
            data: b"<p>radiogram</p>".repeat(300),
        };
        let (o, m) = f.to_object_with();
        assert!(m.is_some());
        assert_eq!(
            name_in_front(&o[..o.len().min(125)]).as_deref(),
            Some("RNEI31.html")
        );
        assert_eq!(
            name_in_front(&f.plain_object()[..125]).as_deref(),
            Some("RNEI31.html")
        );
        assert_eq!(name_in_front(&[40, b'a']), None);
    }

    #[test]
    fn too_large() {
        assert!(FileSender::new(&file(MAX_OBJECT), 0).is_none());
        assert!(FileSender::new(&file(MAX_OBJECT - 100), 0).is_some());
    }
}
