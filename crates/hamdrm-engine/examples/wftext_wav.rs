//! Waterfall text into a WAV file: `wftext_wav OUT.wav TEXT [TEXT ...]`.
fn main() {
    let mut args = std::env::args().skip(1);
    let path = args.next().expect("OUT.wav");
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: 48_000,
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut w = hound::WavWriter::create(path, spec).unwrap();
    let mut put = |v: f32| w.write_sample((v * 32767.0) as i16).unwrap();
    for text in args {
        (0..24_000).for_each(|_| put(0.0));
        for v in hamdrm_core::wftext::render(&text, 350.0, 0.2) {
            put(v);
        }
    }
    (0..96_000).for_each(|_| put(0.0));
}
