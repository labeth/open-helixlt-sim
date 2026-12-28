// ENGMODEL-OWNER-UNIT: FU-CLI
//! The `host-image:` line of a run, one in each: which host image the simulator starts first. A log can
//! then show that an update went through the update service of a certain image, and not only that somebody
//! said so. It comes at the start, or with the loader model at the first start of an image.

use crate::emmc_cut::hex;
use board::helix::HelixBoard;
use board::hostmodel::FirstImage;
use devices::emmc::Partition;
use devices::store::Reader;
use sha2::{Digest, Sha256};
use std::path::Path;

type Host = board::host::HostChip<board::core::Armv7mCore>;

// TRLC-LINKS: REQ-SIM-113
/// The line for the file `given` (`--host`).
fn given_line(given: &Path) -> Option<String> {
    Some(line("given", &std::fs::read(given).ok()?))
}

// TRLC-LINKS: REQ-SIM-113
/// The line for the bytes `img` of host copy `n`.
fn record_line(n: u32, img: &[u8]) -> String {
    line(&format!("record {n}"), img)
}

// TRLC-LINKS: REQ-SIM-113
/// The line for the image `img` that came from `from`.
fn line(from: &str, img: &[u8]) -> String {
    format!("host-image: {from} sha256={}", hex(&Sha256::digest(img)))
}

// TRLC-LINKS: REQ-SIM-113
/// What the board starts: the file `given` (`--host`), or host copy 0 of the eMMC as the run found it.
/// `None`: there is no valid copy 0.
fn started(given: Option<&Path>, hb: &mut HelixBoard) -> Option<String> {
    if let Some(p) = given {
        return given_line(p);
    }
    let host = hb.board.get_mut::<Host>(hb.ids.host)?;
    let store = host.emmc.as_mut()?.store(Partition::User)?;
    let was = store.set_reader(Reader::Sim("host-image-line"));
    let mut read = |at: u64, b: &mut [u8]| store.read(at, b);
    let img = board::storage::read_record(&mut read, 0);
    store.set_reader(was);
    let img = img?;
    Some(record_line(0, &img))
}

// TRLC-LINKS: REQ-SIM-113
/// The line of a run whose loader model has started an image since the last call; once in a run.
fn first_start(given: Option<&Path>, hb: &mut HelixBoard) -> Option<String> {
    let host = hb.board.get_mut::<Host>(hb.ids.host)?;
    let named = match host.log.first_image.take()? {
        FirstImage::Given => given.and_then(given_line),
        FirstImage::Copy(n, img) => Some(record_line(n, &img)),
    };
    Some(named.unwrap_or_else(|| NOT_KNOWN.into()))
}

const NOT_KNOWN: &str = "host-image: not known";

/// The line of a run in which the loader model has to start an image: printed when it does.
#[derive(Debug)]
pub(crate) struct Waiting(bool);

impl Waiting {
    // TRLC-LINKS: REQ-SIM-113
    pub(crate) fn new(a: &crate::RunArgs) -> Self {
        Waiting(a.host_opts.loader_chooses())
    }

    // TRLC-LINKS: REQ-SIM-113
    /// Print the line if the image has started.
    pub(crate) fn look(&mut self, a: &crate::RunArgs, hb: &mut HelixBoard) {
        if let Some(l) = self.0.then(|| first_start(a.host.as_deref(), hb)).flatten() {
            eprintln!("{l}");
            self.0 = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-113
    /// The run ends: say so if it has seen no first start.
    pub(crate) fn end(&mut self, resumed: bool) {
        if std::mem::take(&mut self.0) {
            let why = match resumed {
                true => "not known, no first start since the snapshot",
                false => "none, the loader started no image",
            };
            eprintln!("host-image: {why}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-113
/// Print the line at the start of the run, unless the loader model has to choose the image
/// ([`Waiting`]). A run that starts at the boot ROM (`--spifi`) cannot name its image, as the loader
/// there chooses it.
pub(crate) fn print(a: &crate::RunArgs, hb: &mut HelixBoard) {
    if a.host_opts.loader_chooses() {
        return;
    }
    let text = match a.spifi {
        Some(_) => None,
        None => started(a.host.as_deref(), hb),
    };
    eprintln!("{}", text.as_deref().unwrap_or(NOT_KNOWN));
}

#[cfg(test)]
mod tests {
    use super::*;
    use board::assemble::{build, EmmcSource, Firmware};
    use board::package::{Package, Record};

    // TRLC-LINKS: REQ-SIM-113
    #[test]
    fn the_line_names_the_image_by_its_checksum() {
        assert_eq!(
            line("record 0", b"abc"),
            "host-image: record 0 sha256=\
             ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    // TRLC-LINKS: REQ-SIM-113
    #[test]
    fn a_run_names_host_copy_0_or_the_given_file() {
        let segment = |fill| board::image::Segment {
            addr: 0x1000_0000,
            data: vec![fill; 64],
        };
        let img = |fill| board::image::build_host_image(&[segment(fill)], 0x1000_0001, 0);
        let rec = |index, image: Vec<u8>| Record {
            index,
            version: 0x0100_0000,
            kind: 2,
            crc: devices::png::crc32(&image),
            image,
        };
        let board = |emmc| {
            let fw = Firmware {
                emmc,
                host: None,
                panel_flash: None,
                parts: Default::default(),
                spifi_image: None,
            };
            let opts = board::wiring::BoardOptions {
                emmc_sectors: board::storage::MIN_SECTORS,
                ..Default::default()
            };
            build(fw, opts).unwrap()
        };
        let pkg = Package {
            records: vec![rec(0, img(1)), rec(1, img(2))],
        };
        let mut hb = board(EmmcSource::Package(Box::new(pkg)));
        assert_eq!(started(None, &mut hb), Some(line("record 0", &img(1))));
        let file = std::env::temp_dir().join(format!("host-image-{}", std::process::id()));
        std::fs::write(&file, img(3)).unwrap();
        assert_eq!(started(Some(&file), &mut hb), Some(line("given", &img(3))));
        std::fs::remove_file(&file).unwrap();
        assert_eq!(started(None, &mut board(EmmcSource::Empty)), None);
    }
}
