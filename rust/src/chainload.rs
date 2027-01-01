// SPDX-License-Identifier: GPL-2.0-or-later
#![deny(unsafe_op_in_unsafe_fn)]

use crate::ab::{self, SlotTarget};
use crate::c_size_t;
use crate::gpt;
use crate::nvme;
use crate::println;
use alloc::vec::Vec;
use core::ffi::{c_char, c_int, c_void, CStr};
use fatfs::{FileSystem, FsOptions, Read, Seek, SeekFrom};
use uuid::Uuid;

/// Minimum plausible size for a Graviton/m1n1 Stage 2 image (vectors + entry at 0x800).
const MIN_STAGE2_SIZE: usize = 0x1000;
/// Upper bound to guard against corrupt FAT metadata exhausting Stage 1 heap.
const MAX_STAGE2_SIZE: usize = 256 * 1024 * 1024;
/// Graviton/m1n1 entrypoint offset inside a flat Stage 2 binary.
const STAGE2_ENTRY_OFFSET: usize = 0x800;

#[derive(Debug)]
pub enum Error {
    FATError(fatfs::Error<nvme::Error>),
    GPTError(gpt::Error<nvme::Error>),
    BadArgs,
    PartitionNotFound,
    InvalidImage,
    Unknown,
}

impl From<fatfs::Error<nvme::Error>> for Error {
    fn from(err: fatfs::Error<nvme::Error>) -> Error {
        Error::FATError(err)
    }
}

impl From<gpt::Error<nvme::Error>> for Error {
    fn from(err: gpt::Error<nvme::Error>) -> Error {
        Error::GPTError(err)
    }
}

#[repr(C)]
pub struct ChainloadAbInfo {
    pub active: u8,
    pub slot: u8,
    pub confirmed: u8,
    pub tries_left: u8,
    pub rolled_back: u8,
    pub _reserved: [u8; 3],
    pub part_uuid: [u8; 37],
}

impl ChainloadAbInfo {
    fn inactive() -> Self {
        Self {
            active: 0,
            slot: 0,
            confirmed: 0,
            tries_left: 0,
            rolled_back: 0,
            _reserved: [0; 3],
            part_uuid: [0; 37],
        }
    }

    fn from_slot(target: &SlotTarget, loaded_uuid: Uuid) -> Self {
        let mut uuid_buf = [0u8; 37];
        let mut encode_buf = Uuid::encode_buffer();
        let s = loaded_uuid.hyphenated().encode_lower(&mut encode_buf);
        let bytes = s.as_bytes();
        let n = bytes.len().min(36);
        uuid_buf[..n].copy_from_slice(&bytes[..n]);
        uuid_buf[n] = 0;

        Self {
            active: 1,
            slot: target.slot,
            confirmed: if target.entry.is_confirmed() { 1 } else { 0 },
            tries_left: target.entry.tries_left,
            rolled_back: if target.rolled_back { 1 } else { 0 },
            _reserved: [0; 3],
            part_uuid: uuid_buf,
        }
    }
}

fn validate_stage2_image(buf: &[u8]) -> bool {
    if buf.len() < MIN_STAGE2_SIZE {
        println!("chainload: image too small ({} bytes)", buf.len());
        return false;
    }
    let entry_word = u32::from_le_bytes([
        buf[STAGE2_ENTRY_OFFSET],
        buf[STAGE2_ENTRY_OFFSET + 1],
        buf[STAGE2_ENTRY_OFFSET + 2],
        buf[STAGE2_ENTRY_OFFSET + 3],
    ]);
    if entry_word == 0 || entry_word == 0xffff_ffff {
        println!(
            "chainload: image entry word at 0x{:x} looks invalid (0x{:08x})",
            STAGE2_ENTRY_OFFSET, entry_word
        );
        return false;
    }
    true
}

fn load_file_from_partition(
    pt: &mut gpt::GPT<nvme::NVMEStorage>,
    part_uuid: Uuid,
    path: &str,
) -> Result<Vec<u8>, Error> {
    println!("Searching for partition UUID: {}", part_uuid);
    let part = pt
        .find_by_partuuid(part_uuid)?
        .ok_or(Error::PartitionNotFound)?;

    let offset = part.get_starting_lba();
    println!("Partition offset: {}, loading {}", offset, path);

    let storage = nvme::NVMEStorage::new(1, offset);
    let opts = FsOptions::new().update_accessed_date(false);

    let fs = FileSystem::new(storage, opts)?;
    let mut file = fs.root_dir().open_file(path)?;

    let size_u64 = file.seek(SeekFrom::End(0))?;
    if size_u64 < MIN_STAGE2_SIZE as u64 || size_u64 > MAX_STAGE2_SIZE as u64 {
        println!("chainload: invalid file size {}", size_u64);
        return Err(Error::InvalidImage);
    }
    let size = size_u64 as usize;
    file.seek(SeekFrom::Start(0))?;

    println!("File size: {}", size);

    let mut buf: Vec<u8> = vec![0; size];
    let mut slice = &mut buf[..];
    while !slice.is_empty() {
        let read = file.read(slice)?;
        if read == 0 {
            println!("chainload: unexpected EOF while reading {}", path);
            return Err(Error::InvalidImage);
        }
        slice = &mut slice[read..];
    }

    if !validate_stage2_image(&buf) {
        return Err(Error::InvalidImage);
    }

    println!("File read successfully");
    Ok(buf)
}

fn resolve_slot_target<'a>(
    target: &'a SlotTarget,
    default_esp: Uuid,
    default_path: &'a str,
) -> (Uuid, &'a str) {
    let uuid = if target.entry.part_uuid.is_nil() {
        default_esp
    } else {
        target.entry.part_uuid
    };
    let path = target.entry.path_str().unwrap_or(default_path);
    (uuid, path)
}

fn load_image_ab(
    spec: &str,
    ab_state_spec: Option<&str>,
) -> Result<(Vec<u8>, ChainloadAbInfo), Error> {
    println!("Chainloading {}", spec);

    let mut args = spec.split(';');
    let esp_uuid = Uuid::parse_str(args.next().ok_or(Error::BadArgs)?).or(Err(Error::BadArgs))?;
    let default_path = args.next().ok_or(Error::BadArgs)?;
    if default_path.is_empty() {
        return Err(Error::BadArgs);
    }

    let storage = nvme::NVMEStorage::new(1, 0);
    let mut pt = gpt::GPT::new(storage)?;

    let explicit_ab_uuid = match ab_state_spec {
        Some(s) if !s.is_empty() => match Uuid::parse_str(s) {
            Ok(u) => Some(u),
            Err(_) => {
                println!("ab: ignoring invalid ab_state UUID '{}'", s);
                None
            }
        },
        _ => None,
    };

    if let Some(mut loaded) = ab::find_ab_state(&mut pt, esp_uuid, explicit_ab_uuid) {
        if let Some(plan) = ab::plan_boot(&mut loaded) {
            let (p_uuid, p_path) = resolve_slot_target(&plan.primary, esp_uuid, default_path);
            match load_file_from_partition(&mut pt, p_uuid, p_path) {
                Ok(buf) => {
                    let info = ChainloadAbInfo::from_slot(&plan.primary, p_uuid);
                    return Ok((buf, info));
                }
                Err(err) => {
                    println!(
                        "ab: failed to load slot {} ({};{}): {:?}",
                        if plan.primary.slot == 0 { "a" } else { "b" },
                        p_uuid,
                        p_path,
                        err
                    );
                }
            }

            if let Some(mut backup) = plan.backup {
                let (b_uuid, b_path) = resolve_slot_target(&backup, esp_uuid, default_path);
                println!(
                    "ab: trying backup slot {} ({};{})",
                    if backup.slot == 0 { "a" } else { "b" },
                    b_uuid,
                    b_path
                );
                match load_file_from_partition(&mut pt, b_uuid, b_path) {
                    Ok(buf) => {
                        loaded.record_load_fallback(backup.slot);
                        backup.entry = loaded.state.slots[backup.slot as usize];
                        backup.rolled_back = true;
                        let info = ChainloadAbInfo::from_slot(&backup, b_uuid);
                        return Ok((buf, info));
                    }
                    Err(err) => {
                        println!(
                            "ab: failed to load backup slot {} ({};{}): {:?}",
                            if backup.slot == 0 { "a" } else { "b" },
                            b_uuid,
                            b_path,
                            err
                        );
                    }
                }
            }

            println!("ab: A/B slot lookup failed; falling back to fixed partition");
        }
    }

    // Standard Gravity chainload path, followed by fixed-partition recovery paths.
    match load_file_from_partition(&mut pt, esp_uuid, default_path) {
        Ok(buf) => return Ok((buf, ChainloadAbInfo::inactive())),
        Err(first_err) => {
            println!(
                "chainload: default path '{}' failed ({:?}), checking fallback paths",
                default_path, first_err
            );
            for fallback in ["graviton/boot.bin", "m1n1/boot.bin"] {
                if fallback == default_path {
                    continue;
                }
                if let Ok(buf) = load_file_from_partition(&mut pt, esp_uuid, fallback) {
                    println!("chainload: recovered using fallback path '{}'", fallback);
                    return Ok((buf, ChainloadAbInfo::inactive()));
                }
            }
            Err(first_err)
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_load_image_ab(
    raw_spec: *const c_char,
    raw_ab_state: *const c_char,
    image: *mut *mut c_void,
    size: *mut c_size_t,
    ab_info_out: *mut ChainloadAbInfo,
) -> c_int {
    if raw_spec.is_null() {
        return -1;
    }
    let Ok(spec) = (unsafe { CStr::from_ptr(raw_spec) }).to_str() else {
        println!("Chainload failed: non-UTF8 spec");
        return -1;
    };
    let ab_state_spec = if raw_ab_state.is_null() {
        None
    } else {
        match (unsafe { CStr::from_ptr(raw_ab_state) }).to_str() {
            Ok(s) => Some(s),
            Err(_) => {
                println!("ab: ignoring non-UTF8 ab_state variable");
                None
            }
        }
    };

    match load_image_ab(spec, ab_state_spec) {
        Ok((buf, info)) => {
            unsafe {
                *size = buf.len();
                *image = buf.leak().as_mut_ptr() as *mut c_void;
                if !ab_info_out.is_null() {
                    *ab_info_out = info;
                }
            }
            0
        }
        Err(err) => {
            println!("Chainload failed: {:?}", err);
            -1
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_load_image(
    raw_spec: *const c_char,
    image: *mut *mut c_void,
    size: *mut c_size_t,
) -> c_int {
    unsafe { rust_load_image_ab(raw_spec, core::ptr::null(), image, size, core::ptr::null_mut()) }
}
