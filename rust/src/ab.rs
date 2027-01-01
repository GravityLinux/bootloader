// SPDX-License-Identifier: GPL-2.0-or-later
#![deny(unsafe_op_in_unsafe_fn)]

//! Gravity A/B boot-control state lookup, boot-attempt counting, and automatic
//! rollback for Stage 1 chainloading.
//!
//! State lives in a dedicated raw GPT partition (minimum 2 x 4 KiB sectors)
//! holding two alternating 4 KiB ping-pong records at LBA 0 and LBA 1. Each
//! record carries a magic tag, version, strictly monotonic sequence number,
//! the owning install's ESP PARTUUID, two slot descriptors (A and B), and an
//! IEEE 802.3 CRC32.
//!
//! Safety guarantees:
//! - On legacy installs without an A/B state partition, no NVMe writes occur.
//! - On normal boots of a confirmed slot, no NVMe writes occur.
//! - Stage 1 only ever writes to LBA 0 or LBA 1 of a validated A/B state
//!   partition whose starting LBA is >= 2 and whose existing record matches
//!   the install's ESP PARTUUID.
//! - Any I/O, corruption, or validation failure degrades cleanly to the
//!   alternate slot or the legacy fixed-partition chainload path.
//!
//! When an A/B slot is booted, Stage 1 exports `chosen.gravity,boot-slot`,
//! `chosen.gravity,boot-slot-confirmed`, `chosen.gravity,boot-slot-tries`,
//! `chosen.gravity,boot-partuuid`, and (on rollback) `chosen.gravity,boot-rollback=1`
//! to Stage 2. Legacy/fallback boots add none of these variables.

use crate::gpt::{GPT, PartitionEntry};
use crate::nvme::{self, SectorBuffer, SECTOR_SIZE};
use crate::println;
use core::convert::TryInto;
use uuid::Uuid;

/// Dedicated GPT partition type GUID for Gravity A/B boot-control state:
/// `7a93b6d4-4e8c-4b1a-9f25-3c8e6d10a4b2`.
pub const GRAVITY_AB_STATE_TYPE_GUID: Uuid = Uuid::from_bytes([
    0x7a, 0x93, 0xb6, 0xd4, 0x4e, 0x8c, 0x4b, 0x1a, 0x9f, 0x25, 0x3c, 0x8e, 0x6d, 0x10, 0xa4,
    0xb2,
]);

const AB_MAGIC: [u8; 8] = *b"GRAVAB01";
const AB_VERSION: u32 = 1;
const NVME_NSID: u32 = 1;

pub const STATE_FLAG_ROLLED_BACK: u32 = 1 << 0;

pub const SLOT_FLAG_BOOTABLE: u8 = 1 << 0;
pub const SLOT_FLAG_CONFIRMED: u8 = 1 << 1;

pub const SLOT_PATH_LEN: usize = 128;
const SLOT_ENCODED_SIZE: usize = 0x98; // 16 + 128 + 1 + 1 + 6 = 152
const HEADER_SIZE: usize = 0x30; // 8 + 4 + 4 + 8 + 16 + 1 + 7 = 48
const CRC_OFFSET: usize = HEADER_SIZE + 2 * SLOT_ENCODED_SIZE; // 0x160 = 352
const RECORD_SIZE: usize = CRC_OFFSET + 4; // 0x164 = 356

const _: () = assert!(RECORD_SIZE <= SECTOR_SIZE);

/// IEEE 802.3 CRC32 (matches Python `zlib.crc32` and Linux `crc32_le`).
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xffff_ffff;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xedb8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

/// On-disk slot descriptor (152 bytes, little-endian):
/// - `0x00..0x10`: `part_uuid` (RFC 4122 big-endian bytes; all-zero = install ESP)
/// - `0x10..0x90`: `path` (UTF-8 NUL-terminated path; empty = `chainload=` path)
/// - `0x90`: `flags` (`SLOT_FLAG_BOOTABLE`, `SLOT_FLAG_CONFIRMED`)
/// - `0x91`: `tries_left`
/// - `0x92..0x98`: reserved (zero)
#[derive(Clone, Copy)]
pub struct SlotEntry {
    /// Target FAT partition PARTUUID, or nil (`00000000-...`) to use the install's ESP.
    pub part_uuid: Uuid,
    /// UTF-8 NUL-terminated path on the target FAT partition; empty = use chainload default.
    pub path: [u8; SLOT_PATH_LEN],
    pub flags: u8,
    pub tries_left: u8,
}

impl SlotEntry {
    pub fn is_bootable(&self) -> bool {
        (self.flags & SLOT_FLAG_BOOTABLE) != 0
    }

    pub fn is_confirmed(&self) -> bool {
        (self.flags & SLOT_FLAG_CONFIRMED) != 0
    }

    pub fn is_usable(&self) -> bool {
        self.is_bootable() && (self.is_confirmed() || self.tries_left > 0)
    }

    pub fn path_str(&self) -> Option<&str> {
        let len = self
            .path
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.path.len());
        if len == 0 {
            return None;
        }
        core::str::from_utf8(&self.path[..len]).ok()
    }

    fn decode(raw: &[u8]) -> Option<Self> {
        if raw.len() < SLOT_ENCODED_SIZE {
            return None;
        }
        let uuid_bytes: [u8; 16] = raw[0..16].try_into().ok()?;
        let mut path = [0u8; SLOT_PATH_LEN];
        path.copy_from_slice(&raw[16..16 + SLOT_PATH_LEN]);
        let flags = raw[0x90];
        let tries_left = raw[0x91];

        // If a non-empty path is provided, require valid UTF-8.
        let path_len = path.iter().position(|&b| b == 0).unwrap_or(path.len());
        if path_len > 0 && core::str::from_utf8(&path[..path_len]).is_err() {
            return None;
        }

        Some(Self {
            part_uuid: Uuid::from_bytes(uuid_bytes),
            path,
            flags,
            tries_left,
        })
    }

    fn encode(&self, out: &mut [u8]) {
        out[0..16].copy_from_slice(self.part_uuid.as_bytes());
        out[16..16 + SLOT_PATH_LEN].copy_from_slice(&self.path);
        out[0x90] = self.flags;
        out[0x91] = self.tries_left;
        out[0x92..SLOT_ENCODED_SIZE].fill(0);
    }
}

/// On-disk `GRAVAB01` ping-pong record at LBA 0 and LBA 1 (4 KiB, zero-padded,
/// little-endian; higher valid `seq` wins):
/// - `0x000..0x008`: magic `"GRAVAB01"`
/// - `0x008..0x00c`: `version` (`1`, `u32` LE)
/// - `0x00c..0x010`: `flags` (`STATE_FLAG_ROLLED_BACK`, `u32` LE)
/// - `0x010..0x018`: `seq` (strictly monotonic `u64` LE)
/// - `0x018..0x028`: `esp_uuid` (RFC 4122 big-endian bytes of install ESP PARTUUID)
/// - `0x028`: `active_slot` (`0` = A, `1` = B)
/// - `0x029..0x030`: reserved (zero)
/// - `0x030..0x0c8`: `slots[0]` (Slot A [`SlotEntry`])
/// - `0x0c8..0x160`: `slots[1]` (Slot B [`SlotEntry`])
/// - `0x160..0x164`: IEEE 802.3 CRC32 (`u32` LE) over `[0x000..0x160]`
#[derive(Clone, Copy)]
pub struct AbState {
    pub version: u32,
    pub flags: u32,
    pub seq: u64,
    pub esp_uuid: Uuid,
    pub active_slot: u8,
    pub slots: [SlotEntry; 2],
}

impl AbState {
    pub fn decode(sector: &[u8]) -> Option<Self> {
        if sector.len() < RECORD_SIZE {
            return None;
        }
        if sector[0..8] != AB_MAGIC {
            return None;
        }
        let version = u32::from_le_bytes(sector[0x08..0x0c].try_into().ok()?);
        if version != AB_VERSION {
            return None;
        }
        let stored_crc = u32::from_le_bytes(sector[CRC_OFFSET..RECORD_SIZE].try_into().ok()?);
        let computed_crc = crc32_ieee(&sector[..CRC_OFFSET]);
        if stored_crc != computed_crc {
            return None;
        }

        let flags = u32::from_le_bytes(sector[0x0c..0x10].try_into().ok()?);
        let seq = u64::from_le_bytes(sector[0x10..0x18].try_into().ok()?);
        let esp_bytes: [u8; 16] = sector[0x18..0x28].try_into().ok()?;
        let active_slot = sector[0x28];
        if active_slot > 1 {
            return None;
        }

        let slot_a = SlotEntry::decode(&sector[HEADER_SIZE..HEADER_SIZE + SLOT_ENCODED_SIZE])?;
        let slot_b = SlotEntry::decode(&sector[HEADER_SIZE + SLOT_ENCODED_SIZE..CRC_OFFSET])?;

        Some(Self {
            version,
            flags,
            seq,
            esp_uuid: Uuid::from_bytes(esp_bytes),
            active_slot,
            slots: [slot_a, slot_b],
        })
    }

    pub(crate) fn encode(&self, buf: &mut SectorBuffer) {
        buf.0.fill(0);
        buf.0[0..8].copy_from_slice(&AB_MAGIC);
        buf.0[0x08..0x0c].copy_from_slice(&self.version.to_le_bytes());
        buf.0[0x0c..0x10].copy_from_slice(&self.flags.to_le_bytes());
        buf.0[0x10..0x18].copy_from_slice(&self.seq.to_le_bytes());
        buf.0[0x18..0x28].copy_from_slice(self.esp_uuid.as_bytes());
        buf.0[0x28] = self.active_slot;
        self.slots[0].encode(&mut buf.0[HEADER_SIZE..HEADER_SIZE + SLOT_ENCODED_SIZE]);
        self.slots[1].encode(&mut buf.0[HEADER_SIZE + SLOT_ENCODED_SIZE..CRC_OFFSET]);
        let crc = crc32_ieee(&buf.0[..CRC_OFFSET]);
        buf.0[CRC_OFFSET..RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
    }
}

pub struct LoadedState {
    part_start_lba: u64,
    valid_copy_idx: u64,
    pub state: AbState,
}

impl LoadedState {
    fn persist_update(&mut self, mut next_state: AbState) -> Result<(), ()> {
        // Never touch GPT header / partition table sectors even on a malformed GPT.
        if self.part_start_lba < 2 {
            println!("ab: refusing write to unsafe LBA {}", self.part_start_lba);
            return Err(());
        }

        let Some(next_seq) = self.state.seq.checked_add(1) else {
            println!("ab: sequence counter overflow, refusing state write");
            return Err(());
        };
        next_state.seq = next_seq;

        let target_copy = self.valid_copy_idx ^ 1;
        let target_lba = self.part_start_lba.checked_add(target_copy).ok_or(())?;

        let mut buf = nvme::alloc_sector_buf();
        next_state.encode(&mut buf);

        nvme::write_sector_and_flush(NVME_NSID, target_lba, &buf)?;

        self.valid_copy_idx = target_copy;
        self.state = next_state;
        Ok(())
    }

    /// Persist a rollback after the primary slot's Stage 2 image failed to load
    /// from disk and Stage 1 fell back to `fallback_slot`.
    pub fn record_load_fallback(&mut self, fallback_slot: u8) {
        if fallback_slot > 1 {
            return;
        }
        let fb = fallback_slot as usize;
        let failed = (fallback_slot ^ 1) as usize;
        if !self.state.slots[fb].is_usable() {
            println!("ab: emergency fallback slot is not marked usable; leaving state unchanged");
            return;
        }
        let mut next = self.state;
        next.slots[failed].tries_left = 0;
        next.active_slot = fallback_slot;
        next.flags |= STATE_FLAG_ROLLED_BACK;
        if !next.slots[fb].is_confirmed() {
            next.slots[fb].tries_left = next.slots[fb].tries_left.saturating_sub(1);
        }
        if let Err(()) = self.persist_update(next) {
            println!("ab: warning: failed to persist fallback rollback state");
        }
    }
}

#[derive(Clone, Copy)]
pub struct SlotTarget {
    pub slot: u8,
    pub entry: SlotEntry,
    pub rolled_back: bool,
}

pub struct BootPlan {
    pub primary: SlotTarget,
    pub backup: Option<SlotTarget>,
}

fn slot_name(slot: u8) -> &'static str {
    if slot == 0 {
        "a"
    } else {
        "b"
    }
}

fn try_load_partition(part: &PartitionEntry, esp_uuid: Uuid) -> Option<LoadedState> {
    let start = part.get_starting_lba();
    let sectors = part.num_sectors();
    if start < 2 || sectors < 2 {
        println!(
            "ab: ignoring state partition {} (start={}, sectors={})",
            part.get_partition_guid(),
            start,
            sectors
        );
        return None;
    }

    let mut buf = nvme::alloc_sector_buf();
    let mut best: Option<(u64, AbState)> = None;

    for copy_idx in 0u64..2 {
        let Some(lba) = start.checked_add(copy_idx) else {
            continue;
        };
        if nvme::read_sector(NVME_NSID, lba, &mut buf).is_err() {
            continue;
        }
        let Some(decoded) = AbState::decode(&buf.0) else {
            continue;
        };
        if decoded.esp_uuid != esp_uuid {
            continue;
        }
        match best {
            None => best = Some((copy_idx, decoded)),
            Some((_, prev)) if decoded.seq > prev.seq => best = Some((copy_idx, decoded)),
            _ => {}
        }
    }

    best.map(|(valid_copy_idx, state)| {
        println!(
            "ab: found state partition {} (lba={}, copy={}, seq={}, active=slot_{})",
            part.get_partition_guid(),
            start,
            valid_copy_idx,
            state.seq,
            slot_name(state.active_slot)
        );
        LoadedState {
            part_start_lba: start,
            valid_copy_idx,
            state,
        }
    })
}

/// Locate the Gravity A/B boot-control state partition bound to `esp_uuid`.
///
/// If `explicit_partuuid` is provided (from `ab_state=<PARTUUID>`), only that
/// partition is inspected. Otherwise all GPT partitions matching
/// `GRAVITY_AB_STATE_TYPE_GUID` are scanned for a valid record whose
/// `esp_uuid` matches this installation's ESP.
pub fn find_ab_state<IO: fatfs::ReadWriteSeek>(
    pt: &mut GPT<IO>,
    esp_uuid: Uuid,
    explicit_partuuid: Option<Uuid>,
) -> Option<LoadedState> {
    if let Some(uuid) = explicit_partuuid {
        println!("ab: looking up explicit state partition {}", uuid);
        match pt.find_by_partuuid(uuid) {
            Ok(Some(part)) => {
                let loaded = try_load_partition(&part, esp_uuid);
                if loaded.is_none() {
                    println!("ab: explicit state partition has no valid record for this ESP");
                }
                return loaded;
            }
            Ok(None) => {
                println!("ab: explicit state partition {} not found", uuid);
                return None;
            }
            Err(err) => {
                println!("ab: GPT lookup for explicit state partition failed: {:?}", err);
                return None;
            }
        }
    }

    let candidates = match pt.find_all_by_type_guid(GRAVITY_AB_STATE_TYPE_GUID) {
        Ok(list) => list,
        Err(err) => {
            println!("ab: GPT scan for A/B state partitions failed: {:?}", err);
            return None;
        }
    };

    let mut best: Option<LoadedState> = None;
    for part in &candidates {
        if let Some(loaded) = try_load_partition(part, esp_uuid) {
            match &best {
                None => best = Some(loaded),
                Some(prev) if loaded.state.seq > prev.state.seq => best = Some(loaded),
                _ => {}
            }
        }
    }
    best
}

/// Select the primary and backup A/B slots to attempt, decrementing `tries_left`
/// (or persisting an automatic rollback) when necessary.
pub fn plan_boot(loaded: &mut LoadedState) -> Option<BootPlan> {
    let active = loaded.state.active_slot;
    let other = active ^ 1;
    let active_entry = loaded.state.slots[active as usize];
    let other_entry = loaded.state.slots[other as usize];

    if active_entry.is_usable() {
        if active_entry.is_confirmed() {
            println!("ab: booting confirmed slot_{}", slot_name(active));
            let rolled_back = (loaded.state.flags & STATE_FLAG_ROLLED_BACK) != 0;
            let backup = if other_entry.is_bootable() {
                Some(SlotTarget {
                    slot: other,
                    entry: other_entry,
                    rolled_back: true,
                })
            } else {
                None
            };
            return Some(BootPlan {
                primary: SlotTarget {
                    slot: active,
                    entry: active_entry,
                    rolled_back,
                },
                backup,
            });
        }

        // Unconfirmed slot with tries remaining: decrement before handing off.
        let mut next = loaded.state;
        next.slots[active as usize].tries_left = next.slots[active as usize]
            .tries_left
            .saturating_sub(1);
        next.flags &= !STATE_FLAG_ROLLED_BACK;

        println!(
            "ab: booting unconfirmed slot_{} (tries_left -> {})",
            slot_name(active),
            next.slots[active as usize].tries_left
        );

        match loaded.persist_update(next) {
            Ok(()) => {
                let updated_entry = loaded.state.slots[active as usize];
                let backup = if other_entry.is_bootable() {
                    Some(SlotTarget {
                        slot: other,
                        entry: other_entry,
                        rolled_back: true,
                    })
                } else {
                    None
                };
                return Some(BootPlan {
                    primary: SlotTarget {
                        slot: active,
                        entry: updated_entry,
                        rolled_back: false,
                    },
                    backup,
                });
            }
            Err(()) => {
                // Avoid an uncounted infinite boot loop if the other slot is confirmed.
                if other_entry.is_bootable() && other_entry.is_confirmed() {
                    println!(
                        "ab: state write failed; falling back to confirmed slot_{}",
                        slot_name(other)
                    );
                    return Some(BootPlan {
                        primary: SlotTarget {
                            slot: other,
                            entry: other_entry,
                            rolled_back: true,
                        },
                        backup: Some(SlotTarget {
                            slot: active,
                            entry: active_entry,
                            rolled_back: false,
                        }),
                    });
                }
                println!(
                    "ab: state write failed; proceeding with slot_{} anyway",
                    slot_name(active)
                );
                let backup = if other_entry.is_bootable() {
                    Some(SlotTarget {
                        slot: other,
                        entry: other_entry,
                        rolled_back: true,
                    })
                } else {
                    None
                };
                return Some(BootPlan {
                    primary: SlotTarget {
                        slot: active,
                        entry: active_entry,
                        rolled_back: false,
                    },
                    backup,
                });
            }
        }
    }

    // Active slot is unbootable or exhausted its tries: try automatic rollback.
    if other_entry.is_usable() {
        println!(
            "ab: slot_{} exhausted/unbootable (flags=0x{:x}, tries={}), rolling back to slot_{}",
            slot_name(active),
            active_entry.flags,
            active_entry.tries_left,
            slot_name(other)
        );
        let mut next = loaded.state;
        next.active_slot = other;
        next.flags |= STATE_FLAG_ROLLED_BACK;
        if !other_entry.is_confirmed() {
            next.slots[other as usize].tries_left =
                next.slots[other as usize].tries_left.saturating_sub(1);
        }
        if let Err(()) = loaded.persist_update(next) {
            println!("ab: warning: failed to persist automatic rollback state");
        }
        let chosen_entry = loaded.state.slots[other as usize];
        return Some(BootPlan {
            primary: SlotTarget {
                slot: other,
                entry: chosen_entry,
                rolled_back: true,
            },
            backup: None,
        });
    }

    println!(
        "ab: neither slot_a nor slot_b is usable; falling back to default chainload"
    );
    None
}
