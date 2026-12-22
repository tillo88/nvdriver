//! GP104 boards on which a GPC of the die is not present (GTX 1070, `10de:1b81`: three of four).
//!
//! Evidence class: **original-driver mmiotrace observation** plus read-only register reads,
//! owner-approved captures on one GTX 1070 (VBIOS 86.04.26.00.89, NVIDIA 580.178.04,
//! 2026-12-13 and 2026-12-22). No NVIDIA binary or firmware was disassembled for this module.
//!
//! What was observed on that board:
//! - The FLL of the first GPC (`0x1e0200`, controller id 3) answers `0xbadf2020` on its control
//!   and request registers; `0x1e0600`, `0x1e0a00` and `0x1e0e00` (ids 4, 5, 6) answer normally.
//!   `0x1e1200`, past the last GPC of a GP104, answers `0xbadf2024`.
//! - The VBIOS FLL, VIN and frequency-controller tables still list id 3.
//! - The tables the original driver sends to the PMU do not: the id 3 object is empty in the
//!   CLK_VIN_DEVICE, CLK_FLL_DEVICE and CLK_FREQ_CONTROLLER groups, its bit is clear in the group
//!   masks, the next GPC controller (id 4) is the LUT master with the remaining GPC controllers as
//!   its slaves, and the VIN sharing masks no longer name FLL id 3.
//!
//! The functions below turn the groups built from the VBIOS into the groups the original driver
//! sent on that board. After them the three groups are byte-identical to the captured ones
//! (`gtx1070_groups_equal_the_stock_tables`). They change nothing when the id is not in a group,
//! so boards with every GPC present keep the groups they had.

use nv_rs_abi::NvStatus;

const VIN_HEADER: usize = 0x30;
const VIN_RECORD: usize = 0x40;
const FLL_HEADER: usize = 0x30;
const FLL_RECORD: usize = 0x40;
const CONTROL_HEADER: usize = 0x20;
const CONTROL_RECORD: usize = 0xe0;
const OBJECTS: usize = 32;

/// PRI answer for a register of a GPC that is not on the die, as opposed to a timeout
/// (`0xbadf1xxx`), a dead bus (`0xffffffff`) or a value.
pub const fn pri_no_such_gpc(value: u32) -> bool {
    value & 0xffff_f000 == 0xbadf_2000
}

/// The FLL request readback has confirmed every GPC controller that is on the die.
pub const fn gpc_readback_complete(
    gpc_controllers_present: usize,
    gpc_controllers_read: usize,
) -> bool {
    gpc_controllers_present != 0 && gpc_controllers_read == gpc_controllers_present
}

fn read_u32(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

fn write_u32(bytes: &mut [u8], offset: usize, value: u32) {
    for (target, source) in bytes[offset..offset + 4]
        .iter_mut()
        .zip(value.to_le_bytes())
    {
        *target = core::hint::black_box(source);
    }
}

fn clear(bytes: &mut [u8]) {
    let zero = core::hint::black_box(0);
    for byte in bytes.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
}

fn clear_mask_bit(group: &mut [u8], offset: usize, index: usize) {
    let mask = read_u32(group, offset) & !(1u32 << index);
    write_u32(group, offset, mask);
}

/// Index of the used object whose id byte (at `id_offset` in the object) is `id`.
fn find(group: &[u8], header: usize, record: usize, id_offset: usize, id: u8) -> Option<usize> {
    (0..OBJECTS).find(|index| {
        let row = &group[header + index * record..header + (index + 1) * record];
        row[0] == 1 && row[id_offset] == id
    })
}

/// Remove the VIN sensor of FLL controller `fll_id` from a CLK_VIN_DEVICE group and take that
/// controller out of the sharing masks of the other sensors. Returns whether a sensor was removed.
pub fn drop_vin_sensor(group: &mut [u8], fll_id: u8) -> Result<bool, NvStatus> {
    if group.len() != VIN_HEADER + OBJECTS * VIN_RECORD || fll_id >= 32 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let Some(index) = find(group, VIN_HEADER, VIN_RECORD, 4, fll_id) else {
        return Ok(false);
    };
    clear(&mut group[VIN_HEADER + index * VIN_RECORD..VIN_HEADER + (index + 1) * VIN_RECORD]);
    clear_mask_bit(group, 0x08, index);
    clear_mask_bit(group, 0x10, index);
    for other in 0..OBJECTS {
        let base = VIN_HEADER + other * VIN_RECORD;
        if group[base] == 1 {
            // Sharing mask: one bit for each FLL controller id that uses the sensor.
            clear_mask_bit(group, base + 8, usize::from(fll_id));
        }
    }
    Ok(true)
}

/// Remove FLL controller `fll_id` from a CLK_FLL_DEVICE group. If it was the LUT master of its
/// clock domain, the first remaining controller it broadcast to becomes the master. The header
/// mask at `+0x20` is left clear for every controller of that domain, as in the captured group.
/// Returns whether a controller was removed.
pub fn drop_fll_controller(group: &mut [u8], fll_id: u8) -> Result<bool, NvStatus> {
    if group.len() != FLL_HEADER + OBJECTS * FLL_RECORD {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let Some(index) = find(group, FLL_HEADER, FLL_RECORD, 4, fll_id) else {
        return Ok(false);
    };
    let base = FLL_HEADER + index * FLL_RECORD;
    let domain = read_u32(group, base + 0x10);
    let bit = 1u32 << index;
    let masters = read_u32(group, 0x0c);
    // The master of the domain and the controllers it broadcasts its LUT to.
    let mut master = None;
    for other in 0..OBJECTS {
        let row = FLL_HEADER + other * FLL_RECORD;
        if group[row] == 1 && masters & (1 << other) != 0 && read_u32(group, row + 0x28) & bit != 0
        {
            master = Some(other);
        }
    }
    // A used controller always has a LUT master in a well-formed group.
    let master = master.ok_or(NvStatus::INVALID_ARGUMENT)?;
    let followers = read_u32(group, FLL_HEADER + master * FLL_RECORD + 0x28) & !bit;
    clear(&mut group[base..base + FLL_RECORD]);
    clear_mask_bit(group, 0x08, index);
    clear_mask_bit(group, 0x1c, index);
    if master == index {
        // The domain has no controller left: the caller must not start the clock path.
        if followers == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let next = followers.trailing_zeros() as usize;
        write_u32(group, 0x0c, (masters & !bit) | (1 << next));
        write_u32(group, FLL_HEADER + next * FLL_RECORD + 0x28, followers);
    } else {
        write_u32(group, FLL_HEADER + master * FLL_RECORD + 0x28, followers);
    }
    let mut flagged = read_u32(group, 0x20);
    for other in 0..OBJECTS {
        let row = FLL_HEADER + other * FLL_RECORD;
        if other == index || (group[row] == 1 && read_u32(group, row + 0x10) == domain) {
            flagged &= !(1 << other);
        }
    }
    write_u32(group, 0x20, flagged);
    Ok(true)
}

/// Remove the frequency controller of FLL controller `fll_id` from a CLK_FREQ_CONTROLLER group.
/// In the group captured on the board with a missing GPC the bytes `+0x3a` and `+0x3e` of every
/// remaining controller are `0xff`; they are written here so that the group is the captured one.
/// Returns whether a controller was removed.
pub fn drop_frequency_controller(group: &mut [u8], fll_id: u8) -> Result<bool, NvStatus> {
    if group.len() != CONTROL_HEADER + OBJECTS * CONTROL_RECORD {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let Some(index) = find(group, CONTROL_HEADER, CONTROL_RECORD, 5, fll_id) else {
        return Ok(false);
    };
    let base = CONTROL_HEADER + index * CONTROL_RECORD;
    clear(&mut group[base..base + CONTROL_RECORD]);
    clear_mask_bit(group, 0x08, index);
    for other in 0..OBJECTS {
        let row = CONTROL_HEADER + other * CONTROL_RECORD;
        if group[row] == 1 {
            group[row + 0x3a] = core::hint::black_box(0xff);
            group[row + 0x3e] = core::hint::black_box(0xff);
        }
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    fn pri_answer_for_a_gpc_that_is_not_on_the_die() {
        // GTX 1070: 0x1e0200 (first GPC, absent) and 0x1e1200 (past the last GPC of a GP104).
        assert!(pri_no_such_gpc(0xbadf_2020));
        assert!(pri_no_such_gpc(0xbadf_2024));
        // A timeout, a dead bus, a control word and a request word are not "no such GPC".
        for value in [0xbadf_1100, u32::MAX, 0x0000_0001, 0x1020_0305, 0xbad0_0200] {
            assert!(!pri_no_such_gpc(value), "{value:#x}");
        }
    }

    #[test]
    fn readback_needs_every_gpc_that_is_on_the_die() {
        assert!(gpc_readback_complete(4, 4));
        assert!(gpc_readback_complete(3, 3));
        assert!(!gpc_readback_complete(4, 3));
        assert!(!gpc_readback_complete(3, 4));
        assert!(!gpc_readback_complete(0, 0));
    }

    /// The GTX 1070 object order: GPC controllers 3, 4, 5, 6, then SYS (0) and XBAR (2).
    const FLL_IDS: [u8; 6] = [3, 4, 5, 6, 0, 2];

    fn vin_group() -> std::vec::Vec<u8> {
        let mut group = std::vec![0u8; VIN_HEADER + OBJECTS * VIN_RECORD];
        write_u32(&mut group, 0x08, 0x3f);
        write_u32(&mut group, 0x10, 0x3f);
        // Sensor ids and sharing masks as built from the GTX 1070 VBIOS.
        for (index, (id, shared)) in [
            (3u8, 0x08u32),
            (4, 0x10),
            (5, 0x20),
            (6, 0x40),
            (10, 0x7d),
            (0, 0x05),
        ]
        .into_iter()
        .enumerate()
        {
            let base = VIN_HEADER + index * VIN_RECORD;
            group[base] = 1;
            group[base + 4] = id;
            group[base + 7] = 1;
            write_u32(&mut group, base + 8, shared);
            write_u32(&mut group, base + 0x18, 10_000 + index as u32);
        }
        group
    }

    #[test]
    fn vin_sensor_of_the_missing_gpc_is_removed() {
        let mut group = vin_group();
        let before = group.clone();
        assert_eq!(drop_vin_sensor(&mut group, 3), Ok(true));
        assert!(group[VIN_HEADER..VIN_HEADER + VIN_RECORD]
            .iter()
            .all(|&byte| byte == 0));
        assert_eq!(
            (read_u32(&group, 0x08), read_u32(&group, 0x10)),
            (0x3e, 0x3e)
        );
        let shared: std::vec::Vec<u32> = (1..6)
            .map(|index| read_u32(&group, VIN_HEADER + index * VIN_RECORD + 8))
            .collect();
        assert_eq!(shared, [0x10, 0x20, 0x40, 0x75, 0x05]);
        // Nothing else moved: calibration words of the other sensors.
        for index in 1..6 {
            let at = VIN_HEADER + index * VIN_RECORD + 0x18;
            assert_eq!(group[at..at + 4], before[at..at + 4]);
        }
    }

    #[test]
    fn groups_without_the_id_are_left_alone() {
        let mut vin = vin_group();
        let before = vin.clone();
        // The SRAM sensor id 10 is in the group, a controller id 7 is not.
        assert_eq!(drop_vin_sensor(&mut vin, 7), Ok(false));
        assert_eq!(vin, before);
        let mut fll = fll_group();
        let before = fll.clone();
        assert_eq!(drop_fll_controller(&mut fll, 7), Ok(false));
        assert_eq!(fll, before);
        let mut control = control_group();
        let before = control.clone();
        assert_eq!(drop_frequency_controller(&mut control, 7), Ok(false));
        assert_eq!(control, before);
        assert_eq!(
            drop_vin_sensor(&mut [0u8; 16], 3),
            Err(NvStatus::INVALID_ARGUMENT)
        );
        assert_eq!(
            drop_fll_controller(&mut [0u8; 16], 3),
            Err(NvStatus::INVALID_ARGUMENT)
        );
        assert_eq!(
            drop_frequency_controller(&mut [0u8; 16], 3),
            Err(NvStatus::INVALID_ARGUMENT)
        );
    }

    fn fll_group() -> std::vec::Vec<u8> {
        let mut group = std::vec![0u8; FLL_HEADER + OBJECTS * FLL_RECORD];
        write_u32(&mut group, 0x08, 0x3f);
        write_u32(&mut group, 0x0c, 0x31);
        write_u32(&mut group, 0x1c, 0x3f);
        write_u32(&mut group, 0x20, 0x3f);
        for (index, id) in FLL_IDS.into_iter().enumerate() {
            let base = FLL_HEADER + index * FLL_RECORD;
            group[base] = 1;
            group[base + 4] = id;
            group[base + 5] = 16;
            let domain: u32 = match id {
                0 => 0x8000,
                2 => 0x4000,
                _ => 0x1000,
            };
            write_u32(&mut group, base + 0x10, domain);
            group[base + 0x23] = 1;
        }
        write_u32(&mut group, FLL_HEADER + 0x28, 0x0f);
        write_u32(&mut group, FLL_HEADER + 4 * FLL_RECORD + 0x28, 0x10);
        write_u32(&mut group, FLL_HEADER + 5 * FLL_RECORD + 0x28, 0x20);
        group
    }

    #[test]
    fn next_gpc_controller_takes_over_as_lut_master() {
        let mut group = fll_group();
        assert_eq!(drop_fll_controller(&mut group, 3), Ok(true));
        assert!(group[FLL_HEADER..FLL_HEADER + FLL_RECORD]
            .iter()
            .all(|&byte| byte == 0));
        // Group mask, LUT masters, second mask, and the mask left to SYS and XBAR.
        assert_eq!(
            [0x08, 0x0c, 0x1c, 0x20].map(|offset| read_u32(&group, offset)),
            [0x3e, 0x32, 0x3e, 0x30]
        );
        let broadcast: std::vec::Vec<u32> = (1..6)
            .map(|index| read_u32(&group, FLL_HEADER + index * FLL_RECORD + 0x28))
            .collect();
        assert_eq!(broadcast, [0x0e, 0, 0, 0x10, 0x20]);
        // The remaining objects keep their ids and their per-object flag.
        for (index, id) in FLL_IDS.into_iter().enumerate().skip(1) {
            let base = FLL_HEADER + index * FLL_RECORD;
            assert_eq!(
                (group[base], group[base + 4], group[base + 0x23]),
                (1, id, 1)
            );
        }
    }

    #[test]
    fn a_missing_slave_leaves_the_master_in_place() {
        // Not observed on a board: the same rule applied to a controller that is not the master.
        let mut group = fll_group();
        assert_eq!(drop_fll_controller(&mut group, 5), Ok(true));
        assert_eq!(
            [0x08, 0x0c, 0x1c, 0x20].map(|offset| read_u32(&group, offset)),
            [0x3b, 0x31, 0x3b, 0x30]
        );
        assert_eq!(read_u32(&group, FLL_HEADER + 0x28), 0x0b);
    }

    #[test]
    fn a_domain_left_without_a_controller_is_refused() {
        let mut group = fll_group();
        // SYS has one controller, which is its own master.
        assert_eq!(
            drop_fll_controller(&mut group, 0),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    fn control_group() -> std::vec::Vec<u8> {
        let mut group = std::vec![0u8; CONTROL_HEADER + OBJECTS * CONTROL_RECORD];
        write_u32(&mut group, 0x08, 0x3f);
        for (index, id) in FLL_IDS.into_iter().enumerate() {
            let base = CONTROL_HEADER + index * CONTROL_RECORD;
            group[base] = 1;
            group[base + 5] = id;
            group[base + 6] = 1;
            group[base + 0x39] = 1;
        }
        group
    }

    #[test]
    fn frequency_controller_of_the_missing_gpc_is_removed() {
        let mut group = control_group();
        assert_eq!(drop_frequency_controller(&mut group, 3), Ok(true));
        assert!(group[CONTROL_HEADER..CONTROL_HEADER + CONTROL_RECORD]
            .iter()
            .all(|&byte| byte == 0));
        assert_eq!(read_u32(&group, 0x08), 0x3e);
        for (index, id) in FLL_IDS.into_iter().enumerate().skip(1) {
            let base = CONTROL_HEADER + index * CONTROL_RECORD;
            assert_eq!(
                (
                    group[base],
                    group[base + 5],
                    group[base + 0x39],
                    group[base + 0x3a],
                    group[base + 0x3e]
                ),
                (1, id, 1, 0xff, 0xff)
            );
        }
    }

    /// The three groups built from the GTX 1070 VBIOS and VIN fuses, after the removal of
    /// controller 3, against the groups the original driver wrote on the same board.
    ///
    /// `GTX1070_BOARD_ROM`: raw PROM image. `GTX1070_VIN_FUSES`: nine hex words (registers 0x2164c,
    /// 0x21650..0x21664, 0x21668, 0x2166c). `GTX1070_STOCK_TABLES`: folder with the captured groups
    /// `clk-vin-device.bin`, `clk-fll-device.bin` and `clk-freq-controller.bin`.
    #[test]
    #[ignore = "requires a GTX 1070 (10de:1b81) PROM image, its VIN fuse words and its captured PMU groups"]
    fn gtx1070_groups_equal_the_stock_tables() {
        use crate::gpu::{
            gp107_clock_control, gp107_clock_domains, gp107_clock_fll, gp107_clock_vin,
            gp107_voltage,
        };
        let raw = std::fs::read(std::env::var_os("GTX1070_BOARD_ROM").unwrap()).unwrap();
        let words: std::vec::Vec<u32> = std::env::var("GTX1070_VIN_FUSES")
            .unwrap()
            .split_whitespace()
            .map(|word| u32::from_str_radix(word.trim_start_matches("0x"), 16).unwrap())
            .collect();
        let stock = std::path::PathBuf::from(std::env::var_os("GTX1070_STOCK_TABLES").unwrap());
        let mut assembled = std::vec![0u8; raw.len()];
        let len = gp107_voltage::assemble_prom_image(&raw, &mut assembled).unwrap();
        let rom = &assembled[..len];
        let domains = gp107_clock_domains::ClockDomains::from_rom(rom).unwrap();
        let fuses = gp107_clock_vin::Fuses {
            revision: words[0],
            gpc0: words[1],
            gpc1: words[2],
            gpc2: words[3],
            gpc3: words[4],
            gpc4: words[5],
            gpc5: words[6],
            shared: words[7],
            sram: words[8],
        };
        let mut vin = std::vec![0u8; gp107_clock_vin::GROUP_BYTES];
        gp107_clock_vin::serialize_group(rom, &fuses, &mut vin).unwrap();
        let mut fll = std::vec![0u8; gp107_clock_fll::GROUP_BYTES];
        gp107_clock_fll::serialize_group(rom, &domains, &mut fll).unwrap();
        let mut control = std::vec![0u8; gp107_clock_control::GROUP_BYTES];
        gp107_clock_control::serialize_group(rom, &domains, &mut control).unwrap();
        // Before the removal the groups name controller 3 and are not the captured ones.
        assert_ne!(
            vin,
            std::fs::read(stock.join("clk-vin-device.bin")).unwrap()
        );
        assert_eq!(drop_vin_sensor(&mut vin, 3), Ok(true));
        assert_eq!(drop_fll_controller(&mut fll, 3), Ok(true));
        assert_eq!(drop_frequency_controller(&mut control, 3), Ok(true));
        for (name, built) in [
            ("clk-vin-device.bin", &vin),
            ("clk-fll-device.bin", &fll),
            ("clk-freq-controller.bin", &control),
        ] {
            let captured = std::fs::read(stock.join(name)).unwrap();
            let differing: std::vec::Vec<usize> = (0..built.len().min(captured.len()))
                .filter(|&at| built[at] != captured[at])
                .collect();
            assert!(
                built.len() == captured.len() && differing.is_empty(),
                "{name}: {} bytes built, {} captured, differing at {:x?}",
                built.len(),
                captured.len(),
                &differing[..differing.len().min(16)]
            );
        }
    }
}
