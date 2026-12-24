// SPDX-License-Identifier: Apache-2.0

use std::ops::RangeInclusive;

use cadmpeg_core::decode::View;
use cadmpeg_ir::scalar::PositiveReal;

use super::shared_frames::marked_record_reference;
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::layout::{
    motion_link_rotation_relation as relation, motion_link_rotation_scope as envelope,
};
use crate::metastream::IndexedRecordOffsets;
use crate::records::feature::motion_link::{DesignLinkedMotions, ROTATE_Z, SCOPE_TYPE, SLIDE_Z};
use crate::records::feature::scope::{DesignFeatureKind, DesignParameterScope};

/// Bytes of the relation form that omits the four bytes before its repeated
/// joint references and stores a longer tail.
const SHORT_PREFIX_LEN: usize = 202;
/// How much earlier each field from the repeated joint references on stands in
/// that form.
const SHORT_PREFIX_SHIFT: usize = 4;
/// Bytes of the compact relation form. Its fields from the repeated joint
/// references on stand as far earlier as in the 202-byte form.
const COMPACT_LEN: usize = 162;
/// Offset of the relation reference in the scope of a compact relation.
const COMPACT_SCOPE_RELATION: usize = 47;

pub(super) const RELATION_TYPE: &str = "3A218162-55F3-492E-93A4-390F8A56FBEA";

pub(super) fn read(
    source: View<'_>,
    records: &IndexedRecordOffsets,
    scope: &DesignParameterScope,
    types: &crate::design::decode::meta::StreamTypes<'_>,
) -> Option<DesignLinkedMotions> {
    let has_type = |index: u32, guid: &str, versions: RangeInclusive<u32>| {
        types
            .get(&u64::from(index))
            .is_some_and(|(saved_guid, saved_version)| {
                saved_guid.eq_ignore_ascii_case(guid) && versions.contains(saved_version)
            })
    };
    if scope.kind() != DesignFeatureKind::MotionLink
        || !has_type(scope.record_index, SCOPE_TYPE, 3..=3)
    {
        return None;
    }
    let start = usize::try_from(scope.byte_offset()).ok()?;
    let end = usize::try_from(scope.paired_byte_offset()).ok()?;
    let scope_bytes = source.child(start, end)?.window();
    let expected = scope.record_index.checked_sub(1)?;
    if !has_type(expected, RELATION_TYPE, 2..=2) {
        return None;
    }
    let (relation_start, shift, compact) = [
        (envelope::RELATION, relation::LEN, 0, false),
        (
            envelope::RELATION,
            SHORT_PREFIX_LEN,
            SHORT_PREFIX_SHIFT,
            false,
        ),
        (
            COMPACT_SCOPE_RELATION,
            COMPACT_LEN,
            SHORT_PREFIX_SHIFT,
            true,
        ),
    ]
    .into_iter()
    .find_map(|(reference, length, shift, compact)| {
        if marked_record_reference(scope_bytes, reference) != Some(expected) {
            return None;
        }
        let relation_start = start.checked_sub(length)?;
        records
            .offsets(expected)
            .binary_search(&relation_start)
            .is_ok()
            .then_some((relation_start, shift, compact))
    })?;
    let bytes = source.child(relation_start, start)?.window();
    if View::u32_le_at(bytes, relation::PARENT_COUNT)? != 2 {
        return None;
    }
    let first = marked_record_reference(bytes, relation::FIRST_PARENT)?;
    let second = marked_record_reference(bytes, relation::SECOND_PARENT)?;
    if first == second
        || ![first, second]
            .into_iter()
            .all(|index| has_type(index, JOINT_TYPE_GUID, 5..=6))
    {
        return None;
    }
    let repeated = [
        marked_record_reference(bytes, relation::FIRST_JOINT - shift)?,
        marked_record_reference(bytes, relation::SECOND_JOINT - shift)?,
    ];
    // The compact form can repeat the two joints in the other order. Its
    // freedoms and values follow the repeated order.
    let joints = match repeated {
        pair if pair == [first, second] => pair,
        pair if compact && pair == [second, first] => pair,
        _ => return None,
    };
    // The compact form stores the value of the link at the saved pose.
    let phase = View::f64_le_at(bytes, relation::PHASE - shift)?;
    if !(phase == 0.0 || compact && phase.is_finite())
        || bytes.get(relation::ZERO_RUN - shift..relation::FIRST_VALUE - shift)?
            != relation::ZERO_RUN_VALUE
    {
        return None;
    }
    let reversed = match bytes.get(relation::REVERSED - shift)? {
        0 => false,
        1 => true,
        _ => return None,
    };
    let freedoms = [
        View::u32_le_at(bytes, relation::FIRST_AXIS - shift)?,
        View::u32_le_at(bytes, relation::SECOND_AXIS - shift)?,
    ];
    if !freedoms
        .iter()
        .all(|freedom| matches!(*freedom, ROTATE_Z | SLIDE_Z))
    {
        return None;
    }
    let first_value = PositiveReal::new(View::f64_le_at(bytes, relation::FIRST_VALUE - shift)?)?;
    let second_value = PositiveReal::new(View::f64_le_at(bytes, relation::SECOND_VALUE - shift)?)?;
    let link = DesignLinkedMotions {
        joints,
        freedoms,
        values: [first_value, second_value],
        reversed,
        phase,
    };
    link.is_valid().then_some(link)
}

#[cfg(test)]
mod tests;
