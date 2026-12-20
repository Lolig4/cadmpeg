// SPDX-License-Identifier: Apache-2.0

use std::collections::HashMap;

use cadmpeg_core::decode::View;
use cadmpeg_ir::scalar::PositiveReal;

use super::shared_frames::marked_record_reference;
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::design::decode::sketch::IndexedRecordOffsets;
use crate::layout::{
    motion_link_rotation_relation as relation, motion_link_rotation_scope as envelope,
};
use crate::records::feature::motion_link::{DesignLinkedRotations, ROTATE_Z, SCOPE_TYPE, SLIDE};
use crate::records::feature::scope::{DesignFeatureKind, DesignParameterScope};

const RELATION_TYPE: &str = "3A218162-55F3-492E-93A4-390F8A56FBEA";
const RELATION_COMPACT_LEN: usize = 162;
const ENVELOPE_COMPACT_RELATION: usize = 47;

pub(super) fn read(
    source: View<'_>,
    records: &IndexedRecordOffsets,
    scope: &DesignParameterScope,
    types: &HashMap<u64, (&str, u32)>,
) -> Option<DesignLinkedRotations> {
    let has_type = |index: u32, guid: &str, version: u32| {
        types
            .get(&u64::from(index))
            .is_some_and(|(saved_guid, saved_version)| {
                saved_guid.eq_ignore_ascii_case(guid) && *saved_version == version
            })
    };
    if scope.kind() != DesignFeatureKind::MotionLink || !has_type(scope.record_index, SCOPE_TYPE, 3)
    {
        return None;
    }
    let start = usize::try_from(scope.byte_offset()).ok()?;
    let end = usize::try_from(scope.paired_byte_offset()).ok()?;
    let scope_bytes = source.child(start, end)?.window();
    let expected_index = scope.record_index.checked_sub(1)?;
    if !has_type(expected_index, RELATION_TYPE, 2) {
        return None;
    }
    let (relation_start, field_shift) = [
        (envelope::RELATION, relation::LEN, 0usize),
        (ENVELOPE_COMPACT_RELATION, RELATION_COMPACT_LEN, 4usize),
    ]
    .into_iter()
    .find_map(|(rel_off, rel_len, shift)| {
        let index = marked_record_reference(scope_bytes, rel_off)?;
        if index != expected_index {
            return None;
        }
        let relation_start = start.checked_sub(rel_len)?;
        records
            .offsets(index)
            .binary_search(&relation_start)
            .ok()
            .map(|_| (relation_start, shift))
    })?;
    let bytes = source.child(relation_start, start)?.window();
    if View::u32_le_at(bytes, relation::PARENT_COUNT)? != 2 {
        return None;
    }
    let first_parent = marked_record_reference(bytes, relation::FIRST_PARENT)?;
    let second_parent = marked_record_reference(bytes, relation::SECOND_PARENT)?;
    let first_joint = marked_record_reference(bytes, relation::FIRST_JOINT - field_shift)?;
    let second_joint = marked_record_reference(bytes, relation::SECOND_JOINT - field_shift)?;
    let same_pair = (first_parent == first_joint && second_parent == second_joint)
        || (first_parent == second_joint && second_parent == first_joint);
    let first_axis = View::u32_le_at(bytes, relation::FIRST_AXIS - field_shift)?;
    let second_axis = View::u32_le_at(bytes, relation::SECOND_AXIS - field_shift)?;
    let axes_ok = matches!(
        [first_axis, second_axis],
        [ROTATE_Z, ROTATE_Z] | [ROTATE_Z, SLIDE] | [SLIDE, ROTATE_Z]
    );
    let phase = View::f64_le_at(bytes, relation::PHASE - field_shift)?;
    if first_joint == second_joint
        || !same_pair
        || ![first_joint, second_joint]
            .into_iter()
            .all(|index| has_type(index, JOINT_TYPE_GUID, 5))
        || !axes_ok
        || !phase.is_finite()
        || bytes.get(relation::FLAGS - field_shift..relation::FIRST_ANGLE - field_shift)?
            != relation::FLAGS_VALUE
    {
        return None;
    }
    let first_angle =
        PositiveReal::new(View::f64_le_at(bytes, relation::FIRST_ANGLE - field_shift)?)?;
    let second_angle =
        PositiveReal::new(View::f64_le_at(bytes, relation::SECOND_ANGLE - field_shift)?)?;
    let link = DesignLinkedRotations {
        joints: [first_joint, second_joint],
        angles: [first_angle, second_angle],
        axes: [first_axis, second_axis],
        phase,
    };
    link.is_valid().then_some(link)
}

#[cfg(test)]
mod tests;
