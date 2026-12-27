// SPDX-License-Identifier: Apache-2.0

use super::*;
use cadmpeg_f3d_native::records::identity::ReferenceRun;

/// Length of the rotation scope record.
const ENVELOPE_LEN: usize = 297;

#[test]
fn motion_link_reads_the_compact_relation_with_swapped_joints_and_a_phase() {
    const FIRST: u32 = 20;
    const SECOND: u32 = 23;
    const RELATION: u32 = 35;
    const LINK: u32 = RELATION + 1;
    let shift = SHORT_PREFIX_SHIFT;
    let start = COMPACT_LEN;
    let end = start + ENVELOPE_LEN;
    let mut bytes = vec![0; end];
    bytes[..7].copy_from_slice(b"\x03\x00\x00\x00408");
    bytes[7..11].copy_from_slice(&RELATION.to_le_bytes());
    for (offset, index) in [
        (relation::FIRST_PARENT, FIRST),
        (relation::SECOND_PARENT, SECOND),
        (relation::FIRST_JOINT - shift, SECOND),
        (relation::SECOND_JOINT - shift, FIRST),
        (start + COMPACT_SCOPE_RELATION, RELATION),
    ] {
        bytes[offset] = 1;
        bytes[offset + 1..offset + 5].copy_from_slice(&index.to_le_bytes());
    }
    for (offset, value) in [
        (relation::PARENT_COUNT, 2),
        (relation::FIRST_AXIS - shift, ROTATE_Z),
        (relation::SECOND_AXIS - shift, SLIDE_Z),
    ] {
        bytes[offset..][..size_of::<u32>()].copy_from_slice(&value.to_le_bytes());
    }
    for (offset, value) in [
        (relation::PHASE - shift, -0.25_f64),
        (relation::FIRST_VALUE - shift, 0.5),
        (relation::SECOND_VALUE - shift, 1.25),
    ] {
        bytes[offset..][..size_of::<f64>()].copy_from_slice(&value.to_le_bytes());
    }
    let mut scope = DesignParameterScope::try_empty(
        &format!("f3d:Design/BulkStream.dat:design-parameter-scope#{start}"),
        DesignFeatureKind::MotionLink,
        LINK,
    )
    .unwrap();
    scope
        .try_edit(|draft| {
            draft.byte_offset = start.try_into().unwrap();
            draft.frame_length = ENVELOPE_LEN.try_into().unwrap();
            draft.reference_count_offset = draft.byte_offset + 165;
            draft.reference_members = ReferenceRun::unlocated(vec![42, 44]);
            draft.paired_byte_offset = end.try_into().unwrap();
            draft.layout_fixture_references();
            draft.layout_fixture_tail();
        })
        .unwrap();
    let types = crate::design::decode::meta::StreamTypes::from_iter([
        (u64::from(FIRST), (JOINT_TYPE_GUID, 5)),
        (u64::from(SECOND), (JOINT_TYPE_GUID, 5)),
        (u64::from(RELATION), (RELATION_TYPE, 2)),
        (u64::from(LINK), (SCOPE_TYPE, 3)),
    ]);
    let records = IndexedRecordOffsets::build(&bytes);
    let parse = |bytes: &[u8]| read(View::over_retained(bytes), &records, &scope, &types);
    let link = parse(&bytes).unwrap();
    assert_eq!(link.joints, [SECOND, FIRST]);
    assert_eq!(link.phase, -0.25);
    assert_eq!(link.freedoms, [ROTATE_Z, SLIDE_Z]);
    bytes[relation::PHASE - shift..][..size_of::<f64>()].copy_from_slice(&f64::NAN.to_le_bytes());
    assert!(parse(&bytes).is_none());
}
