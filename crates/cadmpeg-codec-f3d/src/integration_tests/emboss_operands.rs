// SPDX-License-Identifier: Apache-2.0

use crate::design::decode::operands::extrude_selections::{
    decode_extrude_selection_groups, decode_extrude_selection_members,
};
use crate::test_support::read_emboss_construction;
use crate::test_support::{indexed_header, push_marked_reference};
use cadmpeg_f3d_native::records::decal::DesignRecordHeader;
use cadmpeg_f3d_native::records::feature::scope::{DesignFeatureKind, DesignParameterScope};

fn scope(stream: &str) -> DesignParameterScope {
    let mut scope = DesignParameterScope::try_empty(
        &format!("{stream}:design-parameter-scope#40"),
        DesignFeatureKind::Emboss,
        40,
    )
    .unwrap();
    read_emboss_construction(&mut scope, [7, 9]);
    scope
}

fn compact_group(
    bytes: &mut Vec<u8>,
    stream: &str,
    record: u32,
    member: u32,
) -> DesignRecordHeader {
    let offset = cadmpeg_core::decode::u64_from_index(bytes.len());
    indexed_header(bytes, *b"900", record);
    bytes.extend_from_slice(&[0; 10]);
    push_marked_reference(bytes, 40);
    bytes.extend_from_slice(&1u32.to_le_bytes());
    push_marked_reference(bytes, member);
    bytes.extend_from_slice(&1u32.to_le_bytes());
    bytes.extend_from_slice(&0.0f64.to_le_bytes());
    bytes.extend_from_slice(&1u32.to_le_bytes());
    push_marked_reference(bytes, record + 2);
    bytes.extend_from_slice(&[1, 0, 0]);
    push_marked_reference(bytes, record + 1);
    bytes.push(0);
    push_marked_reference(bytes, 40);
    indexed_header(bytes, *b"901", record);
    DesignRecordHeader {
        id: format!("{stream}:record#{record}"),
        byte_offset: offset,
        class_tag: "900".to_owned().try_into().unwrap(),
        record_index: record,
    }
}

/// A later save: the numbers of the operands come first, several faces are
/// embossed, and the prefix holds one control word and three native pairs.
fn scalars_first(stream: &str) -> DesignParameterScope {
    let mut scope = DesignParameterScope::try_empty(
        &format!("{stream}:design-parameter-scope#40"),
        DesignFeatureKind::Emboss,
        40,
    )
    .unwrap();
    let construction = cadmpeg_core::serde_erase::json::from_value(cadmpeg_core::json!({
        "control_words": [1],
        "native_pair": [17, 23],
        "additional_native_pairs": [[18, 24], [19, 25]],
        "depth_owner": {"value": 50, "offset": 25},
        "auxiliary_group": {"value": 62, "offset": 36},
        "horizontal_owner": {"value": 53, "offset": 47},
        "rotation_owner": {"value": 59, "offset": 110},
        "face_group": {"value": 78, "offset": 121},
        "vertical_owner": {"value": 56, "offset": 132},
        "profile_group": {"value": 71, "offset": 147}
    }))
    .unwrap();
    scope
        .try_edit(|draft| {
            draft.frame_length = 480;
            draft.paired_byte_offset = 480;
            draft.reference_count_offset = 263;
            draft.reference_members =
                cadmpeg_f3d_native::records::identity::ReferenceRun::unlocated(vec![
                    50, 53, 56, 59, 62, 71, 74, 78, 81, 85,
                ]);
            draft.layout_fixture_references();
            draft.layout_fixture_tail();
            draft.payload = cadmpeg_f3d_native::records::feature::scope::DesignScopePayload::Emboss(
                Some(construction),
            );
        })
        .unwrap();
    scope
}

#[test]
fn emboss_groups_are_found_by_the_records_that_the_prefix_names() {
    let name = format!(
        "{}/Design1/BulkStream.dat",
        crate::manifest::GENERATED_DESIGN_ASSET_FOLDER
    );
    let stream = cadmpeg_f3d_native::ids::native_scope(&name);
    let scope = scalars_first(&stream);
    let mut bytes = Vec::new();
    let headers = [
        compact_group(&mut bytes, &stream, 62, 66),
        compact_group(&mut bytes, &stream, 71, 74),
    ];
    let archive = crate::test_support::zip_fixture::f3d_with_configuration(&[], &name, &bytes);
    crate::test_support::zip_fixture::with_scan(&archive, |scan| {
        let groups =
            decode_extrude_selection_groups(scan, std::slice::from_ref(&scope), &headers).unwrap();
        let [group] = groups.as_slice() else {
            panic!("expected the auxiliary group alone")
        };
        assert_eq!((group.record_index, group.scope_reference_ordinal), (62, 4));
    });
}

#[test]
fn emboss_auxiliary_counted_frame_uses_its_table_slot_without_asserting_contours() {
    let name = format!(
        "{}/Design1/BulkStream.dat",
        crate::manifest::GENERATED_DESIGN_ASSET_FOLDER
    );
    let stream = cadmpeg_f3d_native::ids::native_scope(&name);
    let scope = scope(&stream);
    let mut bytes = Vec::new();
    let headers = [
        compact_group(&mut bytes, &stream, 41, 44),
        compact_group(&mut bytes, &stream, 72, 80),
    ];
    let archive = crate::test_support::zip_fixture::f3d_with_configuration(&[], &name, &bytes);
    crate::test_support::zip_fixture::with_scan(&archive, |scan| {
        let groups =
            decode_extrude_selection_groups(scan, std::slice::from_ref(&scope), &headers).unwrap();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].record_index, 72);
        assert_eq!(groups[0].scope_reference_ordinal, 8);
        assert_eq!(groups[0].members()[0].value, 80);
        assert!(
            decode_extrude_selection_members(scan, &[scope], &groups, &headers)
                .unwrap()
                .is_empty()
        );
    });
}
