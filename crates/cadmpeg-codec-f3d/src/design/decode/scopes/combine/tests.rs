// SPDX-License-Identifier: Apache-2.0

use super::browser_node;
use crate::design::decode::meta::StreamTypes;
use crate::design::test_support::indexed_record_offsets_for_test;
use crate::test_support::{indexed_header, lp_utf16, push_marked_reference, push_reference_u64};
use cadmpeg_f3d_native::records::presentation::{
    BODY_PRESENTATION_BASE_TYPE_GUID, BROWSER_NODE_TYPE_GUID,
};

const NODE: u32 = 30;

#[test]
fn a_record_of_another_registered_type_is_no_body_node() {
    let mut bytes = Vec::new();
    indexed_header(&mut bytes, *b"257", NODE);
    bytes.extend_from_slice(&[0; 10]);
    lp_utf16(&mut bytes, "11111111-2222-4333-8444-555555555555");
    bytes.extend_from_slice(&[0, 1]);
    push_reference_u64(&mut bytes, 50);
    push_reference_u64(&mut bytes, 60);
    indexed_header(&mut bytes, *b"262", NODE);
    let records = indexed_record_offsets_for_test(&bytes);
    let entity = |guid: Option<&'static str>| {
        let types = guid
            .map(|guid| (u64::from(NODE), (guid, 1)))
            .into_iter()
            .collect::<StreamTypes<'_>>();
        browser_node((&bytes, &records, &types), NODE).map(|node| node.body_entity_suffix)
    };
    assert_eq!(entity(Some(BROWSER_NODE_TYPE_GUID)), Some(50));
    assert_eq!(entity(None), Some(50));
    assert_eq!(entity(Some(BODY_PRESENTATION_BASE_TYPE_GUID)), None);
}

const SELECTION: u32 = 17;

#[test]
fn a_middle_list_entry_of_a_combine_can_be_null() {
    let mut bytes = 2u32.to_le_bytes().to_vec();
    bytes.push(0);
    push_marked_reference(&mut bytes, SELECTION);

    let mut cursor = 0;
    let entries = super::take_optional_marked_records(&bytes, &mut cursor, 2);
    assert_eq!(entries, Some(vec![None, Some(SELECTION)]));
    assert_eq!(cursor, bytes.len());
    assert_eq!(super::take_marked_records(&bytes, &mut 0, 2), None);
    assert_eq!(super::take_optional_marked_records(&bytes, &mut 0, 1), None);
}

#[test]
fn a_null_consumed_entry_counts_as_a_tool_body_without_naming_a_node() {
    let nodes = [Some(7), Some(8)];
    // As many entries as tool bodies leave no tool for a companion.
    assert!(!super::consumed_list_holds(
        &[None, Some(8)],
        false,
        true,
        &nodes
    ));
    assert!(super::consumed_list_holds(&[None], false, true, &nodes));
    assert!(super::consumed_list_holds(&[Some(8)], false, true, &nodes));
    assert!(!super::consumed_list_holds(&[None], true, false, &nodes));
}
