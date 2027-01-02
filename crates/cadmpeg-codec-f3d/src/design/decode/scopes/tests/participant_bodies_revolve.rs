// SPDX-License-Identifier: Apache-2.0
//! The marked `Revolve` scope of a Boolean operation that lists its participant bodies.

use super::super::path_feature::exact_path_feature_construction;
use crate::test_support::{indexed_header, lp_utf16, push_marked_reference};
use cadmpeg_core::serde_erase::json;
use cadmpeg_f3d_native::records::feature::extrude::DesignExtrudeOperation;
use cadmpeg_f3d_native::records::feature::path_features::DesignPathFeatureConstruction;
use cadmpeg_f3d_native::records::parameters::DesignParameterOwner;
use std::f64::consts::FRAC_PI_3;

const SCOPE: u32 = 70;
const ANGLE: u32 = 90;
const START: u32 = 91;
const AXIS_GROUP: u32 = 92;
const PROFILE_GROUP: u32 = 94;
const BODY_GROUP: u32 = 96;
const STREAM: &str = "f3d:Design/BulkStream.dat";

/// A frame whose body-operand group has `operands` members and which lists `participants` bodies
/// that its ordered table does not hold.
fn frame(operation: u32, operands: u32, participants: u32) -> Vec<u8> {
    let mut bytes = Vec::new();
    let word = |bytes: &mut Vec<u8>, value: u32| bytes.extend_from_slice(&value.to_le_bytes());
    indexed_header(&mut bytes, *b"331", SCOPE);
    bytes.extend_from_slice(&[0; 9]);
    bytes.push(1);
    for value in [0, operation, 2] {
        word(&mut bytes, value);
    }
    bytes.extend_from_slice(&[0, 1, 1, 0, 0, 0]);
    push_marked_reference(&mut bytes, ANGLE);
    push_marked_reference(&mut bytes, AXIS_GROUP);
    bytes.push(0);
    push_marked_reference(&mut bytes, START);
    bytes.push(0);
    word(&mut bytes, 1);
    push_marked_reference(&mut bytes, PROFILE_GROUP);
    word(&mut bytes, 0);
    word(&mut bytes, 0);
    word(&mut bytes, participants);
    for body in 0..participants {
        push_marked_reference(&mut bytes, 40 + body);
    }
    word(&mut bytes, 1);
    push_marked_reference(&mut bytes, BODY_GROUP);
    lp_utf16(&mut bytes, "00000000-0000-0000-0000-000000000000");
    bytes.extend_from_slice(&[0; 3]);
    let fixed = [ANGLE, START, AXIS_GROUP, 93, PROFILE_GROUP, 95, BODY_GROUP];
    word(&mut bytes, 7 + operands);
    for record in fixed.into_iter().chain((0..operands).map(|at| 97 + at)) {
        push_marked_reference(&mut bytes, record);
    }
    word(&mut bytes, 17);
    lp_utf16(&mut bytes, "Revolve");
    let mut tail = [0; 78];
    tail[0..4].copy_from_slice(&2_u32.to_le_bytes());
    tail[31..35].copy_from_slice(&16_u32.to_le_bytes());
    bytes.extend_from_slice(&tail);
    indexed_header(&mut bytes, *b"258", SCOPE);
    bytes
}

fn operation(bytes: &[u8]) -> Option<DesignExtrudeOperation> {
    let records = crate::design::test_support::indexed_record_offsets_for_test(bytes);
    let scope = super::parse_revolve_scope(bytes, &records, SCOPE, STREAM);
    let owner = json::from_value::<DesignParameterOwner>(cadmpeg_core::json!({
        "id": format!("{STREAM}:design-parameter-owner#{ANGLE}"),
        "byte_offset": 9000,
        "frame_length": 104,
        "class_tag": "351",
        "record_index": ANGLE,
        "scope_record_index": SCOPE,
        "local_ordinal": 0,
        "evaluated_value": FRAC_PI_3,
        "evaluated_value_offset": 9040,
        "parameter_record_index": ANGLE + 1,
        "owned_ordinal": 3,
        "variant": 0,
        "companion_record_index": ANGLE + 2,
    }))
    .unwrap();
    match exact_path_feature_construction(bytes, &records, &scope, &[owner])? {
        DesignPathFeatureConstruction::Revolve(construction) => Some(construction.operation),
        _ => None,
    }
}

#[test]
fn a_boolean_revolve_is_read_with_any_number_of_operands_and_participants() {
    for (operands, participants) in [(1, 0), (2, 0), (1, 1), (3, 2), (5, 4)] {
        for (stored, read) in [
            (1, DesignExtrudeOperation::Join),
            (2, DesignExtrudeOperation::Cut),
        ] {
            assert_eq!(
                operation(&frame(stored, operands, participants)),
                Some(read),
                "{operands} operands, {participants} participants"
            );
        }
    }
}

#[test]
fn a_participant_count_that_does_not_end_at_the_body_group_is_refused() {
    let mut bytes = frame(1, 3, 2);
    let count = 97;
    assert_eq!(bytes[count], 2);
    bytes[count] = 1;
    assert_eq!(operation(&bytes), None);
}
