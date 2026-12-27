// SPDX-License-Identifier: Apache-2.0

use crate::records::{
    dimensions::{
        DesignDimensionAnnotationFrame as Frame, DesignDimensionAnnotationFrameDraft as Draft,
        DesignDimensionAnnotationOperand as Operand,
    },
    identity::Located,
};
use cadmpeg_core::decode::u64_from_index;
use std::num::NonZeroU32;

fn draft(base: u64) -> Draft {
    Draft {
        id: "annotation".into(),
        companion_record_index: None,
        governing_companion_record_index: 2,
        byte_offset: base,
        class_tag: "256".to_owned().try_into().unwrap(),
        record_index: 3,
        frame_length: 300,
        operands: [0, 10, 11, 10]
            .into_iter()
            .enumerate()
            .map(|(ordinal, index)| Operand {
                geometry_record_index: NonZeroU32::new(index),
                geometry_reference_offset: base + 25 + u64_from_index(ordinal) * 15,
                role: 1,
                role_offset: base + 35 + u64_from_index(ordinal) * 15,
            })
            .collect(),
        entity_genesis: Some(0),
        metadata_absent: false,
        annotation_bytes: vec![7, 8],
        annotation_byte_offset: base + 141,
        governing_owner_record_index: 4,
        governing_owner_reference_offset: base + 144,
        return_members: [10, 10, 11]
            .into_iter()
            .enumerate()
            .map(|(ordinal, index)| Located {
                value: NonZeroU32::new(index).unwrap(),
                offset: base + 159 + u64_from_index(ordinal) * 11,
            })
            .collect(),
        paired_class_tag: "259".to_owned().try_into().unwrap(),
        paired_byte_offset: base + 300,
        owner_reference: 5,
        owner_reference_offset: base + 320,
    }
}

fn typed_draft(base: u64) -> Draft {
    let mut typed = draft(base);
    for (ordinal, operand) in typed.operands.iter_mut().enumerate() {
        operand.geometry_reference_offset = base + 25 + u64_from_index(ordinal) * 55;
        operand.role_offset = base + 75 + u64_from_index(ordinal) * 55;
    }
    typed.annotation_byte_offset = base + 301;
    typed.governing_owner_reference_offset = base + 304;
    for (ordinal, member) in typed.return_members.iter_mut().enumerate() {
        member.offset = base + 359 + u64_from_index(ordinal) * 51;
    }
    typed.frame_length = 600;
    typed.paired_byte_offset = base + 600;
    typed.owner_reference_offset = base + 620;
    typed
}

#[test]
fn annotation_frame_empty_metadata_admits_one_measured_curve() {
    // The form of a diameter dimension: the null locus, then the circle.
    let mut input = draft(100);
    input.operands.truncate(2);
    input.entity_genesis = None;
    input.annotation_byte_offset = 159;
    input.governing_owner_reference_offset = 162;
    input.return_members.truncate(1);
    input.return_members[0].offset = 177;
    let frame = Frame::try_new(input.clone()).unwrap();
    assert_eq!(frame.into_draft(), input);
    // The form with typed references has no two-operand variant.
    let mut typed = typed_draft(100);
    typed.operands.truncate(2);
    typed.entity_genesis = None;
    typed.annotation_byte_offset = 239;
    typed.governing_owner_reference_offset = 242;
    typed.return_members.truncate(1);
    let error = Frame::try_new_typed(typed, 0).unwrap_err().to_string();
    assert!(error.contains("empty metadata"), "{error}");
    let mut ambiguous = input;
    ambiguous.operands[0].geometry_record_index = NonZeroU32::new(10);
    assert!(Frame::try_new(ambiguous).is_err());
}
