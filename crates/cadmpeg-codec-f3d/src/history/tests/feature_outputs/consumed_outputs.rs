// SPDX-License-Identifier: Apache-2.0

use super::*;

fn bind_join(
    definition: Option<cadmpeg_ir::features::FeatureDefinition>,
) -> crate::history::feature_outputs::BoundFeatureOutputs {
    let (mut feature, mut scope, _, _) = native_base_feature();
    if let Some(definition) = definition {
        feature.evaluation.set_definition(definition);
    }
    scope.id = "f3d:Design/BulkStream.dat:design-parameter-scope#1".into();
    feature.native_ref = Some(scope.id.clone());
    let mut consumer = scope_between(2, 1);
    consumer.id = "f3d:Design/BulkStream.dat:design-parameter-scope#2".into();
    let mut history = history_in_source("join.smbh", &[1]);
    let id = history.id.clone();
    let mut states = vec![
        state(2, 2, Some(1), bodies_topology(&[2])),
        state(1, 1, Some(0), bodies_topology(&[1])),
        state(0, 0, None, bodies_topology(&[])),
    ];
    for (state, _, _) in &mut states {
        state.parent = id.clone();
    }
    history = crate::test_support::history::history(id.clone(), 0, None, false, states);
    let pair: crate::records::bodies::DesignBodyBinding = json::from_value(cadmpeg_core::json!({
        "id": "f3d:Design/BulkStream.dat:design-body-binding#0", "stream": "Design/BulkStream.dat",
        "pair_count": 1, "pair_ordinal": 0, "asm_body_key": 99, "asm_body_key_offset": 0,
        "entity_suffix": 80, "entity_suffix_offset": 8, "blob_name": "BREP.join.smbh", "blob_name_offset": 16,
        "history_only": true, "consumers": [1]
    })).unwrap();
    let scope_id = scope.id.clone();
    let bound = crate::history::feature_outputs::bind_feature_outputs_with_history(
        std::slice::from_mut(&mut feature),
        &[scope, consumer],
        &mut [history],
        &[],
        &std::collections::HashMap::from([(scope_id, id)]),
        None,
        &[pair],
        &[],
    )
    .unwrap();
    bound
}

#[test]
fn later_join_consumption_requests_the_earlier_output_state() {
    let bound = bind_join(None);
    // The body a consumer names by selector is also read without it (a recovered request) at the
    // state before the feature, so it is delivered even when no selector matches; the result
    // body is not read, as it would also name the feature's own output.
    let named: Vec<_> = bound
        .historical
        .iter()
        .filter(|want| !want.selectors.is_empty())
        .collect();
    assert_eq!(named.len(), 1);
    assert_eq!(named[0].state, 1);
    assert_eq!(named[0].slot, 1);
    assert_eq!(named[0].selectors, [99]);
    assert!(bound
        .historical
        .iter()
        .filter(|want| want.selectors.is_empty())
        .all(|want| want.recovered && want.input && want.slot == 1));
    assert!(!bound
        .losses
        .iter()
        .any(|loss| loss.code == crate::loss::F3dLossCode::FeatureOutputBodyUnbound.kind()));
}

#[test]
fn an_edit_of_one_body_reads_it_before_and_after_without_selectors() {
    use cadmpeg_ir::features::selections::FaceSelection;
    use cadmpeg_ir::features::{FeatureDefinition, FeatureOperation};
    let bound = bind_join(Some(FeatureDefinition::Operation(
        FeatureOperation::DeleteFace {
            faces: FaceSelection::Native("f3d:Design/BulkStream.dat:group#1".into()),
            heal: false,
        },
    )));
    let unnamed: Vec<_> = bound
        .historical
        .iter()
        .filter(|want| want.selectors.is_empty())
        .collect();
    assert!(unnamed.iter().all(|want| want.recovered && want.slot == 1));
    assert!(unnamed.iter().any(|want| want.input));
    assert!(unnamed.iter().any(|want| !want.input));
}

fn stand_in(feature: &cadmpeg_ir::features::FeatureId) -> crate::history::feature_outputs::HistoricalOutput {
    crate::history::feature_outputs::HistoricalOutput {
        feature: feature.clone(),
        history: 0,
        state: 5,
        slot: 12,
        selectors: Vec::new(),
        recovered: true,
        input: false,
        stands_for_active: true,
    }
}

#[test]
fn a_request_that_yields_no_body_keeps_the_unbound_refusal() {
    let (feature, _, _, _) = native_base_feature();
    let losses = crate::history::feature_outputs::unbuilt_stand_ins(&[stand_in(&feature.id)], &[]);
    assert_eq!(losses.len(), 1);
    assert_eq!(losses[0].code, crate::loss::F3dLossCode::FeatureOutputBodyUnbound.kind());
    let mut plain = stand_in(&feature.id);
    plain.stands_for_active = false;
    assert!(crate::history::feature_outputs::unbuilt_stand_ins(&[plain], &[]).is_empty());
}

#[test]
fn a_request_whose_body_was_built_binds_the_slot() {
    use cadmpeg_ir::history_body::{BodyTopology, HistoryBody, HistoryStateRef};
    let (feature, _, _, _) = native_base_feature();
    let mut body = cadmpeg_ir::examples::unit_cube().unwrap().geometry.bodies.remove(0);
    body.id = "test:history:body#h0001-12".try_into().unwrap();
    let mut built = HistoryBody {
        id: "test:history:nest#h0001".try_into().unwrap(),
        produced_by: Some(feature.id.clone()),
        consumed_by: None,
        state_of: None,
        state: HistoryStateRef { ordinal: 0, identifier: 5 },
        topology: Box::new(BodyTopology::new(body)),
    };
    let want = stand_in(&feature.id);
    assert!(crate::history::feature_outputs::unbuilt_stand_ins(
        std::slice::from_ref(&want),
        std::slice::from_ref(&built)
    )
    .is_empty());
    // The same body at another state does not stand in for the slot.
    built.state.identifier = 4;
    assert_eq!(
        crate::history::feature_outputs::unbuilt_stand_ins(&[want], &[built]).len(),
        1
    );
}

#[test]
fn a_combine_reads_each_generated_tool_slot_at_the_state_before_it() {
    use cadmpeg_ir::features::operation_settings::{BooleanKind, CombineDestination};
    use cadmpeg_ir::features::selections::{BodySelection, GeneratedBodyRef};
    use cadmpeg_ir::features::{CombineOperands, FeatureDefinition, FeatureOperation};
    let (mut feature, _, _, _) = native_base_feature();
    let generator = feature.id.clone();
    let refs = ["17", "2"]
        .map(|local| GeneratedBodyRef::new(generator.clone(), local.to_owned()).unwrap())
        .to_vec();
    let tools = BodySelection::generated(
        refs,
        "f3d:synthetic:scope#1".to_owned(),
    )
    .unwrap();
    feature.evaluation.set_definition(FeatureDefinition::Operation(FeatureOperation::Combine {
        operands: CombineOperands::new(BodySelection::Unresolved, tools).unwrap(),
        op: BooleanKind::Cut,
        keep_tools: false,
        destination: CombineDestination::TargetComponent,
    }));
    let input = crate::history::feature_outputs::CombineInput {
        feature: feature.id.clone(),
        history: 0,
        previous_state: 7,
    };
    let wants = crate::history::feature_outputs::combine_tool_inputs(&[feature], &[input]);
    assert_eq!(wants.len(), 2);
    assert_eq!((wants[0].slot, wants[0].state), (17, 7));
    assert_eq!((wants[1].slot, wants[1].state), (2, 7));
    assert!(wants.iter().all(|want| want.recovered && want.input && want.selectors.is_empty()));
}

#[test]
fn an_edit_of_a_slot_an_earlier_feature_made_keeps_its_input_state() {
    use cadmpeg_ir::features::selections::FaceSelection;
    use cadmpeg_ir::features::{FeatureDefinition, FeatureOperation};
    // The input state is requested whether or not an earlier feature of the file made the slot.
    let bound = bind_join(Some(FeatureDefinition::Operation(
        FeatureOperation::DeleteFace {
            faces: FaceSelection::Native("f3d:Design/BulkStream.dat:group#1".into()),
            heal: false,
        },
    )));
    assert!(bound.historical.iter().any(|want| want.input && want.slot == 1));
}
