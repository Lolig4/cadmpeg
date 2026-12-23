// SPDX-License-Identifier: Apache-2.0

use super::*;

fn bind_join(
    definition: Option<cadmpeg_ir::features::FeatureDefinition>,
) -> crate::history::feature_outputs::BoundFeatureOutputs {
    bind_scope(definition, None, &[]).1
}

fn bind_scope(
    definition: Option<cadmpeg_ir::features::FeatureDefinition>,
    replaced: Option<crate::records::feature::scope::DesignParameterScope>,
    curves: &[crate::records::sketch_geometry::SketchCurveIdentity],
) -> (
    cadmpeg_ir::features::Feature,
    crate::history::feature_outputs::BoundFeatureOutputs,
) {
    let (mut feature, mut scope, _, _) = native_base_feature();
    if let Some(replaced) = replaced {
        scope = replaced;
    }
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
        curves,
    )
    .unwrap();
    (feature, bound)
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

fn stand_in(
    feature: &cadmpeg_ir::features::FeatureId,
) -> crate::history::feature_outputs::HistoricalOutput {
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
    assert_eq!(
        losses[0].code,
        crate::loss::F3dLossCode::FeatureOutputBodyUnbound.kind()
    );
    let mut plain = stand_in(&feature.id);
    plain.stands_for_active = false;
    assert!(crate::history::feature_outputs::unbuilt_stand_ins(&[plain], &[]).is_empty());
}

#[test]
fn a_request_whose_body_was_built_binds_the_slot() {
    use cadmpeg_ir::history_body::{BodyTopology, HistoryBody, HistoryStateRef};
    let (feature, _, _, _) = native_base_feature();
    let mut body = cadmpeg_ir::examples::unit_cube()
        .unwrap()
        .geometry
        .bodies
        .remove(0);
    body.id = "test:history:body#h0001-12".try_into().unwrap();
    let mut built = HistoryBody {
        id: "test:history:nest#h0001".try_into().unwrap(),
        produced_by: Some(feature.id.clone()),
        consumed_by: None,
        state_of: None,
        state: HistoryStateRef {
            ordinal: 0,
            identifier: 5,
        },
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
    let tools = BodySelection::generated(refs, "f3d:synthetic:scope#1".to_owned()).unwrap();
    feature
        .evaluation
        .set_definition(FeatureDefinition::Operation(FeatureOperation::Combine {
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
    assert!(wants
        .iter()
        .all(|want| want.recovered && want.input && want.selectors.is_empty()));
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
    assert!(bound
        .historical
        .iter()
        .any(|want| want.input && want.slot == 1));
}

/// An extrude whose selection names curve 100, bound like `bind_join`, with the sketch carrying
/// the one curve `present`. Returns whether the profile is read from bodies, and for each
/// request made without selectors whether it is for the input body.
fn bind_selected_extrude(present: u64, resolved: bool) -> (bool, Vec<bool>) {
    use cadmpeg_ir::features::profiles::{PlanarProfileRef, ProfileRef};
    use cadmpeg_ir::features::{FeatureDefinition, FeatureOperation};
    let operand: crate::records::topology::sketch_profile::DesignSketchProfileOperand =
        json::from_value(cadmpeg_core::json!({
            "scope_reference_ordinal": 0, "record_index": 100, "byte_offset": 10,
            "class_tag": "301", "asset_id": "01234567-89ab-cdef-0123-456789abcdef",
            "asset_id_offset": 20, "entity_id": "0_42", "entity_suffix": 42,
            "entity_reference_offset": 100, "paired_class_tag": "259", "paired_byte_offset": 200,
            "region_selection": {
                "record_index": 103, "byte_offset": 300, "class_tag": "302",
                "region_count_offset": 336,
                "regions": [{"member_count_offset": 340, "members": [{
                    "kind": 3, "kind_offset": 0, "curve_primary_id": 100,
                    "curve_primary_id_offset": 4,
                    "incidence_words": [0, 0, 0, 0, 1, 1, 0, 0], "incidence_words_offset": 8
                }]}],
                "companion_class_tag": "260", "companion_byte_offset": 700
            }
        }))
        .unwrap();
    let mut scope = crate::records::feature::scope::DesignParameterScope::empty(
        "f3d:Design/BulkStream.dat:design-parameter-scope#1",
        crate::records::feature::scope::DesignScopePayload::Extrude(Some(
            crate::records::feature::scope::DesignExtrudeScope {
                extrude_profile: Some(operand),
                ..crate::records::feature::scope::DesignExtrudeScope::default()
            },
        )),
        1,
    );
    scope
        .try_edit(|draft| {
            draft.history_state_id = Some(1);
            draft.previous_history_state_id = Some(0);
            draft.layout_fixture_tail();
        })
        .unwrap();
    let curve = crate::records::sketch_geometry::SketchCurveIdentity {
        id: "f3d:Design/BulkStream.dat:curve#1".into(),
        record_index: 1,
        owner_reference: Some(42),
        geometry_group: None,
        class_tag: "300".to_owned().try_into().unwrap(),
        byte_offset: 0,
        geometry_offset: 0,
        entity_genesis: None,
        primary_id: std::num::NonZeroU64::new(present).unwrap(),
        secondary_id: 0,
        geometry: None,
        planar_z_noise: None,
        tail_marker: None,
        construction: None,
    };
    let sketch = cadmpeg_ir::sketches::SketchId::mint("f3d:model:sketch#1").unwrap();
    let definition = FeatureDefinition::Operation(FeatureOperation::Extrude {
        profile: ProfileRef::Planar(if resolved {
            PlanarProfileRef::Sketch(sketch)
        } else {
            PlanarProfileRef::sketch_selection(sketch, vec!["selection".to_owned()]).unwrap()
        }),
        direction: cadmpeg_ir::features::extents::ExtrudeDirection::default(),
        start: cadmpeg_ir::features::extents::ExtrudeStart::ProfilePlane {},
        extent: cadmpeg_ir::features::extents::ExtrudeExtent::OneSided {
            side: cadmpeg_ir::features::extents::ExtrudeSide {
                termination: cadmpeg_ir::features::extents::LinearTermination::ThroughAll {},
                draft: None,
            },
        },
        op: cadmpeg_ir::features::operation_settings::BooleanOp::Join,
        solid: None,
        face_maker: None,
        inner_wire_taper: None,
        length_along_profile_normal: Some(false),
        allow_multi_profile_faces: Some(false),
    });
    let (feature, bound) = bind_scope(Some(definition), Some(scope), &[curve]);
    (
        feature
            .source_properties
            .contains_key("profile_from_bodies"),
        bound
            .historical
            .iter()
            .filter(|want| want.selectors.is_empty())
            .map(|want| want.input)
            .collect(),
    )
}

#[test]
fn a_deleted_curve_extrude_with_a_later_consumer_reads_its_result_and_input_bodies() {
    let (from_bodies, inputs) = bind_selected_extrude(101, true);
    assert!(from_bodies);
    assert!(inputs.contains(&true));
    assert!(inputs.contains(&false));
    // With the named curve still there, the profile is not read from the bodies;
    // the result is read to check the replay against, as for every Extrude.
    let (from_bodies, inputs) = bind_selected_extrude(100, true);
    assert!(!from_bodies);
    assert!(inputs.contains(&false));
}

#[test]
fn an_extrude_with_unresolved_regions_is_read_from_its_bodies() {
    let (from_bodies, inputs) = bind_selected_extrude(100, false);
    assert!(from_bodies);
    assert!(inputs.contains(&false));
}

#[test]
fn a_combine_reads_its_result_without_naming_it_an_output() {
    use cadmpeg_ir::features::operation_settings::{BooleanKind, CombineDestination};
    use cadmpeg_ir::features::selections::BodySelection;
    use cadmpeg_ir::features::{CombineOperands, FeatureDefinition, FeatureOperation};
    let bound = bind_join(Some(FeatureDefinition::Operation(
        FeatureOperation::Combine {
            operands: CombineOperands::new(BodySelection::Unresolved, BodySelection::Unresolved)
                .unwrap(),
            op: BooleanKind::Join,
            keep_tools: false,
            destination: CombineDestination::TargetComponent,
        },
    )));
    assert!(bound
        .historical
        .iter()
        .any(|want| want.recovered && !want.input && want.selectors.is_empty()));
    assert!(bound.historical.iter().all(|want| !want.stands_for_active));
}

#[test]
fn a_combine_output_is_only_a_body_read_by_name() {
    use cadmpeg_ir::features::operation_settings::{BooleanKind, CombineDestination};
    use cadmpeg_ir::features::selections::BodySelection;
    use cadmpeg_ir::features::{CombineOperands, FeatureDefinition, FeatureOperation};
    use cadmpeg_ir::history_body::{BodyTopology, HistoryBody, HistoryStateRef};
    let (mut feature, _, _, _) = native_base_feature();
    feature
        .evaluation
        .set_definition(FeatureDefinition::Operation(FeatureOperation::Combine {
            operands: CombineOperands::new(BodySelection::Unresolved, BodySelection::Unresolved)
                .unwrap(),
            op: BooleanKind::Join,
            keep_tools: false,
            destination: CombineDestination::TargetComponent,
        }));
    let body = |slot: i64| {
        let mut body = cadmpeg_ir::examples::unit_cube()
            .unwrap()
            .geometry
            .bodies
            .remove(0);
        body.id = format!("test:history:body#h000{slot}-{slot}")
            .try_into()
            .unwrap();
        HistoryBody {
            id: format!("test:history:nest#h000{slot}").try_into().unwrap(),
            produced_by: Some(feature.id.clone()),
            consumed_by: None,
            state_of: None,
            state: HistoryStateRef {
                ordinal: 0,
                identifier: 5,
            },
            topology: Box::new(BodyTopology::new(body)),
        }
    };
    let bodies = [body(1), body(2)];
    let mut named = stand_in(&feature.id);
    named.slot = 1;
    named.recovered = false;
    named.stands_for_active = false;
    let attach = |feature: &mut cadmpeg_ir::features::Feature, read: &[_]| {
        crate::history::feature_outputs::attach_historical_outputs(
            std::slice::from_mut(feature),
            &bodies,
            std::slice::from_ref(&named),
            read,
        )
        .unwrap();
    };
    let read = |feature: &cadmpeg_ir::features::Feature, by_name: &[_]| {
        crate::history::feature_outputs::output_was_read(
            std::slice::from_ref(feature),
            &bodies,
            by_name,
            &named,
        )
    };
    // A body at the state does not count for a named slot that was not read by name.
    assert!(!read(&feature, &[]));
    assert!(read(&feature, std::slice::from_ref(&named)));
    attach(&mut feature, &[]);
    assert!(feature.evaluation.outputs().is_empty());
    attach(&mut feature, std::slice::from_ref(&named));
    assert_eq!(
        feature.evaluation.outputs(),
        std::slice::from_ref(&bodies[0].topology.body.id)
    );
}

#[test]
fn an_extrude_reads_its_result_without_naming_it_an_output() {
    use cadmpeg_ir::features::profiles::{PlanarProfileRef, ProfileRef};
    use cadmpeg_ir::features::{FeatureDefinition, FeatureOperation};
    let bound = bind_join(Some(FeatureDefinition::Operation(
        FeatureOperation::Extrude {
            profile: ProfileRef::Planar(PlanarProfileRef::Unresolved("profile".into())),
            direction: cadmpeg_ir::features::extents::ExtrudeDirection::default(),
            start: cadmpeg_ir::features::extents::ExtrudeStart::ProfilePlane {},
            extent: cadmpeg_ir::features::extents::ExtrudeExtent::OneSided {
                side: cadmpeg_ir::features::extents::ExtrudeSide {
                    termination: cadmpeg_ir::features::extents::LinearTermination::ThroughAll {},
                    draft: None,
                },
            },
            op: cadmpeg_ir::features::operation_settings::BooleanOp::NewBody,
            solid: None,
            face_maker: None,
            inner_wire_taper: None,
            length_along_profile_normal: Some(false),
            allow_multi_profile_faces: Some(false),
        },
    )));
    assert!(bound
        .historical
        .iter()
        .any(|want| want.recovered && !want.input && !want.stands_for_active));
    assert!(bound.historical.iter().all(|want| !want.stands_for_active));
}

#[test]
fn a_fillet_reads_its_body_before_and_after() {
    use cadmpeg_ir::features::{FeatureDefinition, FeatureOperation};
    let bound = bind_join(Some(FeatureDefinition::Operation(
        FeatureOperation::Fillet {
            groups: cadmpeg_ir::features::selections::NonEmptyMembers::one(
                cadmpeg_ir::features::edge_treatments::FilletGroup {
                    edges: cadmpeg_ir::features::selections::EdgeSelection::All,
                    radius: cadmpeg_ir::features::edge_treatments::RadiusSpec::Constant {
                        radius: cadmpeg_ir::scalar::PositiveLength::new(7.0).unwrap(),
                    },
                    tangency_weight: None,
                },
            ),
        },
    )));
    assert!(bound
        .historical
        .iter()
        .any(|want| want.recovered && want.input));
    assert!(bound
        .historical
        .iter()
        .any(|want| want.recovered && !want.input));
}
