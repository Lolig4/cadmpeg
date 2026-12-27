// SPDX-License-Identifier: Apache-2.0
use super::*;
use cadmpeg_f3d_native::records::feature::scope::DesignFeatureKind;
use cadmpeg_f3d_native::records::topology::extrude_selection::DesignExtrudeFaceRole;
use crate::test_support::history::{
    face_name_tag, history_of_topologies, history_scope, standard_prefix_operand,
    tetrahedron_topology,
};
use cadmpeg_core::serde_erase::json;

const STREAM: &str = "f3d:Design/BulkStream.dat";
const OWN: &str = "f3d:test/BREP.own:asm-history#0";
const OTHER: &str = "f3d:test/BREP.other:asm-history#0";

struct Fixture {
    operands: Vec<DesignFaceOperand>,
    scopes: Vec<DesignParameterScope>,
    groups: Vec<DesignConstructionOperandGroup>,
    histories: Vec<AsmHistory>,
    scope_histories: HashMap<String, String>,
    order: Vec<u64>,
    occurrences: Vec<DesignComponentOccurrence>,
}

impl Fixture {
    fn bind(&mut self) -> usize {
        let order = self.order.iter();
        let timeline = cadmpeg_f3d_native::records::entity_header::DesignFeatureTimeline::try_new(
            cadmpeg_f3d_native::ids::native_design_feature_timeline_id_in_stream(STREAM, 0),
            cadmpeg_f3d_native::records::entity_header::DesignTimelineFrame::test_items(
                0,
                order
                    .map(|&value| cadmpeg_f3d_native::records::identity::Located { value, offset: 0 })
                    .collect(),
            )
            .unwrap(),
            cadmpeg_f3d_native::records::references::DesignClassTag::try_from("256".to_owned()).unwrap(),
            std::num::NonZeroU64::new(1).unwrap(),
            0,
            std::num::NonZeroU64::new(1).unwrap(),
        )
        .unwrap();
        bind(
            &mut self.operands,
            &Inputs {
                scopes: &self.scopes,
                groups: &self.groups,
                histories: &self.histories,
                scope_histories: &self.scope_histories,
                timelines: &[timeline],
                occurrences: &self.occurrences,
            },
        )
        .unwrap()
        .len()
    }

    fn face(&self) -> Option<(&str, i64)> {
        let face = self.operands[0].foreign_face.as_ref()?;
        Some((face.source.as_str(), face.slot))
    }
}

/// A tetrahedron whose faces carry the names of the recipe references.
fn named_tetrahedron() -> cadmpeg_f3d_native::history_records::AsmHistoricalTopology {
    let mut topology = tetrahedron_topology();
    topology.persistent_subentity_tags = (0..4)
        .map(|n| face_name_tag(100 + n, &format!("face{n}"), &[n]))
        .collect();
    topology
}

/// The named tetrahedron with the plane of its face 100.
fn sampled_tetrahedron() -> cadmpeg_f3d_native::history_records::AsmHistoricalTopology {
    let plane = cadmpeg_ir::geometry::analytic::PlaneSurface::try_new(
        cadmpeg_ir::math::Point3::new(0.0, 0.0, 8.0),
        cadmpeg_ir::math::Vector3::new(0.0, 0.0, 1.0),
        cadmpeg_ir::math::Vector3::new(1.0, 0.0, 0.0),
    )
    .unwrap();
    let mut topology = named_tetrahedron();
    topology.face_samples = vec![cadmpeg_f3d_native::history_records::AsmHistoricalFaceSample {
        face: 100,
        surface: cadmpeg_f3d_native::history_records::HistoricalFaceSurface::Plane(plane),
        reversed: true,
    }]
    .into();
    topology
}

/// Scope 5 leaves a named tetrahedron in the other history. Scope 10 ends at
/// one of its faces.
fn fixture() -> Fixture {
    let mut operand = standard_prefix_operand();
    for reference in &mut operand.recipe_references {
        reference.candidate_faces.clear();
    }
    let stream = STREAM;
    operand.id = format!("{stream}:design-face-operand#21");
    let scope = |record: u32, current, previous| {
        let id = format!("{stream}:design-parameter-scope#{record}");
        history_scope(&id, DesignFeatureKind::Extrude, record, current, previous)
    };
    let scopes = vec![scope(5, Some(1), Some(0)), scope(10, Some(1), Some(0))];
    let group: DesignConstructionOperandGroup = json::from_value(cadmpeg_core::json!({
        "id": format!("{stream}:design-construction-operand-group#20"),
        "scope_record_index":10,"scope_reference_ordinal":0,
        "record_index":20,"byte_offset":0,"class_tag":"338","members":[21],"member_offsets":[0],
        "frame":{"member_count_offset":0,"opaque_index":1,"opaque_index_offset":18,
            "opaque_scalar":0.0,"opaque_scalar_offset":22,"variant":false},
        "role":0x0000_0011_0000_0000_u64,"extrude_role":"faces","extrude_face_role":"termination",
        "role_offset":0,"paired_class_tag":"261","paired_byte_offset":0
    }))
    .unwrap();
    assert_eq!(
        group.extrude_face_role(),
        Some(DesignExtrudeFaceRole::Termination)
    );
    let empty = cadmpeg_f3d_native::history_records::AsmHistoricalTopology::default;
    Fixture {
        operands: vec![operand],
        scope_histories: HashMap::from([
            (scopes[0].id.clone(), OTHER.to_owned()),
            (scopes[1].id.clone(), OWN.to_owned()),
        ]),
        scopes,
        groups: vec![group],
        histories: vec![
            history_of_topologies("f3d:test:own", OWN, [empty(), tetrahedron_topology()]),
            history_of_topologies("f3d:test:other", OTHER, [empty(), named_tetrahedron()]),
        ],
        order: vec![5, 10],
        occurrences: Vec::new(),
    }
}

#[test]
fn an_extrude_limit_selects_a_face_of_another_body_history() {
    let mut fixture = fixture();
    assert_eq!(fixture.bind(), 0);
    assert_eq!(fixture.face(), Some(("other", 100)));
}

#[test]
fn a_changed_boundary_selects_the_named_face_with_a_loss() {
    let mut fixture = fixture();
    fixture.operands[0].recipe_references[2].token = "gone".into();
    assert_eq!(fixture.bind(), 1);
    assert_eq!(fixture.face(), Some(("other", 100)));
}

#[test]
fn a_body_history_that_only_later_features_change_is_not_read() {
    let mut fixture = fixture();
    fixture.order.reverse();
    assert_eq!(fixture.bind(), 0);
    assert_eq!(fixture.face(), None);
}

#[test]
fn an_operand_that_names_its_own_history_keeps_it() {
    let mut fixture = fixture();
    fixture.operands[0].recipe_references[0].candidate_faces = vec![cadmpeg_f3d_native::ids::brep_face_id(100)];
    assert_eq!(fixture.bind(), 0);
    assert_eq!(fixture.face(), None);
}

#[test]
fn a_name_that_two_other_histories_hold_selects_no_face() {
    let mut fixture = fixture();
    let third = "f3d:test/BREP.third:asm-history#0";
    let id = format!("{}:design-parameter-scope#7", STREAM);
    let scope = history_scope(&id, DesignFeatureKind::Extrude, 7, Some(1), Some(0));
    fixture.scope_histories.insert(id, third.to_owned());
    fixture.scopes.push(scope);
    fixture.histories.push(history_of_topologies(
        "f3d:test:third",
        third,
        [
            cadmpeg_f3d_native::history_records::AsmHistoricalTopology::default(),
            named_tetrahedron(),
        ],
    ));
    fixture.order = vec![5, 7, 10];
    assert_eq!(fixture.bind(), 0);
    assert_eq!(fixture.face(), None);
}

/// A component that stands in another place has the face in another place.
#[test]
fn a_selected_face_keeps_its_geometry_where_no_component_is_moved() {
    let occurrence = |x| {
        let mut row = crate::test_support::component_occurrence(
            STREAM,
            30,
            31,
            "2ad641b3-9ea3-4e5f-a4da-926c3faeccaf",
        );
        row.current_pose = Some(cadmpeg_f3d_native::records::xref::XrefCurrentPose {
            transform: Some(
                [
                    [1.0, 0.0, 0.0, x],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ]
                .try_into()
                .unwrap(),
            ),
            carrier_record_index: 30,
            frame_bytes: Vec::new().into(),
            superseded: false,
        });
        row
    };
    for (x, held) in [(0.0, true), (2.0, false)] {
        let mut fixture = fixture();
        fixture.histories[1] = history_of_topologies(
            "f3d:test:other",
            OTHER,
            [
                cadmpeg_f3d_native::history_records::AsmHistoricalTopology::default(),
                sampled_tetrahedron(),
            ],
        );
        fixture.occurrences = vec![occurrence(x)];
        assert_eq!(fixture.bind(), 0);
        assert_eq!(fixture.face(), Some(("other", 100)));
        let face = fixture.operands[0].foreign_face.as_ref().unwrap();
        assert_eq!(face.geometry.is_some(), held);
        assert!(face
            .geometry
            .iter()
            .all(|face| face.slot == 100 && face.reversed && face.witness.surface.is_some()));
    }
}
