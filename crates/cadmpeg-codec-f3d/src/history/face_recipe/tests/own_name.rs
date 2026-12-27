// SPDX-License-Identifier: Apache-2.0
//! A recipe of a changed boundary selects the face that its first prefix
//! operand names.

use super::FaceRecipeIndex;
use crate::history::face_recipe::own_name::{
    first_operand_faces, named_faces, names_own_face, repeated_names,
};
use crate::test_support::history::{
    changed_boundary_operand, face_name_tag, face_operand_21, four_face_bounded_operand,
    tetrahedron_topology, unlocated_recipe_reference,
};
use cadmpeg_core::decode::{BudgetExhausted, WorkBudget};
use cadmpeg_f3d_native::history_records::{
    AsmHistoricalFaceSample, AsmHistoricalTopology, HistoricalFaceSurface,
};
use cadmpeg_f3d_native::ids::brep_face_id;
use cadmpeg_f3d_native::records::topology::face::DesignFaceOperand;
use cadmpeg_ir::geometry::analytic::PlaneSurface;
use cadmpeg_ir::math::{Point3, Vector3};
use std::collections::{BTreeSet, HashSet};

fn own_name(operand: &DesignFaceOperand, topology: &AsmHistoricalTopology) -> Option<i64> {
    FaceRecipeIndex::new(topology)
        .resolve_own_name(operand, topology, &WorkBudget::new(10_000))
        .unwrap()
}

#[test]
#[test]
fn the_faces_of_the_first_operand_do_not_depend_on_the_faces_across_the_edges() {
    let mut operand = changed_boundary_operand();
    operand.recipe_nodes[0]
        .recipe_structure
        .as_mut()
        .unwrap()
        .root = 3;
    let topology = tetrahedron_topology();
    assert!(named_faces(&operand, &topology).is_empty());
    assert_eq!(
        first_operand_faces(&operand, &topology),
        BTreeSet::from([100])
    );

    operand.recipe_prefix_bytes = four_face_bounded_operand().recipe_prefix_bytes;
    assert!(first_operand_faces(&operand, &topology).is_empty());
}

/// [`changed_boundary_operand`] where `faces` name the faces of the edge of the
/// last node. The nodes after the first are not split.
fn face_group_operand(faces: &[i32]) -> DesignFaceOperand {
    let mut operand = changed_boundary_operand();
    operand.recipe_nodes.truncate(1);
    let node = operand.recipe_nodes[0].program.clone();
    let count = i32::try_from(faces.len()).unwrap();
    operand.recipe_program = [0, -1, 2].into_iter().chain(node).collect();
    operand.recipe_program.extend([-1, -1, count]);
    for &face in faces {
        operand.recipe_program.extend([face, -1]);
    }
    operand.recipe_program.extend([2, -1]);
    for _ in 0..2 {
        operand
            .recipe_program
            .extend([3, 2, -1, 0, -1, 3, -1, 0, 0, -1]);
    }
    operand
}

#[test]
fn a_node_that_counts_more_than_two_operands_names_the_own_face() {
    let topology = tetrahedron_topology();
    let operand = face_group_operand(&[2, 0, 3]);
    assert!(!FaceRecipeIndex::reads(&operand));
    assert!(names_own_face(&operand));
    assert_eq!(own_name(&operand, &topology), Some(100));

    let mut rivals = operand;
    rivals.recipe_references[0]
        .candidate_faces
        .push(brep_face_id(101));
    assert_eq!(own_name(&rivals, &topology), Some(100));
}

#[test]
fn a_node_that_counts_more_than_two_operands_needs_the_first_one() {
    assert!(!names_own_face(&face_group_operand(&[2, 1, 3])));
    assert!(!names_own_face(&face_group_operand(&[2, 0, 4])));
    let mut cut = face_group_operand(&[2, 0, 3]);
    cut.recipe_program.pop();
    assert!(!names_own_face(&cut));
    let mut miscounted = face_group_operand(&[2, 0, 3]);
    miscounted.recipe_program[2] = 3;
    assert!(!names_own_face(&miscounted));
}

fn two_named_faces_that_bind_the_same_nodes_need_a_complete_name() {
    let mut topology = tetrahedron_topology();
    let mut operand = changed_boundary_operand();
    operand.recipe_references[0]
        .candidate_faces
        .push(brep_face_id(101));
    operand.recipe_references[1]
        .candidate_faces
        .push(brep_face_id(100));
    assert_eq!(own_name(&operand, &topology), None);
    topology.persistent_subentity_tags = vec![
        face_name_tag(100, "face0", &[0, 7]),
        face_name_tag(101, "face0", &[0]),
    ]
    .into();
    assert_eq!(own_name(&operand, &topology), Some(101));
    topology.persistent_subentity_tags = vec![
        face_name_tag(100, "face0", &[0]),
        face_name_tag(101, "face0", &[0]),
    ]
    .into();
    assert_eq!(own_name(&operand, &topology), None);

    // The operation settles which of the two faces the recipe names.
    let index = FaceRecipeIndex::new(&topology);
    let admitted = |faces: &[i64]| {
        let work = WorkBudget::new(10_000);
        let admits = |face| faces.contains(&face);
        let admitted = index.resolve_admitted_own_name(&operand, &topology, admits, &work);
        let deleted: HashSet<i64> = faces.iter().copied().collect();
        let of_deleted = index.resolve_deleted_own_name(&operand, &topology, &deleted, &work);
        let of_deleted = of_deleted.map(|read| read.map(|(face, _)| face));
        assert_eq!(admitted, of_deleted, "{faces:?}");
        admitted.unwrap()
    };
    assert_eq!(admitted(&[]), None);
    assert_eq!(admitted(&[100]), Some(100));
    assert_eq!(admitted(&[101, 102]), Some(101));
    assert_eq!(admitted(&[100, 101]), None);
}

#[test]
fn the_comparison_of_named_faces_stops_at_its_work_limit() {
    let topology = tetrahedron_topology();
    let read = FaceRecipeIndex::new(&topology).resolve_own_name(
        &changed_boundary_operand(),
        &topology,
        &WorkBudget::new(1),
    );
    assert!(matches!(read, Err(BudgetExhausted)));
}

#[test]
fn a_deleted_face_that_a_recipe_names_alone_needs_no_further_work() {
    let mut topology = tetrahedron_topology();
    topology.persistent_subentity_tags = vec![face_name_tag(100, "face0", &[0])].into();
    let operand = changed_boundary_operand();
    let index = FaceRecipeIndex::new(&topology);
    let work = (1..10_000)
        .find(|&work| {
            let work = WorkBudget::new(work);
            index.resolve_own_name(&operand, &topology, &work).is_ok()
        })
        .unwrap();
    for (deleted, sole) in [(100, true), (101, false)] {
        let deleted = HashSet::from([deleted]);
        let work = WorkBudget::new(work);
        let read = index.resolve_deleted_own_name(&operand, &topology, &deleted, &work);
        assert!(matches!(read, Ok(Some((100, found))) if found == sole));
    }
}

#[test]
fn a_simple_recipe_keeps_the_faces_that_repeat_its_whole_reference_lists() {
    let repeated = |names: &[(&str, &[i64])]| {
        let mut operand = face_operand_21(1, &[0, -1]);
        operand.resolved_face_slots = vec![100, 101, 102, 103];
        for (ordinal, (token, numbers)) in (0_u64..).zip(names) {
            for number in *numbers {
                let mut reference = unlocated_recipe_reference(1, token, *number, &[]);
                reference.operand_offset = Some(1);
                reference.token_offset = 10 + ordinal;
                operand.recipe_references.push(reference);
            }
        }
        let topology = AsmHistoricalTopology {
            persistent_subentity_tags: vec![
                face_name_tag(100, "side", &[3, 7, 8]),
                face_name_tag(101, "side", &[3, 7]),
                face_name_tag(101, "cap", &[7]),
                face_name_tag(102, "cap", &[7]),
                face_name_tag(103, "side", &[7]),
            ]
            .into(),
            ..AsmHistoricalTopology::default()
        };
        repeated_names(&operand, &topology, &WorkBudget::new(1_000)).unwrap()
    };
    assert_eq!(repeated(&[("side", &[3, 7])]), BTreeSet::from([101]));
    assert_eq!(repeated(&[("cap", &[7])]), BTreeSet::from([101, 102]));
    assert_eq!(
        repeated(&[("side", &[3, 7]), ("cap", &[7])]),
        BTreeSet::from([101])
    );
    assert!(repeated(&[("side", &[7]), ("cap", &[7])]).is_empty());
}

/// A join leaves the consumed body with its faces in the state. The faces of
/// one name in one plane are the copies of one face.
#[test]
fn two_alike_faces_in_one_plane_are_copies() {
    let mut operand = changed_boundary_operand();
    operand.recipe_references[0]
        .candidate_faces
        .push(brep_face_id(101));
    operand.recipe_references[1]
        .candidate_faces
        .push(brep_face_id(100));
    let copies = |height: f64, reversed| {
        let mut topology = tetrahedron_topology();
        topology.persistent_subentity_tags = [100, 101]
            .map(|face| face_name_tag(face, "face0", &[0]))
            .to_vec()
            .into();
        topology.face_samples = [(100, 0.0, false), (101, height, reversed)]
            .map(|(face, z, reversed)| AsmHistoricalFaceSample {
                face,
                surface: HistoricalFaceSurface::Plane(
                    PlaneSurface::try_new(
                        Point3::new(face as f64, 0.0, z),
                        Vector3::new(0.0, 0.0, 1.0),
                        Vector3::new(1.0, 0.0, 0.0),
                    )
                    .unwrap(),
                ),
                reversed,
            })
            .to_vec()
            .into();
        let index = FaceRecipeIndex::new(&topology);
        let work = WorkBudget::new(10_000);
        index
            .resolve_own_name_copies(&operand, &topology, &work)
            .unwrap()
    };
    assert_eq!(copies(0.0, false), [100, 101]);
    assert!(copies(1.0, false).is_empty());
    assert!(copies(0.0, true).is_empty());
}
