// SPDX-License-Identifier: Apache-2.0
//! A treatment group whose recipes resolve only some members takes the edges the operation
//! recorded as blending at the group radius.

use super::identity;
use crate::design::edge_resolve::radius_completed_edge_group;

const RADIUS: f64 = 0.5;

fn group_of(
    count: u32,
    candidates: &[(i64, f64)],
) -> Vec<crate::records::topology::edge_identity::DesignEdgeIdentityOperand> {
    (0..count)
        .map(|ordinal| identity(ordinal + 1, candidates))
        .collect()
}

fn complete(
    resolved: &[Option<i64>],
    identities: &[crate::records::topology::edge_identity::DesignEdgeIdentityOperand],
) -> Option<Vec<i64>> {
    let identities = identities.iter().collect::<Vec<_>>();
    radius_completed_edge_group(resolved, &identities, RADIUS)
}

#[test]
fn the_blended_edges_the_recipes_leave_out_complete_the_group() {
    // Five members: three resolve (two of them edges that carry no blend of their own),
    // and the transition names three blended edges, one already resolved.
    let identities = group_of(5, &[(10, RADIUS), (12, RADIUS), (14, RADIUS)]);
    let resolved = [Some(11), Some(12), Some(13), None, None];
    assert_eq!(
        complete(&resolved, &identities),
        Some(vec![11, 12, 13, 10, 14])
    );
}

#[test]
fn a_set_that_is_all_resolved_already_is_left_partial() {
    // The missing member is an edge no blend names: nothing proves which one it is.
    let identities = group_of(3, &[(10, RADIUS), (12, RADIUS)]);
    assert_eq!(complete(&[Some(10), Some(12), None], &identities), None);
}

#[test]
fn a_count_that_does_not_match_the_members_is_left_partial() {
    let identities = group_of(4, &[(10, RADIUS), (12, RADIUS), (14, RADIUS)]);
    // Two resolved plus three blended edges name five edges for four members: the set
    // holds an edge that belongs to another group.
    assert_eq!(
        complete(&[Some(11), Some(13), None, None], &identities),
        None
    );
}

#[test]
fn an_edge_that_blends_at_another_radius_stops_the_completion() {
    let identities = group_of(3, &[(10, RADIUS), (12, 2.0)]);
    assert_eq!(complete(&[Some(11), None, None], &identities), None);
}

#[test]
fn identities_that_disagree_or_duplicate_members_stop_the_completion() {
    let mut identities = group_of(3, &[(10, RADIUS), (12, RADIUS)]);
    identities[2] = identity(3, &[(10, RADIUS), (13, RADIUS)]);
    assert_eq!(complete(&[Some(11), None, None], &identities), None);
    let identities = group_of(3, &[(10, RADIUS), (12, RADIUS)]);
    assert_eq!(complete(&[Some(11), Some(11), None], &identities), None);
    // One identity per member.
    assert_eq!(complete(&[Some(11), None], &identities), None);
    // A group with no resolved member has no anchor.
    assert_eq!(complete(&[None, None, None], &identities), None);
}
