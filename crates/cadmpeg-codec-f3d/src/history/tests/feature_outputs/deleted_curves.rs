// SPDX-License-Identifier: Apache-2.0

use crate::history::feature_outputs::names_missing;
use std::collections::BTreeSet;

fn present(ids: &[u64]) -> BTreeSet<u64> {
    ids.iter().copied().collect()
}

#[test]
fn a_selection_whose_curves_all_exist_names_no_deleted_curve() {
    assert!(!names_missing([4, 9, 4], &present(&[4, 9, 12])));
}

#[test]
fn one_curve_the_sketch_lost_is_enough() {
    assert!(names_missing([4, 9, 31], &present(&[4, 9, 12])));
}

#[test]
fn a_selection_without_members_names_nothing() {
    assert!(!names_missing(std::iter::empty(), &present(&[])));
}

#[test]
fn a_sketch_without_curves_has_lost_all_of_them() {
    assert!(names_missing([1], &present(&[])));
}
