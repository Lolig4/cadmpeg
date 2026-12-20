// SPDX-License-Identifier: Apache-2.0

use crate::history::feature_outputs::recovery_states;
use std::collections::BTreeSet;

fn set(slots: &[i64]) -> BTreeSet<i64> {
    slots.iter().copied().collect()
}

#[test]
fn a_body_the_feature_splits_off_is_read_only_after_it() {
    let (before, after) = (set(&[2]), set(&[2, 6]));
    let states = |slot| recovery_states((20, 10), slot, false, (Some(&before), Some(&after)));
    assert_eq!(states(2), [(20, false), (10, true)]);
    assert_eq!(states(6), [(20, false)]);
}

#[test]
fn a_body_the_feature_removes_is_read_only_before_it() {
    let (before, after) = (set(&[2, 7]), set(&[2]));
    assert_eq!(
        recovery_states((20, 10), 7, false, (Some(&before), Some(&after))),
        [(10, true)]
    );
}

#[test]
fn unknown_state_bodies_do_not_hide_a_slot() {
    assert_eq!(
        recovery_states((20, 10), 3, false, (None, None)),
        [(20, false), (10, true)]
    );
}

#[test]
fn the_only_slot_of_a_feature_is_read_at_both_states() {
    let (before, after) = (set(&[9]), set(&[9]));
    assert_eq!(
        recovery_states((20, 10), 1, true, (Some(&before), Some(&after))),
        [(20, false), (10, true)]
    );
}
