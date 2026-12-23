// SPDX-License-Identifier: Apache-2.0

use super::*;

#[test]
fn a_history_body_does_not_serialize_discarded_native_records() {
    use cadmpeg_core::decode::{test_support::charged_at, ResourceDimension};

    let bytes = carrier_bytes(RefWidth::Eight, true);
    let arena = DecodeArena::new();
    let (ctx, _) =
        DecodeContext::from_root_bytes(&bytes, &arena, &DecodePolicy::default()).unwrap();
    let (decoded, serialized) = charged_at(
        ResourceDimension::RetainedBytes,
        "serialize native record",
        || {
            fill_roles(
                &ctx,
                &bytes,
                RefWidth::Eight,
                (1, MAX_HISTORY_BODY_WORK),
                (true, false),
                1,
            )
        },
    );
    let (bodies, losses) = decoded.expect("history decode");
    assert_eq!(bodies.len(), 1, "{losses:?}");
    assert_eq!(serialized, 0, "the history evidence uses neutral geometry");
    assert!(ctx.resource_refusal().is_none());
}

#[test]
fn captured_output_wants_follow_the_others_of_every_history() {
    let feature = feature("base");
    let want = |capture_current| Want {
        origin: &feature,
        producer: Some(&feature),
        consumer: None,
        identity: None,
        state: 3,
        slot: 1,
        capture_current,
        selectors: Vec::new(),
        recovered: false,
        consumed: false,
    };
    let wants = BTreeMap::from([
        (0, vec![want(true), want(false)]),
        (1, vec![want(true)]),
        (2, vec![want(false)]),
    ]);
    let (others, captured) = split_captures(wants);
    assert_eq!(others.keys().copied().collect::<Vec<_>>(), [0, 2]);
    assert_eq!(captured.keys().copied().collect::<Vec<_>>(), [0, 1]);
    assert!(others.values().flatten().all(|want| !want.capture_current));
    assert!(captured.values().flatten().all(|want| want.capture_current));
}

#[test]
fn the_retained_rows_count_every_row_of_every_body() {
    let (bodies, losses) = run(true, RefWidth::Eight, 2, MAX_HISTORY_BODY_WORK);
    assert!(losses.is_empty(), "{losses:?}");
    assert_eq!(bodies.len(), 2);
    let one = retained_rows(&bodies[..1]);
    assert!(one > bodies[0].topology.faces.len());
    assert_eq!(retained_rows(&bodies), one + retained_rows(&bodies[1..]));
    assert_eq!(retained_rows(&[]), 0);
}

/// The least work budget with which the bodies of `slots` at state 12 are all read.
fn least_work(bytes: &[u8], slots: &[i64]) -> usize {
    (0..1 << 12)
        .find(|&work| read_slots(bytes, slots, work).0.len() == slots.len())
        .expect("a small budget reads the bodies")
}

fn read_slots(
    bytes: &[u8],
    slots: &[i64],
    work: usize,
) -> (Vec<HistoryBody>, Vec<cadmpeg_ir::report::loss::LossNote>) {
    let wants: Vec<_> = slots.iter().map(|&slot| (slot, Vec::new())).collect();
    read_wants(bytes, &wants, work)
}

/// The read of one want of `slot` that names its body by `selectors`.
fn read_selected(
    bytes: &[u8],
    slot: i64,
    selectors: Vec<u64>,
) -> (Vec<HistoryBody>, Vec<cadmpeg_ir::report::loss::LossNote>) {
    read_wants(bytes, &[(slot, selectors)], MAX_HISTORY_BODY_WORK)
}

fn read_wants(
    bytes: &[u8],
    requested: &[(i64, Vec<u64>)],
    work: usize,
) -> (Vec<HistoryBody>, Vec<cadmpeg_ir::report::loss::LossNote>) {
    let arena = DecodeArena::new();
    let (ctx, _) = DecodeContext::from_root_bytes(bytes, &arena, &DecodePolicy::default()).unwrap();
    let mut allowance = u64::MAX;
    let history = super::super::super::decode(
        &ctx,
        bytes,
        "test",
        RefWidth::Eight,
        &mut allowance,
        &WorkBudget::new(1 << 20),
    )
    .unwrap()
    .unwrap();
    let feature = feature("base");
    let wants = requested
        .iter()
        .map(|(slot, selectors)| Want {
            origin: &feature,
            producer: None,
            consumer: Some(&feature),
            state: 12,
            slot: *slot,
            identity: None,
            capture_current: false,
            selectors: selectors.clone(),
            recovered: false,
            consumed: true,
        })
        .collect::<Vec<_>>();
    let mut bodies = Vec::new();
    let mut losses = Vec::new();
    fill_history(
        &ctx,
        bytes,
        (&history, None),
        &wants,
        (&mut bodies, &mut StateBodies::new()),
        &WorkBudget::new(work),
        &mut losses,
    )
    .unwrap();
    (bodies, losses)
}

#[test]
fn a_second_body_of_a_state_costs_the_records_it_reads() {
    // State 12 holds the header and two bodies of five records each (body, lump, shell,
    // face, surface), and no record has a second revision.
    let table = 1 + 2 * 5;
    let (archive, closure) = (table, 1 + 5);
    let bytes = deleted_bytes(RefWidth::Eight);
    let one = least_work(&bytes, &[1]);
    let both = least_work(&bytes, &[1, 6]);
    assert_eq!(
        one,
        table + archive,
        "the state's index and the record subtypes"
    );
    assert_eq!(
        both,
        one + closure,
        "the second body's records and the header"
    );
    let (bodies, losses) = read_slots(&bytes, &[1, 6], both - 1);
    assert_eq!(bodies.len(), 1);
    assert_eq!(losses.len(), 1);
    assert_eq!(
        losses[0].code,
        F3dLossCode::FeatureHistoryBodyBounded.note("bounded").code
    );
}

#[test]
fn a_spent_budget_stops_the_walks_of_a_state() {
    let bytes = deleted_bytes(RefWidth::Eight);
    let one = least_work(&bytes, &[1]);
    let mut slots = vec![1];
    slots.resize(65, 6);
    CLOSURE_WALKS.with(|walks| walks.set(0));
    let (bodies, losses) = read_slots(&bytes, &slots, one);
    assert_eq!(bodies.len(), 1);
    assert_eq!(losses.len(), 64);
    assert!(losses
        .iter()
        .all(|loss| loss.code == F3dLossCode::FeatureHistoryBodyBounded.note("bounded").code));
    // The body that was read, and the one whose payment failed.
    assert_eq!(CLOSURE_WALKS.with(std::cell::Cell::get), 2);
}

#[test]
fn a_body_that_is_not_read_is_refused_for_its_own_reason() {
    let bytes = deleted_bytes(RefWidth::Eight);
    // Slot 99 has no record and slot 2 holds a lump.
    for slot in [99, 2] {
        let (bodies, losses) = read_slots(&bytes, &[slot], MAX_HISTORY_BODY_WORK);
        assert!(bodies.is_empty());
        let [loss] = losses.as_slice() else {
            panic!("one loss: {losses:?}")
        };
        assert!(
            loss.message
                .ends_with("the slot holds no body at this state"),
            "{loss:?}"
        );
    }
    let (bodies, losses) = read_selected(&bytes, 1, vec![12345]);
    assert!(bodies.is_empty());
    let [loss] = losses.as_slice() else {
        panic!("one loss: {losses:?}")
    };
    assert!(
        loss.message
            .ends_with("no recorded selector names the body in the slot"),
        "{loss:?}"
    );
}

#[test]
fn a_slot_of_a_state_is_one_body_for_every_feature_that_asks() {
    let bytes = deleted_bytes(RefWidth::Eight);
    let (mut bodies, losses) = read_slots(&bytes, &[6], MAX_HISTORY_BODY_WORK);
    assert!(losses.is_empty(), "{losses:?}");
    let [body] = bodies.as_mut_slice() else {
        panic!("one body")
    };
    let maker = feature("maker");
    assert!(!add_roles(body, 13, Some(&maker), None), "another state");
    assert!(add_roles(body, 12, Some(&maker), None));
    assert_eq!(body.produced_by.as_ref(), Some(&maker.id));
    // Nothing is added a second time, and no feature takes another's role.
    assert!(!add_roles(body, 12, Some(&maker), None));
    assert!(!add_roles(body, 12, None, Some(&feature("second"))));
    body.consumed_by = None;
    assert!(!add_roles(body, 12, Some(&feature("second")), Some(&maker)));
    assert!(body.consumed_by.is_none());
}
