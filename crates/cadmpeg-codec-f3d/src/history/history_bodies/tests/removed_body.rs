// SPDX-License-Identifier: Apache-2.0

use super::super::drop_unexplained_faceless;
use cadmpeg_ir::features::FeatureId;
use cadmpeg_ir::history_body::{BodyTopology, HistoryBody, HistoryStateRef};

fn nest(
    ordinal: u32,
    (produced_by, consumed_by): (Option<&FeatureId>, Option<&FeatureId>),
    faces: bool,
) -> HistoryBody {
    let mut cube = cadmpeg_ir::examples::unit_cube().unwrap().geometry;
    let mut body = cube.bodies.remove(0);
    body.id = "test:history:body#h-4".try_into().unwrap();
    let mut topology = BodyTopology::new(body);
    if faces {
        topology.faces = cube.faces;
    }
    HistoryBody {
        id: format!("test:history:nest#{ordinal}").try_into().unwrap(),
        produced_by: produced_by.cloned(),
        consumed_by: consumed_by.cloned(),
        state_of: None,
        state: HistoryStateRef {
            ordinal,
            identifier: i64::from(ordinal),
        },
        topology: Box::new(topology),
    }
}

#[test]
fn a_faceless_result_is_kept_only_for_a_body_the_feature_had_before_it() {
    let feature = FeatureId::mint("test:model:feature#cut").unwrap();
    let asked = [(&feature, 4)];
    let mut removed = vec![
        nest(0, (None, Some(&feature)), true),
        nest(1, (Some(&feature), None), false),
    ];
    drop_unexplained_faceless(&mut removed, &asked);
    assert_eq!(removed.len(), 2);

    let mut never_there = vec![nest(1, (Some(&feature), None), false)];
    drop_unexplained_faceless(&mut never_there, &asked);
    assert!(never_there.is_empty());

    // A faceless body that no recovery asked for is left as it was read.
    let mut stored = vec![nest(1, (Some(&feature), None), false)];
    drop_unexplained_faceless(&mut stored, &[]);
    assert_eq!(stored.len(), 1);
}
