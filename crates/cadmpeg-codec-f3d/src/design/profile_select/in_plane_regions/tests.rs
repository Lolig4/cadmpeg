// SPDX-License-Identifier: Apache-2.0

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use super::{interval, of_operand, CurveSource, InPlaneSketch};
use crate::design::extrusions::Extrusion;
use crate::design::profile_select::{
    bind_extrude_profile_selections, ExtrudeBindInputs, ExtrudeProfileResolution,
    ProfileGeometryWork, SketchCurveSelectionResolution, SketchProfileResolution,
};
use crate::design::profiles::{PlanarProfileRef, ProfileRef};
use crate::design::sketches::{SpatialSketch, SpatialSketchEntity, SpatialSketchGeometry};
use crate::loss::F3dLossCode;
use crate::test_support::region_selection::sketch_placement;
use cadmpeg_core::json;
use cadmpeg_core::serde_erase::json;
use cadmpeg_f3d_native::ids::{native_stream, neutral_spatial_sketch_curve_id};
use cadmpeg_f3d_native::records::feature::scope::{
    DesignExtrudeScope, DesignParameterScope, DesignScopePayload,
};
use cadmpeg_f3d_native::records::sketch_geometry::{SketchCurveGeometry, SketchCurveIdentity};
use cadmpeg_f3d_native::records::topology::sketch_profile::DesignSketchProfileOperand;
use cadmpeg_ir::math::{Point2, Point3, Vector3};
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::scalar::{Angle, Length, PositiveLength};
use cadmpeg_ir::units::{FinitePoint3, UnitVector3};

const TOLERANCE: f64 = 1.0e-6;
const EPS_PARAMETER: f64 = 1.0e-9;
/// The height at which the test design places the Sketch plane.
const HEIGHT: f64 = 7.0;

/// The curve, whether the ring runs it backward, and piece `k` of `n`.
type Member = (u32, bool, [u32; 2]);

const BOTTOM: u32 = 1;
const RIGHT: u32 = 2;
const TOP: u32 = 3;
const LEFT: u32 = 4;
const POST: u32 = 5;
const RAISED: u32 = 6;
const DISC: u32 = 7;
const BALL: u32 = 8;
const INNER: u32 = 9;
const OUTER: u32 = 10;
const ACROSS: u32 = 11;

const LEFT_CELL: [Member; 4] = [
    (BOTTOM, false, [1, 2]),
    (POST, false, [2, 3]),
    (TOP, false, [2, 2]),
    (LEFT, false, [1, 1]),
];
const RIGHT_CELL: [Member; 4] = [
    (BOTTOM, false, [2, 2]),
    (RIGHT, false, [1, 1]),
    (TOP, false, [1, 2]),
    (POST, true, [2, 3]),
];

fn finite(x: f64, y: f64, z: f64) -> FinitePoint3 {
    FinitePoint3::new(Point3::new(x, y, z)).unwrap()
}

fn unit(x: f64, y: f64, z: f64) -> UnitVector3 {
    UnitVector3::normalized(Vector3::new(x, y, z)).unwrap()
}

fn line(start: [f64; 3], end: [f64; 3]) -> SketchCurveGeometry {
    SketchCurveGeometry::Line {
        start: finite(start[0], start[1], start[2]),
        end: finite(end[0], end[1], end[2]),
        direction: unit(end[0] - start[0], end[1] - start[1], end[2] - start[2]),
        normal: unit(0.0, 0.0, 1.0),
    }
}

fn arc(center: [f64; 2], radius: f64, up: f64, [start, end]: [f64; 2]) -> SketchCurveGeometry {
    SketchCurveGeometry::Arc {
        center: finite(center[0], center[1], 0.0),
        normal: unit(0.0, 0.0, up),
        reference_direction: unit(1.0, 0.0, 0.0),
        radius: PositiveLength::new(radius).unwrap(),
        start_angle: Angle::new(start).unwrap(),
        end_angle: Angle::new(end).unwrap(),
    }
}

/// A 10 by 6 rectangle that a post divides at `u = 4`, a line that leaves the
/// Sketch plane, and a disc in the right cell. Away from them, a line crosses
/// the band between two concentric circles, and a ball in the band misses both
/// circles by less than the tolerance.
fn curves() -> Vec<(u32, SketchCurveGeometry)> {
    vec![
        (BOTTOM, line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])),
        (RIGHT, line([10.0, 0.0, 0.0], [10.0, 6.0, 0.0])),
        (TOP, line([10.0, 6.0, 0.0], [0.0, 6.0, 0.0])),
        (LEFT, line([0.0, 6.0, 0.0], [0.0, 0.0, 0.0])),
        (POST, line([4.0, -2.0, 0.0], [4.0, 8.0, 0.0])),
        (RAISED, line([1.0, 1.0, 0.0], [2.0, 2.0, 3.0])),
        (DISC, arc([7.0, 3.0], 1.0, 1.0, [0.0, TAU])),
        (BALL, arc([40.0, 0.0], 3.0 - 1.0e-7, 1.0, [0.0, TAU])),
        (INNER, arc([40.0, -20.0], 17.0, 1.0, [0.0, TAU])),
        (OUTER, arc([40.0, -20.0], 23.0, 1.0, [0.0, TAU])),
        (ACROSS, line([45.0, -10.0, 0.0], [45.0, 10.0, 0.0])),
    ]
}

/// The curves of [`curves`] with the plane of all but [`RAISED`] turned to the
/// frame `u`, `v` at `origin`.
fn turned_curves(origin: [f64; 3], u: [f64; 3], v: [f64; 3]) -> Vec<(u32, SketchCurveGeometry)> {
    turned(curves(), origin, u, v)
}

/// `curves` with the XY plane turned to the frame `u`, `v` at `origin`.
fn turned(
    curves: Vec<(u32, SketchCurveGeometry)>,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
) -> Vec<(u32, SketchCurveGeometry)> {
    let w = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let vector = |x: f64, y: f64, z: f64| [0, 1, 2].map(|i| x * u[i] + y * v[i] + z * w[i]);
    let point = |at: FinitePoint3| {
        let at = at.get();
        let [x, y, z] = vector(at.x, at.y, at.z);
        finite(origin[0] + x, origin[1] + y, origin[2] + z)
    };
    let direction = |of: UnitVector3| {
        let of = of.as_raw();
        let [x, y, z] = vector(of.x, of.y, of.z);
        unit(x, y, z)
    };
    curves
        .into_iter()
        .map(|(primary, geometry)| {
            let turned = match geometry {
                SketchCurveGeometry::Line {
                    start,
                    end,
                    direction: along,
                    normal,
                } => SketchCurveGeometry::Line {
                    start: point(start),
                    end: point(end),
                    direction: direction(along),
                    normal: direction(normal),
                },
                SketchCurveGeometry::Arc {
                    center,
                    normal,
                    reference_direction,
                    radius,
                    start_angle,
                    end_angle,
                } => SketchCurveGeometry::Arc {
                    center: point(center),
                    normal: direction(normal),
                    reference_direction: direction(reference_direction),
                    radius,
                    start_angle,
                    end_angle,
                },
                _ => panic!("a line or a circle"),
            };
            (primary, turned)
        })
        .collect()
}

fn placed(geometry: &SketchCurveGeometry) -> SpatialSketchGeometry {
    let lift = |point: FinitePoint3| {
        let point = point.get();
        Point3::new(point.x, point.y, point.z + HEIGHT)
    };
    match geometry {
        SketchCurveGeometry::Line { start, end, .. } => {
            SpatialSketchGeometry::line(lift(*start), lift(*end)).unwrap()
        }
        SketchCurveGeometry::Arc {
            center,
            normal,
            reference_direction,
            radius,
            ..
        } => SpatialSketchGeometry::circle(
            lift(*center),
            *normal.as_raw(),
            *reference_direction.as_raw(),
            Length::new(radius.get()).unwrap(),
        )
        .unwrap(),
        _ => panic!("a line or a circle"),
    }
}

fn identity(primary: u32, geometry: SketchCurveGeometry) -> SketchCurveIdentity {
    SketchCurveIdentity {
        id: format!("f3d:Design/BulkStream.dat:curve#{primary}"),
        record_index: primary,
        owner_reference: Some(42),
        geometry_group: None,
        class_tag: "300".to_owned().try_into().unwrap(),
        byte_offset: 0,
        geometry_offset: 0,
        entity_genesis: None,
        primary_id: std::num::NonZeroU64::new(u64::from(primary)).unwrap(),
        secondary_id: 0,
        geometry: Some(geometry),
        planar_z_noise: None,
        tail_marker: None,
        construction: None,
        fixed: None,
    }
}

/// An operand with one selected region for each entry of `regions`. The first
/// ring of a region is its outer loop.
fn operand(regions: &[&[&[Member]]]) -> DesignSketchProfileOperand {
    operand_of_cells(regions, &[])
}

/// [`operand`] with the cells that the curves cut out of its regions: the region, and the ring.
fn operand_of_cells(
    regions: &[&[&[Member]]],
    cells: &[(usize, &[Member])],
) -> DesignSketchProfileOperand {
    let stored = |ordinal: usize, hole: bool, ring: &[Member]| {
        let members: Vec<_> = ring
            .iter()
            .map(|(primary, reversed, [piece, count])| {
                json!({
                    "kind": 3, "kind_offset": 0, "curve_primary_id": primary,
                    "curve_primary_id_offset": 4,
                    "incidence_words": [0, 0, 0, u32::from(*reversed), piece, count, 0, 0],
                    "incidence_words_offset": 8,
                })
            })
            .collect();
        json!({
            "member_count_offset": 340, "members": members,
            "region_ordinal": ordinal, "hole": hole,
        })
    };
    let mut loops = Vec::new();
    for (ordinal, rings) in regions.iter().enumerate() {
        for (place, ring) in rings.iter().enumerate() {
            loops.push(stored(ordinal, place > 0, ring));
        }
    }
    let cells: Vec<_> = cells
        .iter()
        .map(|(ordinal, ring)| {
            json!({
                "loop_count_offset": 336, "region_ordinal": ordinal,
                "loops": [stored(*ordinal, false, ring)],
            })
        })
        .collect();
    json::from_value(json!({
        "scope_reference_ordinal": 0, "record_index": 100, "byte_offset": 10,
        "class_tag": "301", "asset_id": "01234567-89ab-cdef-0123-456789abcdef",
        "asset_id_offset": 20, "entity_id": "0_42", "entity_suffix": 42,
        "entity_reference_offset": 100, "paired_class_tag": "259", "paired_byte_offset": 200,
        "region_selection": {
            "record_index": 103, "byte_offset": 300, "class_tag": "302",
            "region_count_offset": 336, "regions": loops, "atomic_regions": cells,
            "companion_class_tag": "260", "companion_byte_offset": 700,
        }
    }))
    .unwrap()
}

/// Runs `run` on an Extrude with the region selection `regions` over the Sketch
/// of [`curves`], and returns its result with the profile that the Extrude has
/// then.
fn with_extrude<T>(
    regions: &[&[&[Member]]],
    run: impl FnOnce(&mut Extrusion<'_>, &ExtrudeBindInputs<'_>) -> T,
) -> (ProfileRef, bool, T) {
    with_extrude_over(curves(), operand(regions), run)
}

/// [`with_extrude`] over the Sketch of `curves`.
fn with_extrude_over<T>(
    curves: Vec<(u32, SketchCurveGeometry)>,
    operand: DesignSketchProfileOperand,
    run: impl FnOnce(&mut Extrusion<'_>, &ExtrudeBindInputs<'_>) -> T,
) -> (ProfileRef, bool, T) {
    let placements = [sketch_placement()];
    let id = crate::record_ids::neutral_spatial_sketch_id(&placements[0]);
    let entities: Vec<_> = curves
        .iter()
        .map(|(primary, geometry)| {
            SpatialSketchEntity::new(
                neutral_spatial_sketch_curve_id(&id, u64::from(*primary), 0),
                id.clone(),
                placed(geometry),
            )
        })
        .collect();
    let identities: Vec<_> = curves
        .into_iter()
        .map(|(primary, geometry)| identity(primary, geometry))
        .collect();
    let spatial_sketches = [SpatialSketch {
        id,
        name: None,
        visible: None,
        profiles: Vec::new(),
        native_ref: None,
    }];
    let scope = DesignParameterScope::try_empty(
        "f3d:Design/BulkStream.dat:scope#10",
        DesignScopePayload::Extrude(Some(DesignExtrudeScope {
            extrude_profile: Some(operand),
            ..DesignExtrudeScope::default()
        })),
        10,
    )
    .unwrap();
    let sketch = crate::record_ids::neutral_sketch_id(&placements[0]);
    let mut extrusion = crate::test_support::extrusion::new_body(
        &scope,
        ProfileRef::Planar(PlanarProfileRef::Sketch(sketch)),
    );
    let work = ProfileGeometryWork::new();
    let result = crate::test_support::with_decode_context(|ctx| {
        run(
            &mut extrusion,
            &ExtrudeBindInputs {
                groups: &[],
                members: &[],
                sketches: &[],
                curve_resolution: &SketchCurveSelectionResolution {
                    groups: &[],
                    operands: &[],
                    profile_curves: &[],
                    placements: &placements,
                    curve_identities: &identities,
                    sketches: &[],
                    sketch_entities: &[],
                    spatial_sketches: &spatial_sketches,
                    spatial_sketch_entities: &entities,
                },
                resolution: ExtrudeProfileResolution {
                    entities: &[],
                    spatial_sketches: &spatial_sketches,
                    spatial_entities: &entities,
                    histories: &[],
                    scope_histories: &std::collections::HashMap::new(),
                    linear_tolerance: TOLERANCE,
                    angular_tolerance: 1.0e-9,
                    profile_work: &work,
                    ctx,
                },
            },
        )
    });
    (extrusion.profile, extrusion.inferred, result)
}

fn bound(regions: &[&[&[Member]]]) -> (ProfileRef, bool, Vec<LossNote>) {
    with_extrude(regions, |extrusion, inputs| {
        bind_extrude_profile_selections(std::slice::from_mut(extrusion), inputs).unwrap()
    })
}

fn names_in_plane_curves(ring: &[Member]) -> bool {
    let (.., held) = with_extrude(&[&[ring]], |extrusion, inputs| {
        let operand = extrusion.scope.extrude_profile().unwrap();
        let stream = native_stream(&extrusion.scope.id).unwrap();
        let sketch =
            crate::record_ids::neutral_spatial_sketch_id(&inputs.curve_resolution.placements[0]);
        InPlaneSketch::read(
            stream,
            operand,
            &sketch,
            CurveSource::of_extrudes(inputs),
            None,
        )
        .unwrap()
        .unwrap()
        .holds_every_member(stream, operand)
    });
    held
}

/// Asserts that `profile` states exactly the curves `expected`, each whole or
/// with the ends of its piece.
#[track_caller]
fn assert_pieces(profile: &ProfileRef, expected: &[(u32, Option<[f64; 2]>)]) {
    let ProfileRef::SpatialSketchPieces { sketch, pieces } = profile else {
        panic!("pieces of curves: {profile:?}")
    };
    assert_eq!(pieces.len(), expected.len(), "{pieces:?}");
    for (primary, interval) in expected {
        let entity = neutral_spatial_sketch_curve_id(sketch, u64::from(*primary), 0);
        let piece = pieces
            .iter()
            .find(|piece| piece.entity == entity)
            .unwrap_or_else(|| panic!("no piece of curve {primary}: {pieces:?}"));
        match (piece.interval, interval) {
            (None, None) => {}
            (Some(found), Some(wanted)) => {
                for (found, wanted) in found.iter().zip(wanted) {
                    assert!(
                        (found.get() - wanted).abs() <= EPS_PARAMETER,
                        "curve {primary}: {found:?} against {wanted}"
                    );
                }
            }
            (found, wanted) => panic!("curve {primary}: {found:?} against {wanted:?}"),
        }
    }
}

#[test]
fn a_ring_of_pieces_states_the_pieces_around_its_region() {
    let (profile, inferred, losses) = bound(&[&[&LEFT_CELL]]);
    assert_pieces(
        &profile,
        &[
            (BOTTOM, Some([0.0, 4.0])),
            (POST, Some([2.0, 8.0])),
            (TOP, Some([6.0, 10.0])),
            (LEFT, None),
        ],
    );
    assert!(inferred, "the reading ignores the curve off the plane");
    let codes: Vec<_> = losses.iter().map(|loss| loss.code.clone()).collect();
    assert_eq!(
        codes,
        [F3dLossCode::FeatureSpatialProfileTransitionAssumed.kind()]
    );
}

#[test]
fn regions_in_another_plane_than_the_sketch_plane_are_read_in_it() {
    let disc: [Member; 1] = [(DISC, true, [1, 1])];
    let (half, root) = (0.5, 0.75_f64.sqrt());
    for (origin, u, v) in [
        // Parallel to the Sketch plane, square to it on either side, and leaning.
        ([0.0, 0.0, 4.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ([-25.0, 1.0, 2.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ([-25.0, 1.0, 2.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
        (
            [3.0, -8.0, 2.0],
            [0.6, 0.8, 0.0],
            [-0.8 * half, 0.6 * half, root],
        ),
        (
            [3.0, -8.0, 2.0],
            [-0.8 * half, 0.6 * half, root],
            [0.6, 0.8, 0.0],
        ),
    ] {
        let turned = || turned_curves(origin, u, v);
        let bind = |regions: &[&[&[Member]]]| {
            with_extrude_over(turned(), operand(regions), |extrusion, inputs| {
                bind_extrude_profile_selections(std::slice::from_mut(extrusion), inputs).unwrap()
            })
        };
        let (profile, inferred, losses) = bind(&[&[&LEFT_CELL]]);
        assert_pieces(
            &profile,
            &[
                (BOTTOM, Some([0.0, 4.0])),
                (POST, Some([2.0, 8.0])),
                (TOP, Some([6.0, 10.0])),
                (LEFT, None),
            ],
        );
        assert!(inferred);
        // Seen from the other side of the plane the rings run against their regions as well.
        let assumed = F3dLossCode::FeatureSpatialProfileTransitionAssumed.kind();
        let unresolved = F3dLossCode::FeatureProfileRegionUnresolved.kind();
        assert!(losses.iter().any(|loss| loss.code == assumed), "{losses:?}");
        assert!(
            losses.iter().all(|loss| loss.code != unresolved),
            "{losses:?}"
        );
        let (profile, _, _) = bind(&[&[&LEFT_CELL], &[&RIGHT_CELL, &disc]]);
        assert_pieces(
            &profile,
            &[
                (BOTTOM, None),
                (RIGHT, None),
                (TOP, None),
                (LEFT, None),
                (DISC, None),
            ],
        );
        // Curves that share no plane name no region of one.
        let mut ring = LEFT_CELL;
        ring[1] = (RAISED, false, [1, 1]);
        let (profile, _, _) = bind(&[&[&ring]]);
        assert!(matches!(profile, ProfileRef::SpatialSketchSelection { .. }));
    }
}

/// The profile of a Sweep with the selection `operand` over the Sketch of `curves`.
fn swept(
    curves: Vec<(u32, SketchCurveGeometry)>,
    operand: DesignSketchProfileOperand,
) -> Option<ProfileRef> {
    let (.., read) = with_extrude_over(curves, operand, |extrusion, inputs| {
        let (held, curves) = (inputs.resolution, inputs.curve_resolution);
        of_operand(
            native_stream(&extrusion.scope.id).unwrap(),
            "Feature sweep",
            extrusion.scope.extrude_profile().unwrap(),
            &SketchProfileResolution {
                profile_curves: &[],
                entities: &[],
                entity_selection_operands: &[],
                placements: curves.placements,
                curve_identities: curves.curve_identities,
                sketches: &[],
                sketch_entities: &[],
                spatial_sketches: curves.spatial_sketches,
                spatial_sketch_entities: curves.spatial_sketch_entities,
                histories: &[],
                scope_histories: held.scope_histories,
                linear_tolerance: held.linear_tolerance,
                angular_tolerance: held.angular_tolerance,
            },
            held.scoped(&[]),
        )
        .unwrap()
    });
    read.map(|(profile, _)| profile)
}

#[test]
fn a_sweep_reads_its_regions_from_the_side_its_rings_run_about() {
    let half = (0.5, 0.75_f64.sqrt());
    for (origin, u, v) in [
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ([-25.0, 1.0, 2.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ([-25.0, 1.0, 2.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
        (
            [3.0, -8.0, 2.0],
            [-0.8 * half.0, 0.6 * half.0, half.1],
            [0.6, 0.8, 0.0],
        ),
    ] {
        let curves = || turned_curves(origin, u, v);
        let profile = swept(curves(), operand(&[&[&LEFT_CELL]])).unwrap();
        assert_pieces(
            &profile,
            &[
                (BOTTOM, Some([0.0, 4.0])),
                (POST, Some([2.0, 8.0])),
                (TOP, Some([6.0, 10.0])),
                (LEFT, None),
            ],
        );
        // Two halves of one area are the area.
        let disc: [Member; 1] = [(DISC, true, [1, 1])];
        let profile = swept(curves(), operand(&[&[&LEFT_CELL], &[&RIGHT_CELL, &disc]])).unwrap();
        assert_pieces(
            &profile,
            &[
                (BOTTOM, None),
                (RIGHT, None),
                (TOP, None),
                (LEFT, None),
                (DISC, None),
            ],
        );
        let mut off = LEFT_CELL;
        off[1] = (RAISED, false, [1, 1]);
        assert!(swept(curves(), operand(&[&[&off]])).is_none());
    }
}

/// A box with one side drawn twice, a circle in it, and a line across both through the middle.
/// The circle runs counterclockwise about the plane for `up` = 1, clockwise for -1.
fn hub(up: f64) -> Vec<(u32, SketchCurveGeometry)> {
    vec![
        (BOTTOM, line([0.0, 0.0, 0.0], [9.0, 0.0, 0.0])),
        (RIGHT, line([9.0, 0.0, 0.0], [9.0, 8.0, 0.0])),
        (INNER, line([9.0, 8.0, 0.0], [9.0, 0.0, 0.0])),
        (TOP, line([9.0, 8.0, 0.0], [0.0, 8.0, 0.0])),
        (LEFT, line([0.0, 8.0, 0.0], [0.0, 0.0, 0.0])),
        (POST, line([5.0, 0.0, 0.0], [5.0, 8.0, 0.0])),
        (RAISED, line([1.0, 1.0, 0.0], [2.0, 2.0, 3.0])),
        (DISC, arc([5.0, 4.0], 2.0, up, [0.0, TAU])),
    ]
}

#[test]
fn a_disc_that_a_line_halves_is_the_disc() {
    for up in [1.0, -1.0] {
        let back = up < 0.0;
        let halves = || {
            operand_of_cells(
                &[&[&[(DISC, back, [1, 1])]]],
                &[
                    (0, &[(POST, false, [2, 3]), (DISC, back, [2, 2])]),
                    (0, &[(DISC, back, [1, 2]), (POST, true, [2, 3])]),
                ],
            )
        };
        for (origin, u, v) in [
            ([-25.0, 1.0, 2.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            ([-25.0, 1.0, 2.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
        ] {
            let curves = || turned(hub(up), origin, u, v);
            let profile = swept(curves(), halves());
            assert_pieces(&profile.unwrap(), &[(DISC, None)]);
            // One half is the one on the side of the line that its ring runs around.
            let half: [Member; 2] = [(POST, false, [2, 3]), (DISC, back, [2, 2])];
            let expected = [
                (POST, Some([2.0, 6.0])),
                (DISC, Some([FRAC_PI_2, 1.5 * PI])),
            ];
            let profile = swept(curves(), operand(&[&[&half]]));
            assert_pieces(&profile.unwrap(), &expected);
            let (profile, ..) =
                with_extrude_over(curves(), operand(&[&[&half]]), |extrusion, inputs| {
                    bind_extrude_profile_selections(std::slice::from_mut(extrusion), inputs)
                        .unwrap()
                });
            assert_pieces(&profile, &expected);
        }
    }
}

#[test]
fn circles_that_touch_divide_one_another() {
    let beside_ball = [
        (INNER, true, [2, 2]),
        (ACROSS, false, [2, 3]),
        (OUTER, false, [2, 2]),
        (BALL, true, [1, 2]),
    ];
    let (profile, _, _) = bound(&[&[&beside_ball]]);
    assert_pieces(
        &profile,
        &[
            (INNER, Some([(5.0_f64 / 17.0).acos(), FRAC_PI_2])),
            (
                ACROSS,
                Some([264.0_f64.sqrt() - 10.0, 504.0_f64.sqrt() - 10.0]),
            ),
            (OUTER, Some([(5.0_f64 / 23.0).acos(), FRAC_PI_2])),
            (BALL, Some([1.5 * PI, 2.5 * PI])),
        ],
    );
}

#[test]
fn a_curve_between_two_selected_regions_bounds_nothing() {
    let disc: [Member; 1] = [(DISC, true, [1, 1])];
    let (profile, _, _) = bound(&[&[&LEFT_CELL], &[&RIGHT_CELL, &disc]]);
    assert_pieces(
        &profile,
        &[
            (BOTTOM, None),
            (RIGHT, None),
            (TOP, None),
            (LEFT, None),
            (DISC, None),
        ],
    );
}

#[test]
fn a_ring_that_names_a_curve_off_the_plane_leaves_the_pick_native() {
    let mut ring = LEFT_CELL;
    ring[1] = (RAISED, false, [1, 1]);
    assert!(names_in_plane_curves(&LEFT_CELL));
    assert!(!names_in_plane_curves(&ring));
    let (profile, inferred, losses) = bound(&[&[&ring]]);
    assert!(matches!(profile, ProfileRef::SpatialSketchSelection { .. }));
    assert!(!inferred, "the pick stays native");
    let codes: Vec<_> = losses.iter().map(|loss| loss.code.clone()).collect();
    assert_eq!(codes, [F3dLossCode::FeatureProfileRegionUnresolved.kind()]);
}

#[test]
fn a_piece_of_an_arc_takes_the_stored_angles_of_the_arc() {
    let (right, top, left) = (
        Point2::new(2.0, 0.0),
        Point2::new(0.0, 2.0),
        Point2::new(-2.0, 0.0),
    );
    for (up, stored, ends, expected) in [
        (1.0, [0.0, TAU], [right, top], [0.0, FRAC_PI_2]),
        (1.0, [0.0, TAU], [left, right], [PI, TAU]),
        (1.0, [FRAC_PI_2, TAU], [top, left], [FRAC_PI_2, PI]),
        // About a normal against the Sketch normal the angles run clockwise.
        (-1.0, [0.0, TAU], [right, top], [1.5 * PI, TAU]),
    ] {
        let curve = arc([0.0, 0.0], 2.0, up, stored);
        let found = interval(&curve, ends).unwrap();
        for (found, wanted) in found.iter().zip(expected) {
            assert!(
                (found.get() - wanted).abs() <= EPS_PARAMETER,
                "{found:?} against {wanted}"
            );
        }
    }
}
