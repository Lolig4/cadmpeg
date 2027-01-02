// SPDX-License-Identifier: Apache-2.0
//! Read the regions that an Extrude selects among the in-plane curves of a
//! spatial Sketch.
//!
//! One curve or point off the Sketch plane makes the Sketch spatial. The other
//! curves still divide the plane, and the stored rings name pieces of them as
//! they do on a planar Sketch. The readings of a planar Sketch take the
//! regions, and the curves around the regions state the profile, each with the
//! piece that bounds them. Rings whose curves lie in another plane are read the
//! same way, with the Sketch turned into that plane.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::TAU;

use super::{
    bind_one_extrude_profile_selection_indexed, planar_selection_regions,
    sketch_profile_member_entity, ExtrudeBindInputs, ExtrudeProfileResolution,
    ScopedExtrudeProfileResolution, SketchCurveSelectionResolution, SketchProfileResolution,
};
use crate::design::extrusions::Extrusion;
use crate::design::face_resolve::{placement_vector, sketch_curve_is_spatial};
use crate::design::profiles::{PlanarProfileRef, ProfileRef, SketchProfileRegion};
use crate::design::sketch_curves::{CurveName, SketchCurveIndex};
use crate::design::sketch_project::{circle_runs_clockwise, close_profiles, planar_curve};
use crate::design::sketches::{
    Sketch, SketchEntity, SketchFrame, SpatialSketchEntity, SpatialSketchGeometry,
};
use crate::loss::F3dLossCode;
use cadmpeg_core::decode::DecodeContext;
use cadmpeg_core::CodecError;
use cadmpeg_f3d_native::ids::native_stream;
use cadmpeg_f3d_native::records::feature::swept_selection::DesignSpatialProfilePiece;
use cadmpeg_f3d_native::records::sketch_geometry::{SketchCurveGeometry, SketchCurveIdentity};
use cadmpeg_f3d_native::records::sketch_placement::DesignSketchPlacement;
use cadmpeg_f3d_native::records::topology::sketch_profile::{
    DesignSketchProfileOperand, DesignSketchProfileRegionMember, DesignSketchProfileRegionSelection,
};
use cadmpeg_ir::design::ids::{SketchEntityId, SpatialSketchEntityId, SpatialSketchId};
use cadmpeg_ir::design::regions::chains::loops;
use cadmpeg_ir::design::regions::{Arrangement, EPS_CUT_MM};
use cadmpeg_ir::design::selection::{
    Anchor, BoundaryUse, OrderedSelection, PickTarget, Picked, SketchRegion,
};
use cadmpeg_ir::math::{Point2, Point3, Vector3};
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::scalar::FiniteReal;
use cadmpeg_ir::units::{FinitePoint3, UnitVector3};

/// Angle in radians below a whole turn at which a point lies at the start of an
/// arc.
const EPS_ARC_START: f64 = 1.0e-9;
/// Part of a unit vector below which it does not lean to that side.
const EPS_AXIS: f64 = 1.0e-9;
const ORIGIN: Point3 = Point3 {
    x: 0.0,
    y: 0.0,
    z: 0.0,
};
/// Cut tolerances within which the ends of two pieces are one joint.
const CUTS_PER_JOINT: f64 = 4.0;

/// The curves of a spatial Sketch in one plane, as the planar Sketch that they
/// would be alone.
struct InPlaneSketch<'a> {
    /// The curves of the Sketch, turned into the plane where it is not the
    /// Sketch plane.
    identities: Cow<'a, [SketchCurveIdentity]>,
    sketch: Sketch,
    entities: Vec<SketchEntity>,
    /// Each in-plane curve by its place in `identities`.
    curves: HashMap<SketchEntityId, (usize, SpatialSketchEntityId)>,
}

/// The side from which a plane that only the curves state is seen. They do not
/// state which one the stored rings run counterclockwise about.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    /// The side toward which the last axis that the normal leans to grows.
    Leading,
    Opposite,
}

/// The planes in which the curves of one spatial Sketch are read, with what each
/// of them holds. The Sketch plane has no [`CurvePlane`].
type ReadPlanes<'a> = Vec<(Option<CurvePlane>, Option<InPlaneSketch<'a>>)>;

/// The records that the curves of a spatial Sketch are read from.
#[derive(Clone, Copy)]
struct CurveSource<'a> {
    placements: &'a [DesignSketchPlacement],
    identities: &'a [SketchCurveIdentity],
    spatial_entities: &'a [SpatialSketchEntity],
    tolerance: f64,
    ctx: &'a DecodeContext<'a>,
}

impl<'a> CurveSource<'a> {
    fn of_extrudes(inputs: &ExtrudeBindInputs<'a>) -> Self {
        Self {
            placements: inputs.curve_resolution.placements,
            identities: inputs.curve_resolution.curve_identities,
            spatial_entities: inputs.resolution.spatial_entities,
            tolerance: inputs.resolution.linear_tolerance,
            ctx: inputs.resolution.ctx,
        }
    }
}

/// One boundary curve of the selected regions. `ends` is `None` where the curve
/// closes on itself.
struct Bound {
    entity: SketchEntityId,
    whole: bool,
    ends: Option<[Point2; 2]>,
}

/// States the profile of each Extrude that is still a native pick within a
/// spatial Sketch, where the stored rings name in-plane curves alone and the
/// readings of a planar Sketch take their regions.
pub(super) fn bind(
    extrusions: &mut [Extrusion<'_>],
    inputs: &ExtrudeBindInputs<'_>,
    losses: &mut Vec<LossNote>,
) -> Result<(), CodecError> {
    let source = CurveSource::of_extrudes(inputs);
    let mut held = HashMap::<SpatialSketchId, ReadPlanes<'_>>::new();
    for extrusion in extrusions {
        let ProfileRef::SpatialSketchSelection { sketch, .. } = &extrusion.profile else {
            continue;
        };
        let scope = extrusion.scope;
        let Some((operand, stream)) = scope.extrude_profile().zip(native_stream(&scope.id)) else {
            continue;
        };
        if operand.text_record_index.is_some() {
            continue;
        }
        let id = sketch.clone();
        let planes = held.entry(id.clone()).or_default();
        for side in [Side::Leading, Side::Opposite] {
            let held = InPlaneSketch::holding(stream, operand, &id, source, (&mut *planes, side))?;
            let Some(in_plane) = held else {
                break;
            };
            in_plane.state(&id, extrusion, inputs, losses)?;
            if !matches!(extrusion.profile, ProfileRef::SpatialSketchSelection { .. }) {
                break;
            }
        }
    }
    Ok(())
}

impl<'a> InPlaneSketch<'a> {
    /// The reading of the Sketch in the plane that holds every curve the operand
    /// names: the Sketch plane, or the plane that these curves state, seen from
    /// `side`.
    fn holding<'h>(
        stream: &str,
        operand: &DesignSketchProfileOperand,
        spatial: &SpatialSketchId,
        source: CurveSource<'a>,
        (planes, side): (&'h mut ReadPlanes<'a>, Side),
    ) -> Result<Option<&'h Self>, CodecError> {
        let tolerance = source.tolerance;
        let stated = CurvePlane::of(stream, operand, source.identities, tolerance)
            .map(|plane| plane.seen_from(side));
        for plane in [None, stated] {
            let known = planes.iter().position(|(read, _)| match (read, &plane) {
                (None, None) => true,
                (Some(read), Some(plane)) => read.same(plane, tolerance),
                _ => false,
            });
            let at = match known {
                Some(at) => at,
                None => {
                    let read = Self::read(stream, operand, spatial, source, plane.as_ref())?;
                    planes.push((plane, read));
                    planes.len() - 1
                }
            };
            let holds = planes.get(at).is_some_and(|(_, read)| {
                read.as_ref()
                    .is_some_and(|read| read.holds_every_member(stream, operand))
            });
            if holds {
                return Ok(planes.get(at).and_then(|(_, read)| read.as_ref()));
            }
        }
        Ok(None)
    }

    /// The curves in `plane`, or in the Sketch plane for `None`.
    fn read(
        stream: &str,
        operand: &DesignSketchProfileOperand,
        spatial: &SpatialSketchId,
        source: CurveSource<'a>,
        plane: Option<&CurvePlane>,
    ) -> Result<Option<Self>, CodecError> {
        let (tolerance, stored) = (source.tolerance, source.identities);
        let Some(placement) =
            DesignSketchPlacement::sole_of_sketch(source.placements, stream, &operand.entity_id)
                .filter(|placement| {
                    crate::record_ids::neutral_spatial_sketch_id(placement) == *spatial
                })
        else {
            return Ok(None);
        };
        let Some(owner) = placement.owner_key() else {
            return Ok(None);
        };
        let identities = match plane {
            None => Cow::Borrowed(stored),
            Some(plane) => {
                let own = stored.iter().filter(|curve| {
                    native_stream(&curve.id).zip(curve.owner_reference) == Some(owner)
                });
                let Some(turned) = own
                    .map(|curve| plane.turn(curve, tolerance))
                    .collect::<Option<Vec<_>>>()
                else {
                    return Ok(None);
                };
                Cow::Owned(turned)
            }
        };
        let id = crate::record_ids::neutral_sketch_id(placement);
        let index = SketchCurveIndex::new(stored);
        let mut entities = Vec::new();
        let mut curves = HashMap::new();
        let mut frame = None;
        for (at, curve) in identities.iter().enumerate() {
            if native_stream(&curve.id).zip(curve.owner_reference) != Some(owner) {
                continue;
            }
            let Some(geometry) = planar_curve(curve, tolerance)? else {
                continue;
            };
            let placed = index.spatial_entity_id(spatial, curve);
            let Some(entity) = source
                .spatial_entities
                .iter()
                .find(|entity| *entity.id() == placed)
            else {
                continue;
            };
            frame = frame.or_else(|| match plane {
                None => frame_of(placement, curve, entity),
                Some(plane) => {
                    let stored = stored.iter().find(|stored| stored.id == curve.id)?;
                    plane.frame(placement, &frame_of(placement, stored, entity)?)
                }
            });
            let entity = index.entity_id(&id, curve);
            entities.push(
                SketchEntity::new(entity.clone(), id.clone(), geometry)
                    .with_construction(curve.construction == Some(true))
                    .with_native_ref(Some(curve.id.clone())),
            );
            curves.insert(entity, (at, placed));
        }
        let Some(frame) = frame else {
            return Ok(None);
        };
        entities.sort_by(|a, b| a.id().cmp(b.id()));
        let mut sketch = Sketch {
            id,
            name: None,
            visible: None,
            frame,
            origin: None,
            profiles: Vec::new(),
            native_ref: Some(placement.id.clone()),
        };
        close_profiles(
            source.ctx,
            std::slice::from_mut(&mut sketch),
            &entities,
            tolerance,
        )?;
        Ok(Some(Self {
            identities,
            sketch,
            entities,
            curves,
        }))
    }

    /// Whether the operand stores rings and each of their members names an
    /// in-plane curve.
    fn holds_every_member(&self, stream: &str, operand: &DesignSketchProfileOperand) -> bool {
        let Some(selection) = operand.planar_region_selection() else {
            return false;
        };
        let Ok(owner) = u32::try_from(operand.entity_id.suffix()) else {
            return false;
        };
        named_members(selection).all(|member| {
            sketch_profile_member_entity(
                stream,
                owner,
                member,
                &self.sketch,
                &self.identities,
                &self.entities,
            )
            .is_some()
        })
    }

    /// States the direction in which the rings of `operand` run each circle as it
    /// lies in the plane. A ring states it against the direction that the circle
    /// is stored with, and a circle in the plane runs counterclockwise.
    fn direct(&self, stream: &str, operand: &mut DesignSketchProfileOperand) {
        let Ok(owner) = u32::try_from(operand.entity_id.suffix()) else {
            return;
        };
        let Some(selection) = operand.region_selection.as_mut() else {
            return;
        };
        let atomic = selection.atomic_regions.iter_mut();
        let rings = selection
            .regions
            .iter_mut()
            .chain(atomic.flat_map(|region| &mut region.loops));
        for member in rings.flat_map(|ring| &mut ring.members) {
            let curve = CurveName::of_member(stream, owner, member).sole_of(&self.identities);
            if curve.is_some_and(circle_runs_clockwise) {
                member.incidence_flag = !member.incidence_flag;
            }
        }
    }

    fn state(
        &self,
        spatial: &SpatialSketchId,
        extrusion: &mut Extrusion<'_>,
        inputs: &ExtrudeBindInputs<'_>,
        losses: &mut Vec<LossNote>,
    ) -> Result<(), CodecError> {
        let work = inputs.resolution.profile_work.with_isolated_flags();
        let sketches = std::slice::from_ref(&self.sketch);
        let selections = inputs.curve_resolution;
        let resolution = inputs.resolution;
        let mut scope = extrusion.scope.clone();
        if let Some((operand, stream)) = scope
            .extrude_profile_mut()
            .zip(native_stream(&extrusion.scope.id))
        {
            self.direct(stream, operand);
        }
        let mut planar = extrusion.clone();
        planar.scope = &scope;
        planar.profile = ProfileRef::Planar(PlanarProfileRef::Sketch(self.sketch.id.clone()));
        let mut notes = Vec::new();
        bind_one_extrude_profile_selection_indexed(
            &mut planar,
            &ExtrudeBindInputs {
                groups: inputs.groups,
                members: inputs.members,
                sketches,
                curve_resolution: &SketchCurveSelectionResolution {
                    groups: selections.groups,
                    operands: selections.operands,
                    profile_curves: selections.profile_curves,
                    placements: selections.placements,
                    curve_identities: &self.identities,
                    sketches,
                    sketch_entities: &self.entities,
                    spatial_sketches: &[],
                    spatial_sketch_entities: &[],
                },
                resolution: ExtrudeProfileResolution {
                    entities: &self.entities,
                    spatial_sketches: &[],
                    spatial_entities: &[],
                    histories: resolution.histories,
                    scope_histories: resolution.scope_histories,
                    linear_tolerance: resolution.linear_tolerance,
                    angular_tolerance: resolution.angular_tolerance,
                    profile_work: &work,
                    ctx: resolution.ctx,
                },
            },
            None,
            &mut notes,
        )?;
        let ProfileRef::Planar(PlanarProfileRef::SketchRegions { sketch, regions }) =
            &planar.profile
        else {
            return Ok(());
        };
        let unresolved = F3dLossCode::FeatureProfileRegionUnresolved.kind();
        if *sketch != self.sketch.id || notes.iter().any(|note| note.code == unresolved) {
            return Ok(());
        }
        let Some(profile) = self.profile(spatial, regions.as_slice(), resolution.linear_tolerance)
        else {
            return Ok(());
        };
        let feature = &extrusion.feature;
        let kept = format!("Feature {feature} keeps its profile as ");
        losses.retain(|loss| loss.code != unresolved || !loss.message.starts_with(&kept));
        losses.extend(notes);
        losses.push(assumed(&format!("Feature {feature}")));
        resolution.profile_work.count_notes_of(&work);
        extrusion.profile = profile;
        extrusion.inferred = true;
        extrusion.properties = planar.properties;
        Ok(())
    }

    /// The profile of `regions`, as the pieces of curves around them.
    fn profile(
        &self,
        spatial: &SpatialSketchId,
        regions: &[SketchProfileRegion],
        tolerance: f64,
    ) -> Option<ProfileRef> {
        let pieces = [EPS_CUT_MM, tolerance]
            .into_iter()
            .find_map(|tolerance| self.outline(regions, tolerance))?;
        ProfileRef::spatial_sketch_pieces(spatial.clone(), pieces).ok()
    }

    /// The curves around the union of `regions`, loop by loop. A curve between
    /// two selected faces bounds nothing.
    fn outline(
        &self,
        regions: &[SketchProfileRegion],
        tolerance: f64,
    ) -> Option<Vec<DesignSpatialProfilePiece>> {
        let arrangement = Arrangement::within(&self.entities, &self.sketch.id, tolerance).ok()?;
        let picks = regions
            .iter()
            .map(|region| {
                Some(Picked::new(PickTarget::SketchRegion {
                    sketch: self.sketch.id.clone(),
                    region: self.region(&arrangement, region)?,
                }))
            })
            .collect::<Option<Vec<_>>>()?;
        let profile = OrderedSelection::named(Anchor::Input, picks).ok()?;
        let taken: BTreeSet<usize> = arrangement
            .taken(&profile)
            .ok()?
            .into_iter()
            .flatten()
            .collect();
        let faces = arrangement.faces().ok()?.faces();
        let mut edges = BTreeSet::<(&SketchEntityId, usize)>::new();
        for face in taken {
            let face = faces.get(face)?;
            for usage in face.outer.iter().chain(face.holes.iter().flatten()) {
                let index = usage.fragment.map_or(0, |fragment| fragment.index);
                let edge = (&usage.entity, usize::try_from(index).ok()?);
                if !edges.remove(&edge) {
                    edges.insert(edge);
                }
            }
        }
        let mut by_entity = BTreeMap::<&SketchEntityId, Vec<usize>>::new();
        for (entity, index) in edges {
            by_entity.entry(entity).or_default().push(index);
        }
        let mut bounds = Vec::new();
        for (entity, kept) in by_entity {
            let pieces = arrangement.piece_ends(entity).ok()?;
            if kept.len() == pieces.len() {
                let closes = self.closes(entity)?;
                let ends = [pieces.first()?[0], pieces.last()?[1]];
                bounds.push(Bound {
                    entity: entity.clone(),
                    whole: true,
                    ends: (!closes).then_some(ends),
                });
                continue;
            }
            for index in kept {
                bounds.push(Bound {
                    entity: entity.clone(),
                    whole: false,
                    ends: Some(*pieces.get(index)?),
                });
            }
        }
        self.pieces(&bounds, CUTS_PER_JOINT * tolerance.max(EPS_CUT_MM))
    }

    fn region(
        &self,
        arrangement: &Arrangement,
        region: &SketchProfileRegion,
    ) -> Option<SketchRegion> {
        match region {
            SketchProfileRegion::Loops { loops } => {
                let ring = |index: u32| {
                    let ring = self.sketch.profiles.get(usize::try_from(index).ok()?)?;
                    let uses = ring
                        .iter()
                        .map(|usage| BoundaryUse::whole(usage.entity.clone()));
                    Some(uses.collect::<Vec<_>>())
                };
                Some(SketchRegion {
                    outer: ring(loops.outer())?,
                    holes: loops
                        .holes()
                        .iter()
                        .map(|hole| ring(*hole))
                        .collect::<Option<_>>()?,
                    ..SketchRegion::new()
                })
            }
            SketchProfileRegion::Trimmed {
                outer_boundary,
                hole_boundaries,
            } => arrangement
                .region(outer_boundary.as_slice(), hole_boundaries)
                .ok(),
        }
    }

    fn closes(&self, entity: &SketchEntityId) -> Option<bool> {
        let entity = self.entities.iter().find(|held| held.id() == entity)?;
        Some(entity.geometry.curve()?.closes())
    }

    /// The pieces in the order of their loops. `None` where the open pieces do
    /// not close, or where more than two of them meet at one joint.
    fn pieces(&self, bounds: &[Bound], reach: f64) -> Option<Vec<DesignSpatialProfilePiece>> {
        let mut joints = Vec::<Point2>::new();
        let mut joint = |point: Point2| {
            let near = |held: &Point2| (held.u - point.u).hypot(held.v - point.v) <= reach;
            joints.iter().position(near).unwrap_or_else(|| {
                joints.push(point);
                joints.len() - 1
            })
        };
        let (open, closed): (Vec<_>, Vec<_>) =
            bounds.iter().partition(|bound| bound.ends.is_some());
        let ends: Vec<[usize; 2]> = open
            .iter()
            .filter_map(|bound| bound.ends)
            .map(|[start, end]| [joint(start), joint(end)])
            .collect();
        let found = loops(&ends);
        if !found.loose.is_empty() || !found.branched.is_empty() {
            return None;
        }
        let chained = found.closed.iter().flatten().map(|link| link.curve);
        chained
            .map(|at| open.get(at).copied())
            .chain(closed.into_iter().map(Some))
            .map(|bound| self.piece(bound?))
            .collect()
    }

    fn piece(&self, bound: &Bound) -> Option<DesignSpatialProfilePiece> {
        let (at, entity) = self.curves.get(&bound.entity)?;
        let curve = self.identities.get(*at)?;
        let interval = if bound.whole {
            None
        } else {
            Some(interval(curve.geometry.as_ref()?, bound.ends?)?)
        };
        Some(DesignSpatialProfilePiece {
            entity: entity.clone(),
            interval,
        })
    }
}

fn assumed(owner: &str) -> LossNote {
    F3dLossCode::FeatureSpatialProfileTransitionAssumed.note(format!(
        "{owner} selects regions between the curves of a spatial Sketch that lie in one plane; its stored selection names pieces of these curves, and no curve off the plane is read as a boundary (DR-780)."
    ))
}

/// The profile that one sketch-profile operand of `owner` selects among the
/// curves of a spatial Sketch that lie in one plane, with the loss that states
/// the assumption. `None` where the operand names no such regions.
pub(super) fn of_operand(
    stream: &str,
    owner: &str,
    operand: &DesignSketchProfileOperand,
    resolution: &SketchProfileResolution<'_>,
    scoped: ScopedExtrudeProfileResolution<'_>,
) -> Result<Option<(ProfileRef, LossNote)>, CodecError> {
    if operand.text_record_index.is_some() {
        return Ok(None);
    }
    let Some(placement) =
        DesignSketchPlacement::sole_of_sketch(resolution.placements, stream, &operand.entity_id)
    else {
        return Ok(None);
    };
    let spatial = crate::record_ids::neutral_spatial_sketch_id(placement);
    let source = CurveSource {
        placements: resolution.placements,
        identities: resolution.curve_identities,
        spatial_entities: resolution.spatial_sketch_entities,
        tolerance: resolution.linear_tolerance,
        ctx: scoped.ctx,
    };
    let mut planes = ReadPlanes::new();
    // The rings of a region run counterclockwise about the plane they were stored in. Seen from
    // its other side they run against their regions, and a reading without assumptions takes none.
    for side in [Side::Leading, Side::Opposite] {
        let held = InPlaneSketch::holding(stream, operand, &spatial, source, (&mut planes, side))?;
        let Some(in_plane) = held else {
            return Ok(None);
        };
        let mut directed = operand.clone();
        in_plane.direct(stream, &mut directed);
        let selected = planar_selection_regions(
            stream,
            &directed,
            &in_plane.sketch,
            &SketchProfileResolution {
                curve_identities: &in_plane.identities,
                sketches: std::slice::from_ref(&in_plane.sketch),
                sketch_entities: &in_plane.entities,
                spatial_sketches: &[],
                spatial_sketch_entities: &[],
                ..*resolution
            },
            ScopedExtrudeProfileResolution {
                entities: &in_plane.entities,
                spatial_entities: &[],
                ..scoped
            },
        )?;
        let Some(PlanarProfileRef::SketchRegions { sketch, regions }) = selected else {
            continue;
        };
        if sketch != in_plane.sketch.id {
            continue;
        }
        let profile = in_plane.profile(&spatial, regions.as_slice(), resolution.linear_tolerance);
        if let Some(profile) = profile {
            return Ok(Some((profile, assumed(owner))));
        }
    }
    Ok(None)
}

/// The members of every stored ring of `selection`.
fn named_members(
    selection: &DesignSketchProfileRegionSelection,
) -> impl Iterator<Item = &DesignSketchProfileRegionMember> {
    selection
        .regions
        .iter()
        .chain(
            selection
                .atomic_regions
                .iter()
                .flat_map(|region| &region.loops),
        )
        .flat_map(|ring| &ring.members)
}

/// A plane other than the Sketch plane that holds every curve of a selection, in
/// the coordinates of the Sketch. `u`, `v` and `normal` are right-handed unit
/// vectors, and `origin` is the point nearest to the Sketch origin.
#[derive(Debug)]
struct CurvePlane {
    origin: Point3,
    u: Vector3,
    v: Vector3,
    normal: Vector3,
}

impl CurvePlane {
    /// The plane of the curves that the operand names. `None` where they state no
    /// plane, where one of them leaves it, or where it is the Sketch plane.
    fn of(
        stream: &str,
        operand: &DesignSketchProfileOperand,
        identities: &[SketchCurveIdentity],
        tolerance: f64,
    ) -> Option<Self> {
        let owner = u32::try_from(operand.entity_id.suffix()).ok()?;
        let named = named_members(operand.planar_region_selection()?)
            .map(|member| CurveName::of_member(stream, owner, member).sole_of(identities))
            .collect::<Option<Vec<_>>>()?;
        let mut normal = None;
        let mut points = Vec::new();
        for curve in &named {
            match curve.geometry.as_ref()? {
                SketchCurveGeometry::Line { start, end, .. } => {
                    points.extend([start.get(), end.get()]);
                }
                SketchCurveGeometry::Arc {
                    center, normal: n, ..
                } => {
                    points.push(center.get());
                    normal = normal.or(Some(*n.as_raw()));
                }
                SketchCurveGeometry::Ellipse {
                    center,
                    major_direction,
                    minor_direction,
                    ..
                } => {
                    points.push(center.get());
                    normal = normal.or(Some(
                        major_direction.as_raw().cross(*minor_direction.as_raw()),
                    ));
                }
                SketchCurveGeometry::Nurbs { .. } | SketchCurveGeometry::Conic { .. } => {
                    return None
                }
            }
        }
        let first = *points.first()?;
        let normal = normal.or_else(|| widest_normal(&points, tolerance))?;
        let normal = *UnitVector3::normalized(normal)?.as_raw();
        // One of the two sides, the same for every selection in the plane.
        let leading = [normal.z, normal.y, normal.x]
            .into_iter()
            .find(|part| part.abs() > EPS_AXIS)?;
        let normal = normal.scale(leading.signum());
        let level = first.vector_from(ORIGIN).dot(normal);
        if normal.z >= 1.0 - EPS_AXIS && level.abs() <= tolerance {
            return None;
        }
        let across = if normal.z.abs() >= 1.0 - EPS_AXIS {
            Vector3::new(0.0, 1.0, 0.0)
        } else {
            Vector3::new(0.0, 0.0, 1.0)
        };
        let u = *UnitVector3::normalized(across.cross(normal))?.as_raw();
        let plane = Self {
            origin: ORIGIN.translated(normal, level),
            u,
            v: normal.cross(u),
            normal,
        };
        named
            .iter()
            .all(|curve| {
                plane
                    .turn(curve, tolerance)
                    .is_some_and(|turned| !sketch_curve_is_spatial(&turned, tolerance))
            })
            .then_some(plane)
    }

    fn seen_from(self, side: Side) -> Self {
        match side {
            Side::Leading => self,
            Side::Opposite => Self {
                u: self.v,
                v: self.u,
                normal: self.normal.scale(-1.0),
                ..self
            },
        }
    }

    fn same(&self, other: &Self, tolerance: f64) -> bool {
        self.normal.cross(other.normal).norm() <= EPS_AXIS
            && self.normal.dot(other.normal) > 0.0
            && self.origin.vector_from(other.origin).norm() <= tolerance
    }

    fn vector(&self, vector: Vector3) -> Vector3 {
        Vector3::new(
            vector.dot(self.u),
            vector.dot(self.v),
            vector.dot(self.normal),
        )
    }

    fn point(&self, point: Point3) -> Point3 {
        ORIGIN.translated(self.vector(point.vector_from(self.origin)), 1.0)
    }

    /// The curve in the coordinates of the plane. A spline that lies in the plane
    /// is not turned, and without it the regions of the plane are not known:
    /// `None`. Any other spline bounds nothing there and has no geometry.
    fn turn(&self, curve: &SketchCurveIdentity, tolerance: f64) -> Option<SketchCurveIdentity> {
        let point = |point: &FinitePoint3| FinitePoint3::new(self.point(point.get()));
        let unit = |vector: &UnitVector3| UnitVector3::normalized(self.vector(*vector.as_raw()));
        let geometry = match curve.geometry.as_ref() {
            None => None,
            Some(SketchCurveGeometry::Line {
                start,
                end,
                direction,
                normal,
            }) => Some(SketchCurveGeometry::Line {
                start: point(start)?,
                end: point(end)?,
                direction: unit(direction)?,
                normal: unit(normal)?,
            }),
            Some(SketchCurveGeometry::Arc {
                center,
                normal,
                reference_direction,
                radius,
                start_angle,
                end_angle,
            }) => Some(SketchCurveGeometry::Arc {
                center: point(center)?,
                normal: unit(normal)?,
                reference_direction: unit(reference_direction)?,
                radius: *radius,
                start_angle: *start_angle,
                end_angle: *end_angle,
            }),
            Some(SketchCurveGeometry::Ellipse {
                center,
                major_direction,
                minor_direction,
                major_radius,
                minor_radius,
                start_parameter,
                end_parameter,
            }) => Some(SketchCurveGeometry::Ellipse {
                center: point(center)?,
                major_direction: unit(major_direction)?,
                minor_direction: unit(minor_direction)?,
                major_radius: *major_radius,
                minor_radius: *minor_radius,
                start_parameter: *start_parameter,
                end_parameter: *end_parameter,
            }),
            Some(
                SketchCurveGeometry::Nurbs { geometry, .. }
                | SketchCurveGeometry::Conic { geometry, .. },
            ) => {
                let leaves = |pole: &Point3| self.point(*pole).z.abs() > tolerance;
                geometry.poles().points().any(leaves).then_some(None)?
            }
        };
        Some(SketchCurveIdentity {
            geometry,
            planar_z_noise: None,
            ..curve.clone()
        })
    }

    /// The plane in the coordinates of the design, from the frame of the Sketch
    /// plane there.
    fn frame(&self, placement: &DesignSketchPlacement, base: &SketchFrame) -> Option<SketchFrame> {
        let offset = placement_vector(placement, &self.origin.vector_from(ORIGIN));
        SketchFrame::new(
            base.place(Point2::new(0.0, 0.0)).translated(offset, 1.0),
            placement_vector(placement, &self.normal),
            placement_vector(placement, &self.u),
        )
    }
}

/// The normal of the widest angle that the points make with the two that are
/// farthest from the first. `None` where they lie on one line.
fn widest_normal(points: &[Point3], tolerance: f64) -> Option<Vector3> {
    let first = *points.first()?;
    let offsets = || points.iter().map(|point| point.vector_from(first));
    let longest = offsets().max_by(|a, b| a.norm().total_cmp(&b.norm()))?;
    let widest = offsets()
        .map(|offset| longest.cross(offset))
        .max_by(|a, b| a.norm().total_cmp(&b.norm()))?;
    (widest.norm() > tolerance * longest.norm()).then_some(widest)
}

/// The Sketch plane in the coordinates of the design, from the stored axes and
/// one curve that the spatial Sketch places.
fn frame_of(
    placement: &DesignSketchPlacement,
    curve: &SketchCurveIdentity,
    entity: &SpatialSketchEntity,
) -> Option<SketchFrame> {
    let (placed, stored) = match (&entity.geometry, curve.geometry.as_ref()?) {
        (
            SpatialSketchGeometry::Line { start: placed, .. },
            SketchCurveGeometry::Line { start: stored, .. },
        )
        | (
            SpatialSketchGeometry::Circle { center: placed, .. }
            | SpatialSketchGeometry::Arc { center: placed, .. },
            SketchCurveGeometry::Arc { center: stored, .. },
        ) => (placed.get(), stored.get()),
        _ => return None,
    };
    let offset = placement_vector(placement, &Vector3::new(stored.x, stored.y, stored.z));
    SketchFrame::new(
        placed.translated(offset, -1.0),
        placement_vector(placement, &Vector3::new(0.0, 0.0, 1.0)),
        placement_vector(placement, &Vector3::new(1.0, 0.0, 0.0)),
    )
}

/// The piece from `start` to `end`, in the parameter of the carrier that the
/// spatial Sketch states for `curve`: the distance from the start of a line, the
/// stored angle of an arc or a circle. The ends follow the planar curve, whose
/// arcs run counterclockwise about the Sketch normal.
fn interval(curve: &SketchCurveGeometry, [start, end]: [Point2; 2]) -> Option<[FiniteReal; 2]> {
    let [low, high] = match curve {
        SketchCurveGeometry::Line { start: origin, .. } => {
            let origin = origin.get();
            [start, end].map(|point| (point.u - origin.x).hypot(point.v - origin.y))
        }
        SketchCurveGeometry::Arc {
            center,
            normal,
            reference_direction,
            start_angle,
            ..
        } => {
            let center = center.get();
            let normal = *normal.as_raw();
            let axis = *reference_direction.as_raw();
            let across = normal.cross(axis);
            let angle = |point: Point2| {
                let offset = Vector3::new(point.u - center.x, point.v - center.y, 0.0);
                offset.dot(across).atan2(offset.dot(axis))
            };
            let [first, last] = if normal.z > 0.0 {
                [start, end]
            } else {
                [end, start]
            }
            .map(angle);
            let turn = (first - start_angle.get()).rem_euclid(TAU);
            let turn = if TAU - turn <= EPS_ARC_START {
                0.0
            } else {
                turn
            };
            let low = start_angle.get() + turn;
            [low, low + (last - first).rem_euclid(TAU)]
        }
        _ => return None,
    };
    (low < high).then_some(())?;
    Some([FiniteReal::new(low)?, FiniteReal::new(high)?])
}

#[cfg(test)]
mod tests;
