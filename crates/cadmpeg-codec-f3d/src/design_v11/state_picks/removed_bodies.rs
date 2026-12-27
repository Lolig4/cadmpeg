// SPDX-License-Identifier: Apache-2.0
//! The states after the `RemoveBody` items that store none (§5.4).
//!
//! A `RemoveBody` whose scope tail stores no state id changes no ASM history,
//! so the walk of the stored states leaves the state after it unstated. What
//! it changes is what its operation states: the state after it is the state
//! before it without the bodies that its body browser nodes name.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use cadmpeg_core::decode::{DecodeContext, ResourceLimits};
use cadmpeg_core::CodecError;
use cadmpeg_ir::design::container::Container;
use cadmpeg_ir::design::evaluation::{
    Evaluation, EvaluationStatus, StateBase, StateContent, StateDelta,
};
use cadmpeg_ir::design::feature::FeatureOperation;
use cadmpeg_ir::design::ids::{EvaluationId, FeatureId};
use cadmpeg_ir::design::ops::body::Retention;
use cadmpeg_ir::design::refs::{EntityRef, Evaluated, Member, Position, RecordRef};
use cadmpeg_ir::design::selection::Picks;
use cadmpeg_ir::document::{CadIr, Topology};
use cadmpeg_ir::ids::{BodyId, ProductDefinitionId};
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::schema::rewrite::typed::RewriteIdentities;
use cadmpeg_ir::topology::{LoopBoundary, ShellMember};

use super::tail_slots::TailBodies;
use super::{entity_matches_slot, integer_native_record, Inputs, ScopeMeta};
use crate::design_v11::records::Records;
use crate::design_v11::states;
use crate::history::brep_source::historical_brep_source;
use cadmpeg_f3d_native::ids::{history_prefix, native_stream};

/// Adds the evaluation of the state after each `RemoveBody` of `definition`
/// that has none, where the state before it is stated, each of its bodies is
/// one body of that state, and a later item has an evaluation: from the last
/// evaluation on, the state is the current state.
pub(crate) fn state(
    ctx: &DecodeContext<'_>,
    ir: &mut CadIr,
    records: &Records,
    definition: &ProductDefinitionId,
    inputs: &Inputs<'_>,
    head_consumed: &BTreeMap<(String, u64), BodyId>,
    losses: &mut Vec<LossNote>,
) {
    let deletes = |ir: &CadIr, id: &FeatureId| {
        ir.design.features.iter().any(|feature| {
            &feature.id == id
                && matches!(
                    feature.definition.operation,
                    FeatureOperation::DeleteBodies(_)
                )
        })
    };
    if ir
        .design
        .configurations
        .iter()
        .any(|row| &row.scope == definition)
    {
        return;
    }
    let evaluated = ir
        .design
        .evaluations
        .iter()
        .filter(|evaluation| &evaluation.scope == definition && evaluation.content.is_some())
        .filter_map(|evaluation| match &evaluation.of {
            Evaluated::State(Position::After(Member::Feature(feature))) => {
                Some((feature.clone(), evaluation.id.clone()))
            }
            _ => None,
        })
        .collect::<BTreeMap<_, _>>();
    let Some(meta) = ScopeMeta::collect(ir, definition) else {
        return;
    };
    let mut timelines = Vec::new();
    for container in &ir.design.containers {
        let Container::Ordered { members, .. } = container else {
            continue;
        };
        let features = members
            .iter()
            .map_while(|member| match member {
                Member::Feature(feature) if meta.owned_features.contains(feature) => {
                    Some(feature.clone())
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        let last = features
            .iter()
            .rposition(|feature| evaluated.contains_key(feature));
        let features = features.into_iter().take(last.unwrap_or(0));
        let features = features.collect::<Vec<_>>();
        if features
            .iter()
            .any(|feature| !evaluated.contains_key(feature) && deletes(ir, feature))
        {
            timelines.push(features);
        }
    }
    if timelines.is_empty() {
        return;
    }
    let prefix = history_prefix(definition.as_str());
    let tails = TailBodies::new(
        records,
        inputs.scope_histories,
        &prefix,
        inputs.body_tails,
        head_consumed,
    );
    let mut stated = BTreeSet::new();
    for features in timelines {
        let mut before: Option<EvaluationId> = None;
        for feature in features {
            if let Some(id) = evaluated.get(&feature) {
                before = Some(id.clone());
            } else if !meta.stateless.contains(&(feature.clone(), 0)) {
                before = before.and_then(|base| {
                    let evaluation = after(
                        ctx,
                        ir,
                        records,
                        (definition, &feature),
                        &tails,
                        &prefix,
                        base,
                    )?;
                    let id = evaluation.id.clone();
                    ir.design.evaluations.push(evaluation);
                    stated.insert(feature);
                    Some(id)
                });
            }
        }
    }
    states::restate_unread(losses, definition, &stated);
}

/// The evaluation of the state after `feature`, whose state before is that
/// of `base`.
fn after(
    ctx: &DecodeContext<'_>,
    ir: &CadIr,
    records: &Records,
    (definition, feature): (&ProductDefinitionId, &FeatureId),
    tails: &TailBodies<'_>,
    prefix: &str,
    base: EvaluationId,
) -> Option<Evaluation> {
    let row = ir.design.features.iter().find(|row| &row.id == feature)?;
    let FeatureOperation::DeleteBodies(delete) = &row.definition.operation else {
        return None;
    };
    if delete.retain != Some(Retention::DeleteSelected) {
        return None;
    }
    let Picks::Named(members) = &delete.bodies.picks else {
        return None;
    };
    let native = row.native_ref.as_ref()?.as_str();
    let scope = records
        .design_parameter_scopes
        .iter()
        .find(|scope| scope.id == native)?;
    let stream = native_stream(&scope.id)?;
    let state = ir
        .resolved_evaluation_state(&base, &ResourceLimits::default())
        .ok()?;
    let mut bodies = BTreeSet::new();
    for pick in members.as_slice() {
        let slot = tails
            .slots
            .get(&(stream, scope.record_index, integer_native_record(pick)?))?;
        let source = historical_brep_source(&slot.history);
        let mut named = state
            .records()
            .bodies
            .iter()
            .filter(|body| entity_matches_slot(body.id.as_str(), prefix, source, slot.slot));
        let body = named.next()?;
        if named.next().is_some() || !bodies.insert(body.id.clone()) {
            return None;
        }
    }
    if bodies.is_empty() {
        return None;
    }
    let removed = topology_of(ctx, state.records(), &bodies).ok()?;
    let gone = removed.iter().map(RecordRef::id).collect::<HashSet<_>>();
    let names = state
        .names()
        .keys()
        .filter(|entity| gone.contains(entity.id()))
        .map(|entity: &EntityRef| (entity.clone(), None))
        .collect();
    let listed = |body: &BodyId| {
        let definitions = &ir.model.product_definitions;
        definitions.iter().any(|row| row.bodies.contains(body))
    };
    let owners = bodies
        .iter()
        .filter(|body| state.owners().get(*body) != Some(definition) && !listed(body))
        .map(|body| (body.clone(), None))
        .collect();
    Some(Evaluation {
        id: states::evaluation_id(stream, u64::from(scope.record_index)).ok()?,
        scope: definition.clone(),
        configuration: None,
        of: Evaluated::State(Position::After(Member::Feature(feature.clone()))),
        status: EvaluationStatus::Current,
        content: Some(StateContent {
            base: StateBase::Evaluation(base),
            delta: StateDelta {
                removed,
                names,
                owners,
                ..StateDelta::default()
            },
        }),
        native_ref: None,
    })
}

/// The bodies, every topology record that only they hold, and the carriers
/// that no record left reaches. A state can share carriers between bodies.
fn topology_of(
    ctx: &DecodeContext<'_>,
    records: &Topology,
    bodies: &BTreeSet<BodyId>,
) -> Result<Vec<RecordRef>, CodecError> {
    let mut removed = bodies
        .iter()
        .cloned()
        .map(RecordRef::Body)
        .collect::<Vec<_>>();
    let mut regions = HashSet::new();
    for region in &records.regions {
        if bodies.contains(&region.body) {
            regions.insert(&region.id);
            removed.push(RecordRef::Region(region.id.clone()));
        }
    }
    let mut shells = HashSet::new();
    let mut edges = HashSet::new();
    let mut vertices = HashSet::new();
    for shell in &records.shells {
        if regions.contains(&shell.region) {
            shells.insert(&shell.id);
            removed.push(RecordRef::Shell(shell.id.clone()));
            for member in &shell.members {
                match member {
                    ShellMember::WireEdge { id } => {
                        edges.insert(id);
                    }
                    ShellMember::FreeVertex { id } => {
                        vertices.insert(id);
                    }
                    ShellMember::Subd { .. } => {}
                }
            }
        }
    }
    let mut faces = HashSet::new();
    for face in &records.faces {
        if shells.contains(&face.shell) {
            faces.insert(&face.id);
            removed.push(RecordRef::Face(face.id.clone()));
        }
    }
    let mut loops = HashSet::new();
    for row in &records.loops {
        if faces.contains(&row.face) {
            loops.insert(&row.id);
            removed.push(RecordRef::Loop(row.id.clone()));
            if let LoopBoundary::Vertex { vertex, .. } = &row.boundary {
                vertices.insert(vertex);
            }
        }
    }
    for coedge in &records.coedges {
        if loops.contains(&coedge.owner_loop) {
            edges.insert(&coedge.edge);
            removed.push(RecordRef::Coedge(coedge.id.clone()));
        }
    }
    for edge in &records.edges {
        if edges.contains(&edge.id) {
            if let Some(ends) = &edge.ends {
                vertices.extend([&ends.start, &ends.end]);
            }
            removed.push(RecordRef::Edge(edge.id.clone()));
        }
    }
    for vertex in &records.vertices {
        if vertices.contains(&vertex.id) {
            removed.push(RecordRef::Vertex(vertex.id.clone()));
        }
    }
    carriers(ctx, records, &mut removed)?;
    Ok(removed)
}

/// Adds to `removed` each carrier of `records` that its records reach and that
/// no other topology record reaches.
fn carriers(
    ctx: &DecodeContext<'_>,
    records: &Topology,
    removed: &mut Vec<RecordRef>,
) -> Result<(), CodecError> {
    let gone = removed.iter().map(RecordRef::id).collect::<HashSet<_>>();
    let mut references = HashMap::<&str, Vec<String>>::new();
    // The ids that the records left name, and those that the removed ones name.
    let mut named = [Vec::new(), Vec::new()];
    macro_rules! topology {
        ($($arena:ident),*) => {$(
            for row in &records.$arena {
                let at = usize::from(gone.contains(row.id.as_str()));
                row.visit_identity_references(ctx, &mut |id| {
                    named[at].push(id.to_owned());
                    Ok(())
                })?;
            }
        )*};
    }
    macro_rules! carriers {
        ($($arena:ident),*) => {$(
            for row in &records.$arena {
                let held = references.entry(row.id.as_str()).or_default();
                row.visit_identity_references(ctx, &mut |id| {
                    held.push(id.to_owned());
                    Ok(())
                })?;
            }
        )*};
    }
    topology!(bodies, regions, shells, faces, loops, coedges, edges, vertices, subds);
    carriers!(
        points,
        surfaces,
        curves,
        pcurves,
        procedural_surfaces,
        procedural_curves
    );
    let [left, taken] = named.map(|mut pending| {
        let mut reached = HashSet::new();
        while let Some(id) = pending.pop() {
            if let Some((&id, next)) = references.get_key_value(id.as_str()) {
                if reached.insert(id) {
                    pending.extend(next.iter().cloned());
                }
            }
        }
        reached
    });
    macro_rules! remove {
        ($($arena:ident => $kind:ident),*) => {$(
            removed.extend(
                records
                    .$arena
                    .iter()
                    .filter(|row| taken.contains(row.id.as_str()) && !left.contains(row.id.as_str()))
                    .map(|row| RecordRef::$kind(row.id.clone())),
            );
        )*};
    }
    remove!(
        points => Point, surfaces => Surface, curves => Curve, pcurves => Pcurve,
        procedural_surfaces => ProceduralSurface, procedural_curves => ProceduralCurve
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use cadmpeg_ir::ids::VertexId;

    #[test]
    fn a_removed_body_takes_its_topology_and_the_carriers_only_it_uses() {
        let cube = cadmpeg_ir::examples::unit_cube().unwrap().geometry;
        let body = cube.bodies[0].id.clone();
        let count = cube.bodies.len()
            + cube.regions.len()
            + cube.shells.len()
            + cube.faces.len()
            + cube.loops.len()
            + cube.coedges.len()
            + cube.edges.len()
            + cube.vertices.len()
            + cube.points.len()
            + cube.surfaces.len()
            + cube.curves.len()
            + cube.pcurves.len();
        let ctx = cadmpeg_core::decode::test_support::service_decode_context();
        let removed = topology_of(&ctx, &cube, &BTreeSet::from([body.clone()])).unwrap();
        assert_eq!(removed.len(), count);

        // A vertex of another body on the same point keeps that point.
        let mut shared = cube.clone();
        let mut vertex = shared.vertices[0].clone();
        vertex.id = VertexId::mint("f3d:brep:entity#8").unwrap();
        shared.vertices.push(vertex);
        let point = RecordRef::Point(shared.vertices[0].point.clone());
        let removed = topology_of(&ctx, &shared, &BTreeSet::from([body])).unwrap();
        assert_eq!(removed.len(), count - 1);
        assert!(!removed.contains(&point));

        let other = BodyId::mint("f3d:brep:entity#9").unwrap();
        let removed = topology_of(&ctx, &cube, &BTreeSet::from([other])).unwrap();
        assert_eq!(removed.len(), 1);
    }
}
