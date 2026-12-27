// SPDX-License-Identifier: Apache-2.0
//! Bind the limit faces of an Extrude that lie on a body of another BREP
//! history.
//!
//! The recipe of such an operand names no face of the history that its own
//! feature changes. The bodies of the other histories stand beside that
//! feature as the last earlier feature of the timeline left them.

use std::collections::{HashMap, HashSet};

use cadmpeg_core::decode::WorkBudget;
use cadmpeg_core::CodecError;
use cadmpeg_ir::report::loss::LossNote;

use super::face_operand_history::bind_historical_recipe_reference_candidates;
use super::face_recipe::{FaceRecipeIndex, MAX_FACE_RECIPE_MATCH_WORK};
use super::brep_source::historical_brep_source;
use super::face_resolution::effective_faces;
use super::recipe_index::RecipeTopologyCache;
use super::scope_histories::TimelinePositions;
use cadmpeg_f3d_native::history_records::{AsmDeltaState, AsmHistory};
use cadmpeg_f3d_native::records::entity_header::DesignFeatureTimeline;
use cadmpeg_f3d_native::records::feature::assembly_features::DesignComponentOccurrence;
use cadmpeg_f3d_native::records::feature::input_state::DesignInputEntity;
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;
use cadmpeg_f3d_native::records::topology::construction::DesignConstructionOperandGroup;
use cadmpeg_f3d_native::records::topology::face::{DesignFaceOperand, DesignForeignFace};

pub(crate) struct Inputs<'a> {
    pub(crate) scopes: &'a [DesignParameterScope],
    pub(crate) groups: &'a [DesignConstructionOperandGroup],
    pub(crate) histories: &'a [AsmHistory],
    pub(crate) scope_histories: &'a HashMap<String, String>,
    pub(crate) timelines: &'a [DesignFeatureTimeline],
    pub(crate) occurrences: &'a [DesignComponentOccurrence],
}

/// State the face of another history that each Extrude start or termination
/// operand of `operands` names, where the operand names no face of its own
/// history and exactly one other history holds exactly one face that the
/// recipe selects.
pub(crate) fn bind(
    operands: &mut [DesignFaceOperand],
    input: &Inputs<'_>,
) -> Result<Vec<LossNote>, CodecError> {
    let limits = input
        .groups
        .iter()
        .filter(|group| group.extrude_face_role().is_some())
        .filter_map(|group| {
            Some((
                cadmpeg_f3d_native::ids::native_stream(&group.id)?,
                group.scope_record_index,
                group.record_index,
            ))
        })
        .collect::<HashSet<_>>();
    // Where no occurrence is moved, every component shares one frame.
    let together = input.occurrences.iter().all(unmoved);
    let positions = TimelinePositions::new(input.timelines);
    let mut losses = Vec::new();
    for operand in operands {
        let Some(stream) = cadmpeg_f3d_native::ids::native_stream(&operand.id) else {
            continue;
        };
        let limit = operand
            .group_record_index()
            .is_some_and(|group| limits.contains(&(stream, operand.scope_record_index, group)));
        if !limit || names_own_history(operand) {
            continue;
        }
        let mut scopes = input.scopes.iter().filter(|scope| {
            scope.record_index == operand.scope_record_index
                && cadmpeg_f3d_native::ids::native_stream(&scope.id) == Some(stream)
        });
        let Some(scope) = scopes.next().filter(|_| scopes.next().is_none()) else {
            continue;
        };
        let Some(own) = input.scope_histories.get(&scope.id) else {
            continue;
        };
        let mut found = Vec::new();
        for history in input.histories.iter().filter(|held| held.id != *own) {
            let Some((source, state)) = historical_brep_source(&history.id)
                .zip(standing_state(history, scope, &positions, input))
            else {
                continue;
            };
            if let Some(face) = selected_face(operand, history, state)? {
                found.push((source, face));
            }
        }
        let (Some((source, face)), None) = (found.pop(), found.pop()) else {
            continue;
        };
        let SelectedFace {
            slot,
            bounded,
            geometry,
        } = face;
        if !bounded {
            losses.push(
                crate::loss::F3dLossCode::FeatureFaceRecipeOwnNameAssumed.note(format!(
                    "Face operand {} binds no complete counted boundary and selects face {slot} of the body history {source}, the one that the first prefix operand of its recipe names.",
                    operand.id
                )),
            );
        }
        operand.foreign_face = Some(DesignForeignFace {
            source: source.to_owned(),
            slot,
            geometry: geometry.filter(|_| together),
        });
    }
    Ok(losses)
}

/// Whether a face of its own history is selected for `operand` or carries a
/// name of its recipe.
fn names_own_history(operand: &DesignFaceOperand) -> bool {
    !operand.resolved_face_slots.is_empty()
        || operand.resolved_active_face.is_some()
        || !operand.candidate_faces.is_empty()
        || operand
            .recipe_references
            .iter()
            .any(|reference| !effective_faces(reference).is_empty())
}

/// The state of `history` that the last feature before `scope` leaves.
fn standing_state<'a>(
    history: &'a AsmHistory,
    scope: &DesignParameterScope,
    positions: &TimelinePositions,
    input: &Inputs<'_>,
) -> Option<&'a AsmDeltaState> {
    let last = input
        .scopes
        .iter()
        .filter(|earlier| {
            input.scope_histories.get(&earlier.id) == Some(&history.id)
                && earlier.history_state_id().is_some()
                && positions.precedes(earlier, scope)
        })
        .reduce(|last, earlier| {
            if positions.precedes(last, earlier) {
                earlier
            } else {
                last
            }
        })?;
    let state_id = last.history_state_id()?;
    let mut states = history
        .states()
        .iter()
        .filter(|state| state.state_id == state_id);
    states.next().filter(|_| states.next().is_none())
}

/// Whether `occurrence` leaves its component in the frame of its parent.
fn unmoved(occurrence: &DesignComponentOccurrence) -> bool {
    let identity = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    occurrence
        .transform()
        .is_none_or(|matrix| matrix.value.rows() == identity)
        && occurrence.current_pose.as_ref().is_none_or(|pose| {
            pose.transform
                .as_ref()
                .is_none_or(|matrix| matrix.rows() == identity)
        })
}

struct SelectedFace {
    slot: i64,
    /// Whether a complete boundary shows the face.
    bounded: bool,
    geometry: Option<DesignInputEntity>,
}

/// The face of `state` that the recipe of `operand` selects.
fn selected_face(
    operand: &DesignFaceOperand,
    history: &AsmHistory,
    state: &AsmDeltaState,
) -> Result<Option<SelectedFace>, CodecError> {
    let Some(topology) = history.topology(state) else {
        return Ok(None);
    };
    let mut names = RecipeTopologyCache::default();
    let mut operand = operand.clone();
    for reference in &mut operand.recipe_references {
        bind_historical_recipe_reference_candidates(reference, &topology, &mut names)?;
    }
    if operand
        .recipe_references
        .iter()
        .all(|reference| reference.candidate_faces.is_empty())
    {
        return Ok(None);
    }
    let selected = |slot, bounded| SelectedFace {
        slot,
        bounded,
        geometry: topology
            .face_samples
            .iter()
            .find(|sample| sample.face == slot)
            .map(super::input_states::face),
    };
    let index = FaceRecipeIndex::new(&topology);
    if let Some(face) = index.resolve(&operand) {
        return Ok(Some(selected(face, true)));
    }
    let work = WorkBudget::new(MAX_FACE_RECIPE_MATCH_WORK);
    Ok(index
        .resolve_own_name(&operand, &topology, &work)
        .ok()
        .flatten()
        .map(|face| selected(face, false)))
}

#[cfg(test)]
mod tests;
