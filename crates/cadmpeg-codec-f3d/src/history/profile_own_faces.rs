// SPDX-License-Identifier: Apache-2.0
//! Select the faces of an Extrude profile by the names that the recipes of its
//! members store for them.

use std::collections::{HashMap, HashSet};

use cadmpeg_core::decode::{BudgetExhausted, DecodeContext, WorkBudget};
use cadmpeg_core::CodecError;
use cadmpeg_ir::report::loss::LossNote;

use super::extrude_target::{share_plane, transitions_between};
use super::face_operand_history::OwnNameFace;
use super::face_recipe::{FaceRecipeIndex, MAX_FACE_RECIPE_MATCH_WORK};
use super::fallback_face::{LaneFit, OperandLanes};
use super::topology_cache::TopologyQueryCache;
use crate::design::extrude_travel::TravelStart;
use crate::design::extrusions::Extrusion;
use crate::design::face_resolve::{
    extrude_profile_group_operand_indices, extrude_profile_group_roots,
};
use crate::design::profiles::{PlanarProfileRef, ProfileRef};
use crate::history_records::states::{histories_of_scope, unique_history_state_pair};
use crate::history_records::{AsmHistoricalTopology, AsmHistory};
use crate::loss::F3dLossCode;
use crate::records::feature::extrude::DesignExtrudeOperation;
use crate::records::topology::construction::DesignConstructionOperandGroup;
use crate::records::topology::face::DesignFaceOperand;

pub(crate) struct Inputs<'a> {
    pub(crate) groups: &'a [DesignConstructionOperandGroup],
    pub(crate) operands: &'a mut [DesignFaceOperand],
    /// The faces that the recipes of operands name, not charged yet.
    pub(crate) own_names: &'a mut Vec<OwnNameFace>,
    pub(crate) histories: &'a [AsmHistory],
    pub(crate) scope_histories: &'a HashMap<String, String>,
    /// The groups whose transition states a face set, though they stay native.
    pub(crate) contradicted: &'a HashSet<String>,
    pub(crate) linear_tolerance: f64,
    pub(crate) angular_tolerance: f64,
}

/// Give each member without a face, of an Extrude profile group that every
/// other rule leaves native, the planar face that the first prefix operand of
/// its recipe names. A group whose members then each have a face of their own
/// is the profile. `losses` then drops the notes that keep it native, and
/// restates the one of a transition that states another face set.
pub(crate) fn bind(
    ctx: &DecodeContext<'_>,
    extrusions: &mut [Extrusion<'_>],
    input: &mut Inputs<'_>,
    losses: &mut Vec<LossNote>,
) -> Result<(), CodecError> {
    for extrusion in extrusions {
        let ProfileRef::Planar(PlanarProfileRef::Native(native)) = &extrusion.profile else {
            continue;
        };
        let scope = extrusion.scope;
        let Some(roots) = extrude_profile_group_roots(ctx, scope, input.groups)? else {
            continue;
        };
        let [root] = roots.as_slice() else {
            continue;
        };
        if root.id != *native {
            continue;
        }
        let Some(members) =
            extrude_profile_group_operand_indices(ctx, root, input.groups, input.operands)?
        else {
            continue;
        };
        let Some((state_id, previous_state_id)) = scope
            .history_state_id()
            .zip(scope.previous_history_state_id())
        else {
            continue;
        };
        let histories = histories_of_scope(&scope.id, input.scope_histories, input.histories);
        let Some((history, current, previous)) =
            unique_history_state_pair(histories, state_id, previous_state_id)
        else {
            continue;
        };
        let Some(topology) = history.topology(previous) else {
            continue;
        };
        // A Join or a Cut from the profile plane replaces its profile face.
        // Another Extrude can keep the profile face and delete another piece.
        let replaces_profile = matches!(
            extrusion.travel.operation,
            DesignExtrudeOperation::Join | DesignExtrudeOperation::Cut
        ) && extrusion.travel.start == TravelStart::ProfilePlane;
        let deleted = transitions_between(input.histories, history, current, previous)
            .filter(|_| replaces_profile)
            .unwrap_or_default()
            .iter()
            .flat_map(|transition| transition.topology.faces.deleted.iter().copied())
            .collect();
        let Some(split) = name_faces(&members, input, &topology, &deleted, losses) else {
            continue;
        };
        let Some(faces) = member_faces(&members, input.operands, &split) else {
            continue;
        };
        let group = root.id.clone();
        let stays_native = format!("Extrude profile group {group} stays native:");
        let takes_faces = format!(
            "Extrude profile group {group} takes the faces {faces:?} that the recipes of its members name:"
        );
        let Ok(selected) =
            PlanarProfileRef::historical_faces(previous_state_id, faces, vec![group.clone()])
        else {
            continue;
        };
        extrusion.profile = ProfileRef::Planar(selected);
        extrusion.inferred = true;
        if input.contradicted.contains(&group) {
            for loss in &mut *losses {
                loss.message = loss.message.replacen(&stays_native, &takes_faces, 1);
            }
        } else {
            losses.retain(|loss| !loss.message.contains(&stays_native));
        }
    }
    Ok(())
}

/// Select the named face of each of `members` that has none. `deleted` holds the
/// faces that an operation deletes when it replaces its profile faces, else none.
/// Where the recipe does not tell several named faces apart, the member takes
/// those of them in `deleted`. `None` where no member takes a face: a face that
/// another member has or names selects nothing, and faces of several planes
/// select none. Else the members that take several faces.
fn name_faces(
    members: &[usize],
    input: &mut Inputs<'_>,
    topology: &AsmHistoricalTopology,
    deleted: &HashSet<i64>,
    losses: &mut Vec<LossNote>,
) -> Option<HashSet<usize>> {
    let mut faces = Vec::<i64>::new();
    let mut named = Vec::new();
    let mut held = HashMap::<i64, usize>::new();
    let mut recipes = None;
    let mut queries = TopologyQueryCache::default();
    for index_of_member in members {
        let Some(operand) = input.operands.get(*index_of_member) else {
            continue;
        };
        faces.extend(&operand.resolved_face_slots);
        for face in &operand.resolved_face_slots {
            *held.entry(*face).or_default() += 1;
        }
        if !operand.resolved_face_slots.is_empty()
            || operand.resolved_active_face.is_some()
            || !FaceRecipeIndex::reads(operand)
        {
            continue;
        }
        let work = WorkBudget::new(MAX_FACE_RECIPE_MATCH_WORK);
        let index = recipes.get_or_insert_with(|| FaceRecipeIndex::new(topology));
        let own = index
            .resolve_deleted_own_name(operand, topology, deleted, &work)
            .and_then(|own| match own {
                Some(face) => Ok(vec![face]),
                None => index.replaced_alike_faces(operand, topology, deleted, &work),
            });
        let Ok(own) = own else {
            losses.push(F3dLossCode::FaceRecipeMatchWorkExceeded.note(format!(
                "Operand {} exhausted MAX_FACE_RECIPE_MATCH_WORK while comparing the faces that its first prefix operand names; its source recipe is retained.",
                operand.id
            )));
            continue;
        };
        // A profile face is planar and borders the faces of each prefix operand.
        let lanes = OperandLanes::of(operand, topology, &mut queries);
        let profile_faces = lanes.is_some_and(|lanes| {
            own.iter().all(|&face| {
                super::selection::unique_face_plane(topology, face).is_some()
                    && lanes.fit(&[face], topology, &mut queries) == LaneFit::Touches
            })
        });
        if !own.is_empty() && profile_faces {
            for &face in &own {
                *held.entry(face).or_default() += 1;
            }
            named.push((*index_of_member, own));
        }
    }
    named.retain(|(_, own)| own.iter().all(|face| held.get(face) == Some(&1)));
    faces.extend(named.iter().flat_map(|(_, own)| own.iter().copied()));
    let tolerances = (input.linear_tolerance, input.angular_tolerance);
    if named.is_empty() || !share_plane(&faces, topology, tolerances) {
        return None;
    }
    let mut split = HashSet::new();
    for (index, own) in named {
        if let Some(operand) = input.operands.get_mut(index) {
            for &face in &own {
                input.own_names.push(OwnNameFace {
                    operand: operand.id.clone(),
                    face,
                });
            }
            if own.len() > 1 {
                split.insert(index);
            }
            operand.resolved_face_slots = own;
        }
    }
    Some(split)
}

/// The one face of each of `members`, or the faces of a member of `split`, where
/// no face occurs twice.
fn member_faces(
    members: &[usize],
    operands: &[DesignFaceOperand],
    split: &HashSet<usize>,
) -> Option<Vec<i64>> {
    let mut seen = HashSet::new();
    let mut faces = Vec::new();
    for index in members {
        let slots = operands.get(*index)?.resolved_face_slots.as_slice();
        if slots.is_empty()
            || (slots.len() > 1 && !split.contains(index))
            || !slots.iter().all(|face| seen.insert(*face))
        {
            return None;
        }
        faces.extend(slots);
    }
    Some(faces)
}

#[cfg(test)]
mod tests;
