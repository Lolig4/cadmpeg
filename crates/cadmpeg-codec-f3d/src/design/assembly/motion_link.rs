// SPDX-License-Identifier: Apache-2.0

use std::collections::{BTreeMap, HashMap};

use cadmpeg_ir::products::{
    AssemblyJoint, ExternalDocument, JointOperands, OperandContainer, PairedJointKind,
};
use cadmpeg_ir::scalar::NonZeroReal;

use crate::design::components::paths::LocalOccurrencePaths;
use crate::ids::{native_stream, neutral_assembly_joint_id};
use crate::records::feature::joint_motion::DesignJointMotion;
use crate::records::feature::motion_link::{ROTATE_Z, SLIDE};
use crate::records::feature::scope::{DesignParameterScope, DesignScopePayload};

pub(super) fn project(
    scopes: &[DesignParameterScope],
    motions: &[DesignJointMotion],
    paths: &LocalOccurrencePaths,
    joints: &mut BTreeMap<String, AssemblyJoint>,
) -> (usize, usize) {
    let links = scopes.iter().filter_map(|scope| match scope.payload() {
        DesignScopePayload::MotionLink(Some(link)) => Some((scope, link)),
        _ => None,
    });
    let mut links = links.peekable();
    if links.peek().is_none() {
        return (0, 0);
    }

    let mut joint_axis = HashMap::new();
    for motion in motions {
        if let Some(stream) = native_stream(&motion.id) {
            let axis = match motion.freedoms.as_slice() {
                [axis] if matches!(axis.value, ROTATE_Z | SLIDE) => Some(axis.value),
                _ => None,
            };
            joint_axis
                .entry((stream, motion.joint_record_index))
                .and_modify(|valid| *valid = None)
                .or_insert(axis);
        }
    }
    let mut joint_scopes = HashMap::new();
    for scope in scopes {
        let Some(stream) = native_stream(&scope.id) else {
            continue;
        };
        let Some(joint_index) = scope.record_index.checked_sub(1) else {
            continue;
        };
        if joint_axis
            .get(&(stream, joint_index))
            .copied()
            .flatten()
            .is_some()
        {
            joint_scopes
                .entry((stream, joint_index))
                .and_modify(|stored| *stored = None)
                .or_insert(Some(scope));
        }
    }

    let mut projected = 0;
    let mut refused = 0;
    for (scope, link) in links {
        let coupling = || {
            let stream = native_stream(&scope.id)?;
            let lookup = |index, expected_axis: u32| {
                if joint_axis.get(&(stream, index)).copied().flatten() != Some(expected_axis) {
                    return None;
                }
                let source = (*joint_scopes.get(&(stream, index))?)?;
                let joint = joints.get(neutral_assembly_joint_id(source).as_str())?;
                let JointOperands::Pair {
                    kind, connectors, ..
                } = joint.operands()
                else {
                    return None;
                };
                let kind_ok = match expected_axis {
                    ROTATE_Z => matches!(kind, PairedJointKind::Revolute { .. }),
                    SLIDE => matches!(kind, PairedJointKind::Slider { .. }),
                    _ => false,
                };
                if !kind_ok {
                    return None;
                }
                // A frame-form joint names no occurrence: its operands are external with
                // no document. Any other operand must be a projected occurrence or the root.
                if connectors.iter().any(|connector| {
                    let container = &connector.operand.container;
                    !paths.has_projected_joint_operand(container)
                        && !matches!(container, OperandContainer::External { external_document }
                            if *external_document == ExternalDocument::default())
                }) {
                    return None;
                }
                Some((joint.id.clone(), connectors[0].clone()))
            };
            let [first, second] = link.joints;
            let [first_axis, second_axis] = link.axes;
            let (first_id, first_connector) = lookup(first, first_axis)?;
            let (second_id, second_connector) = lookup(second, second_axis)?;
            let id = neutral_assembly_joint_id(scope);
            if first_id == second_id || joints.contains_key(id.as_str()) {
                return None;
            }
            let (kind, connectors) = match [first_axis, second_axis] {
                [ROTATE_Z, ROTATE_Z] => (
                    PairedJointKind::Gears {
                        distance: None,
                        distance2: None,
                        ratio: Some(link.ratio()?.into()),
                        coupled_joints: vec![first_id, second_id],
                    },
                    [first_connector, second_connector],
                ),
                [ROTATE_Z, SLIDE] => {
                    let ratio = NonZeroReal::new(link.angles[0].get() / (link.angles[1].get() * 10.0))?;
                    (
                        PairedJointKind::RackPinion {
                            distance: None,
                            distance2: None,
                            ratio: Some(ratio),
                            coupled_joints: vec![first_id, second_id],
                        },
                        [first_connector, second_connector],
                    )
                }
                [SLIDE, ROTATE_Z] => {
                    let ratio = NonZeroReal::new(link.angles[1].get() / (link.angles[0].get() * 10.0))?;
                    (
                        PairedJointKind::RackPinion {
                            distance: None,
                            distance2: None,
                            ratio: Some(ratio),
                            coupled_joints: vec![second_id, first_id],
                        },
                        [second_connector, first_connector],
                    )
                }
                _ => return None,
            };
            let mut joint = AssemblyJoint::paired(id, kind, connectors, None);
            joint.native_ref = Some(scope.id.clone());
            Some(joint)
        };
        if let Some(joint) = coupling() {
            joints.insert(joint.id.as_str().to_owned(), joint);
            projected += 1;
        } else {
            refused += 1;
        }
    }
    (projected, refused)
}

#[cfg(test)]
mod tests;
