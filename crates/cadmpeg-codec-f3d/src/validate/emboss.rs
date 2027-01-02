// SPDX-License-Identifier: Apache-2.0
//! Validate Emboss scalar ownership and construction-group membership.

use super::{design_stream, Ctx};
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;
use cadmpeg_f3d_native::records::parameters::{
    DesignParameter, DesignParameterKind, DesignParameterOwner,
};
use cadmpeg_f3d_native::records::topology::construction::DesignConstructionOperandGroup;
use cadmpeg_f3d_native::records::topology::extrude_selection::{
    DesignExtrudeSelectionGroup, DesignOperandRole,
};
use cadmpeg_ir::report::check::{Check, Finding};

pub(super) fn validate(ctx: &Ctx<'_, '_>, findings: &mut Vec<Finding>) {
    for scope in &ctx.native.design_parameter_scopes {
        let operands = scope.emboss_construction().is_none_or(|construction| {
            ctx.native.design_face_operands.iter().any(|operand| {
                design_stream(&operand.id) == design_stream(&scope.id)
                    && operand.scope_record_index == scope.record_index
                    && operand.group_record_index() == Some(construction.face_group.value)
                    && operand.group_member_ordinal() == Some(0)
                    && operand.recipe_kind
                        == cadmpeg_f3d_native::records::recipes::ConstructionRecipeKind::BoundedFace
            })
        });
        if scope
            .emboss_construction()
            .is_some_and(|construction| !construction.links_match(scope))
            || !operands
            || !auxiliary_links_hold(scope, &ctx.native.design_extrude_selection_groups)
            || !links_hold(
                scope,
                &ctx.native.design_parameters,
                &ctx.native.design_parameter_owners,
                &ctx.native.design_construction_operand_groups,
            )
        {
            super::push_constant_finding(
                findings,
                Check::NativeLinks,
                "Fusion Emboss has an invalid scalar-owner, selection-group, or operand link",
                Some(scope.id.clone()),
            );
        }
    }
}

fn auxiliary_links_hold(
    scope: &DesignParameterScope,
    groups: &[DesignExtrudeSelectionGroup],
) -> bool {
    let Some(construction) = scope.emboss_construction() else {
        return true;
    };
    let mut matching = groups.iter().filter(|group| {
        design_stream(&group.id) == design_stream(&scope.id)
            && group.scope_record_index == scope.record_index
            && group.record_index == construction.auxiliary_group.value
    });
    let Some(group) = matching.next() else {
        return false;
    };
    matching.next().is_none() && !group.typed_references
}

fn links_hold(
    scope: &DesignParameterScope,
    parameters: &[DesignParameter],
    owners: &[DesignParameterOwner],
    groups: &[DesignConstructionOperandGroup],
) -> bool {
    let Some(construction) = scope.emboss_construction() else {
        return true;
    };
    let stream = design_stream(&scope.id);
    let scalars = construction
        .scalar_owners()
        .iter()
        .all(|(reference, kind)| {
            let Some(owner) = scope.sole_owner_at(reference.value, owners) else {
                return false;
            };
            let mut matching_parameters = parameters.iter().filter(|parameter| {
                design_stream(&parameter.id) == stream
                    && parameter.record_index == owner.parameter_record_index()
            });
            let Some(parameter) = matching_parameters.next() else {
                return false;
            };
            matching_parameters.next().is_none()
                && parameter.owner_record_index() == Some(owner.record_index())
                && parameter.kind() == DesignParameterKind::Feature
                && parameter.source_kind_str() == *kind
                && parameter.evaluated_value() == owner.evaluated_value()
                && parameter.unit().is_some_and(|unit| {
                    if *kind == "Rotation Angle" {
                        matches!(unit.value.as_str(), "deg" | "rad")
                    } else {
                        crate::design::parameters::design_length_unit(unit.value.as_str())
                    }
                })
        });
    let selections = [
        (
            construction.profile_group.value,
            DesignOperandRole::PROFILE,
            construction.sketch_profile.as_ref(),
        ),
        (
            construction.face_group.value,
            DesignOperandRole::ROLE_0X10,
            None,
        ),
    ]
    .into_iter()
    .all(|(record, role, profile)| {
        let mut matching = groups.iter().filter(|group| {
            design_stream(&group.id) == stream
                && group.scope_record_index == scope.record_index
                && group.record_index == record
        });
        let Some(group) = matching.next() else {
            return false;
        };
        matching.next().is_none()
            && group.role() == role
            && !group.members().is_empty()
            && group.members().iter().all(|member| {
                let mut references = scope.reference_members().values();
                references.any(|reference| *reference == member.value)
            })
            && profile.is_none_or(|profile| {
                matches!(group.members(), [member] if member.value == profile.record_index)
            })
    });
    construction.links_match(scope) && scalars && selections
}
