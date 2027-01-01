// SPDX-License-Identifier: Apache-2.0
//! The bodies of inserted designs that tools of a `Combine` name, as the
//! design keeps them beside its own operands.
//!
//! A design stores no geometry of a design it only links to. The snapshot
//! stream of its operands holds a copy of a tool body it took from one. The
//! snapshot body list names the solved root records of that stream in stream
//! order, a copied body by its entity in the design it comes from. The tool
//! operation of the `Combine` refers to the placement of that body.

use std::collections::{BTreeMap, HashMap};

use cadmpeg_core::decode::{DecodeContext, View};
use cadmpeg_core::CodecError;
use cadmpeg_ir::design::evaluation::{StateBase, StateDelta};
use cadmpeg_ir::design::feature::FeatureOperation;
use cadmpeg_ir::design::ids::{EvaluationId, FeatureId};
use cadmpeg_ir::design::names::NativeNameValue;
use cadmpeg_ir::design::refs::EntityRef;
use cadmpeg_ir::design::selection::{Members, Picks};
use cadmpeg_ir::document::{CadIr, Topology};
use cadmpeg_ir::ids::BodyId;
use cadmpeg_ir::transform::Transform;

use crate::container::ContainerScan;
use crate::design::body::SNAPSHOT_BODY_LIST_TYPE_GUID;
use crate::metastream::{primary_record_frames, PrimaryRecordFrame};
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;

/// A record header (tag length, tag, index) and the ten zero bytes after it.
const RECORD_FIELDS: usize = 21;
/// The key bytes per listed root record.
const LIST_KEY: usize = 8;
/// The next-entity field and its reserved bytes between the keys and the entities.
const LIST_GAP: usize = 10;
/// The length of a GUID as the design stores one: UTF-16 behind its count.
const GUID_CHARACTERS: u32 = 36;

/// One tool body, placed where its `Combine` finds it.
#[derive(Debug, Clone)]
pub(crate) struct InsertedTool {
    feature: FeatureId,
    record_index: u32,
    body: BodyId,
    records: Topology,
}

/// The root entities a snapshot body list names, in the order of its stream.
fn listed(frame: &[u8]) -> Option<Vec<u64>> {
    let count = View::u32_le_at(frame, RECORD_FIELDS)?;
    let entities = usize::try_from(count).ok()?;
    let again = entities
        .checked_mul(LIST_KEY)?
        .checked_add(RECORD_FIELDS + 4 + LIST_GAP)?;
    if View::u32_le_at(frame, again)? != count {
        return None;
    }
    let first = again.checked_add(4)?;
    let end = entities.checked_mul(8)?.checked_add(first)?;
    frame
        .get(first..end)?
        .chunks_exact(8)
        .map(|entity| View::u64_le_at(entity, 0))
        .collect()
}

/// The snapshot stream a body-map carrier ends with.
fn snapshot_stream(frame: &[u8]) -> Option<String> {
    let characters = "BREP.".len() + GUID_CHARACTERS as usize + ".smb".len();
    let text = frame.len().checked_sub(characters * 2)?;
    if View::u32_le_at(frame, text.checked_sub(4)?).and_then(|n| usize::try_from(n).ok())
        != Some(characters)
    {
        return None;
    }
    let units = frame
        .get(text..)?
        .chunks_exact(2)
        .map(|unit| u16::from_le_bytes([unit[0], unit[1]]))
        .collect::<Vec<_>>();
    String::from_utf16(&units)
        .ok()
        .filter(|name| name.starts_with("BREP.") && name.ends_with(".smb"))
}

/// The entity of another design a body-reference record names: the entity, then two GUIDs.
fn foreign_entity(frame: &[u8]) -> Option<u64> {
    let entity = View::u64_le_at(frame, RECORD_FIELDS)?;
    let mut at = RECORD_FIELDS + 8;
    for _ in 0..2 {
        if View::u32_le_at(frame, at)? != GUID_CHARACTERS {
            return None;
        }
        at = at.checked_add(4 + 2 * GUID_CHARACTERS as usize)?;
    }
    Some(entity)
}

/// The rigid placement a matrix record states, in millimetres. A byte before the matrix is zero
/// where the record has one.
fn placement(frame: &[u8]) -> Option<Transform> {
    if *frame.get(RECORD_FIELDS)? != 0 {
        return None;
    }
    let mut rows = [[0.0; 4]; 4];
    for (index, value) in rows.iter_mut().flatten().enumerate() {
        *value = View::f64_le_at(frame, RECORD_FIELDS + 1 + 8 * index)?;
    }
    for row in rows.iter_mut().take(3) {
        row[3] *= 10.0;
    }
    Transform::from_matrix(rows).filter(Transform::is_proper_rigid)
}

struct Stream<'a> {
    bytes: &'a [u8],
    frames: HashMap<u64, PrimaryRecordFrame>,
}

impl<'a> Stream<'a> {
    fn frame(&self, entity: u64) -> Option<&'a [u8]> {
        let frame = self.frames.get(&entity)?;
        self.bytes.get(frame.start..frame.end)
    }

    /// The one placement the operation record `entity` refers to.
    fn operation_placement(&self, entity: u64) -> Option<Transform> {
        let frame = self.frames.get(&entity)?;
        let bytes = self.bytes.get(frame.start..frame.member_end)?;
        let mut found = BTreeMap::new();
        for at in RECORD_FIELDS..bytes.len() {
            if bytes[at] != 1 {
                continue;
            }
            let Some(target) = View::u64_le_at(bytes, at + 1) else {
                break;
            };
            if let Some(placed) = self.frame(target).and_then(placement) {
                found.insert(target, placed);
            }
        }
        let placed = found.pop_first()?.1;
        found.is_empty().then_some(placed)
    }
}

/// Reads the tool bodies that `scopes` take from inserted designs. A tool the stream does not
/// settle stays as its record names it.
pub(super) fn read(
    ctx: &DecodeContext<'_>,
    scan: &ContainerScan<'_>,
    scopes: &[DesignParameterScope],
) -> Result<Vec<InsertedTool>, CodecError> {
    let mut out = Vec::new();
    for entry in &scan.entries {
        if !cadmpeg_f3d_native::ids::is_meta_stream(&entry.name) {
            continue;
        }
        let Some((bulk, view)) = scan
            .paired_bulk(&entry.name)
            .and_then(|bulk| Some((&bulk.name, scan.entry_view(&bulk.name)?)))
        else {
            continue;
        };
        let own = super::stream_name(bulk);
        let wanted = scopes
            .iter()
            .filter(|scope| cadmpeg_f3d_native::ids::native_stream(&scope.id) == Some(own.as_str()))
            .filter_map(|scope| Some((scope, scope.combine_operation()?)))
            .filter(|(_, operation)| {
                let mut tools = operation.tools.iter();
                tools.any(|tool| tool.legacy_external_identity.is_some())
            })
            .collect::<Vec<_>>();
        if wanted.is_empty() {
            continue;
        }
        let meta = scan.parsed_metastream(&entry.name)?;
        let stream = Stream {
            bytes: view.window(),
            frames: primary_record_frames(&meta, view.remaining())?
                .into_iter()
                .map(|frame| (frame.entity_id, frame))
                .collect(),
        };
        let mut lists = Vec::new();
        for kind in &meta.types {
            if !kind
                .type_guid
                .as_str()
                .eq_ignore_ascii_case(SNAPSHOT_BODY_LIST_TYPE_GUID)
            {
                continue;
            }
            for entity in kind.entities.values() {
                let carrier = entity.checked_sub(1).and_then(|at| stream.frame(at));
                let Some(name) = carrier.and_then(snapshot_stream) else {
                    continue;
                };
                if let Some(entities) = stream.frame(*entity).and_then(listed) {
                    lists.push((name, entities));
                }
            }
        }
        for (scope, operation) in wanted {
            for tool in operation.tools.iter() {
                let Some(identity) = &tool.legacy_external_identity else {
                    continue;
                };
                let settled = || {
                    let body = foreign_entity(stream.frame(identity.occurrence_reference)?)?;
                    // An entity this design has too would leave open which of them is listed.
                    if stream.frames.contains_key(&body) {
                        return None;
                    }
                    let mut places = lists.iter().flat_map(|(name, entities)| {
                        let own = entities.iter().enumerate();
                        own.filter(|(_, entity)| **entity == body)
                            .map(move |(place, _)| (name, place + 1))
                    });
                    let place = places.next()?;
                    if places.next().is_some() {
                        return None;
                    }
                    let members = scope
                        .reference_members()
                        .values()
                        .copied()
                        .collect::<Vec<_>>();
                    let operation = members
                        .chunks_exact(2)
                        .find_map(|pair| (pair[1] == tool.record_index).then_some(pair[0]))?;
                    let placed = stream.operation_placement(u64::from(operation))?;
                    Some((place, placed))
                };
                let Some(((name, root), placed)) = settled() else {
                    continue;
                };
                if let Some((body, records)) = root_body(ctx, scan, name, root, placed)? {
                    out.push(InsertedTool {
                        feature: crate::record_ids::neutral_feature_id(scope),
                        record_index: tool.record_index,
                        body,
                        records,
                    });
                }
            }
        }
    }
    Ok(out)
}

/// The body that is record `root` of the snapshot stream `name`, placed.
fn root_body(
    ctx: &DecodeContext<'_>,
    scan: &ContainerScan<'_>,
    name: &str,
    root: usize,
    placed: Transform,
) -> Result<Option<(BodyId, Topology)>, CodecError> {
    let mut entries = scan
        .breps
        .iter()
        .filter(|entry| entry.name.rsplit('/').next() == Some(name));
    let (Some(entry), None) = (entries.next(), entries.next()) else {
        return Ok(None);
    };
    let Ok(mut brep) = super::try_decode_brep(ctx, scan, entry, None)?.0 else {
        return Ok(None);
    };
    let suffix = format!("#{root}");
    let wanted = brep
        .asm
        .bodies
        .iter()
        .find(|body| body.id.as_str().ends_with(&suffix))
        .map(|body| body.id.clone());
    let Some(wanted) = wanted else {
        return Ok(None);
    };
    brep.retain_only_bodies(ctx, &[wanted])?;
    let Some(namespace) = crate::brep::brep_identity_namespace(&entry.name) else {
        return Ok(None);
    };
    brep.qualify_ids(ctx, cadmpeg_f3d_native::ids::ID_FORMAT, namespace)?;
    let mut holder = CadIr::empty();
    super::transfer_typed(ctx, &mut holder, brep.asm)?;
    let mut records = holder.geometry;
    records.finalize();
    let [body] = records.bodies.as_mut_slice() else {
        return Ok(None);
    };
    let own = body.transform.unwrap_or_default();
    let Ok(whole) = placed.compose(own) else {
        return Ok(None);
    };
    body.transform = Some(whole);
    let id = body.id.clone();
    Ok(Some((id, records)))
}

/// States each tool body in the states before its `Combine`, back to the step that inserts a
/// design where only one does, and as what the tool picks. The source keeps no later state of it.
pub(super) fn state(ir: &mut CadIr, tools: Vec<InsertedTool>) {
    for mut tool in tools {
        let after = |ir: &CadIr, feature: &FeatureId| {
            let mut found = ir.design.evaluations.iter().filter(|evaluation| {
                evaluation.of.state().and_then(|state| state.feature()) == Some(feature)
                    && evaluation.content.is_some()
            });
            let one = found.next()?;
            found.next().is_none().then(|| one.id.clone())
        };
        let based_on = |ir: &CadIr, base: &EvaluationId| {
            let mut found = ir.design.evaluations.iter().filter(|evaluation| {
                evaluation.content.as_ref().is_some_and(
                    |content| matches!(&content.base, StateBase::Evaluation(id) if id == base),
                )
            });
            let one = found.next()?;
            found.next().is_none().then(|| one.id.clone())
        };
        let Some(before) = after(ir, &tool.feature).and_then(|id| based_on(ir, &id)) else {
            continue;
        };
        if !resolve(ir, &tool) {
            continue;
        }
        let mut inserts = ir.design.features.iter().filter_map(|feature| {
            let FeatureOperation::Place(place) = &feature.definition.operation else {
                return None;
            };
            let occurrences = &ir.model.occurrences;
            let occurrence = occurrences.iter().find(|row| row.id == place.occurrence)?;
            let definitions = &ir.model.product_definitions;
            let design = definitions
                .iter()
                .find(|row| row.id == occurrence.prototype)?;
            let external = matches!(design.storage, cadmpeg_ir::products::Storage::External(_));
            (external && design.bodies.is_empty()).then_some((feature, design))
        });
        let insert = inserts.next().filter(|_| inserts.next().is_none());
        if let (Some((_, design)), [body]) = (insert, tool.records.bodies.as_mut_slice()) {
            let named = || design.label.clone().or_else(|| design.source_name.clone());
            body.name = body.name.take().or_else(named);
        }
        let insert = insert.map(|(feature, _)| feature.id.clone());
        let earlier = insert
            .and_then(|insert| after(ir, &insert))
            .filter(|inserted| {
                let mut at = before.clone();
                for _ in 0..ir.design.evaluations.len() {
                    if at == *inserted {
                        return true;
                    }
                    let Some(next) = based_on(ir, &at) else {
                        return false;
                    };
                    at = next;
                }
                false
            })
            .and_then(|inserted| based_on(ir, &inserted));
        let removed = StateDelta::between_topologies(&Topology::default(), &tool.records).removed;
        for evaluation in &mut ir.design.evaluations {
            let Some(content) = &mut evaluation.content else {
                continue;
            };
            if evaluation.id == before {
                content.delta.records.append(tool.records.clone());
            } else if Some(&evaluation.id) == earlier.as_ref() {
                content.delta.removed.extend(removed.iter().cloned());
            }
        }
    }
}

fn resolve(ir: &mut CadIr, tool: &InsertedTool) -> bool {
    let Some(feature) = ir
        .design
        .features
        .iter_mut()
        .find(|feature| feature.id == tool.feature)
    else {
        return false;
    };
    let FeatureOperation::Combine(combine) = &mut feature.definition.operation else {
        return false;
    };
    let Picks::Named(members) = &mut combine.tools.picks else {
        return false;
    };
    let mut picks = members.as_slice().to_vec();
    let mut named = picks.iter_mut().filter(|pick| {
        pick.resolved.is_none()
            && pick.native.as_ref().is_some_and(|native| {
                native.value == NativeNameValue::Integers(vec![i64::from(tool.record_index)])
            })
    });
    let Some(pick) = named.next() else {
        return false;
    };
    pick.resolved = Some(vec![EntityRef::Body(tool.body.clone())]);
    let Ok(resolved) = Members::new(picks) else {
        return false;
    };
    *members = resolved;
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(fields: &[&[u8]]) -> Vec<u8> {
        let mut out = b"\x03\0\0\0300\x07\0\0\0".to_vec();
        out.extend([0; 10]);
        for field in fields {
            out.extend_from_slice(field);
        }
        out
    }

    #[test]
    fn a_snapshot_list_names_its_roots_in_stream_order() {
        let entities: Vec<u8> = [90_u64, 80, 4]
            .iter()
            .flat_map(|e| e.to_le_bytes())
            .collect();
        let count = 3_u32.to_le_bytes();
        let frame = record(&[&count, &[7; 24], &[0; 10], &count, &entities]);
        assert_eq!(listed(&frame), Some(vec![90, 80, 4]));
        // Two counts that differ are no list.
        let frame = record(&[&count, &[7; 24], &[0; 10], &[2, 0, 0, 0], &entities]);
        assert_eq!(listed(&frame), None);
    }

    #[test]
    fn a_placement_is_rigid_and_in_millimetres() {
        let matrix = |stated: u8, rows: [[f64; 4]; 4]| {
            let bytes: Vec<u8> = rows
                .iter()
                .flatten()
                .flat_map(|v| v.to_le_bytes())
                .collect();
            placement(&record(&[&[stated], &bytes]))
        };
        let mut rows = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 2.5],
            [0.0, 0.0, 1.0, -1.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let placed = matrix(0, rows).unwrap().affine_rows();
        assert_eq!(
            [placed[0][3], placed[1][3], placed[2][3]],
            [0.0, 25.0, -10.0]
        );
        assert!(matrix(1, rows).is_none());
        rows[0][0] = 2.0;
        assert!(matrix(0, rows).is_none());
    }

    #[test]
    fn a_foreign_body_reference_is_an_entity_before_two_guids() {
        let guid = [36_u32.to_le_bytes().to_vec(), vec![b'a'; 72]].concat();
        let entity = 236_u64.to_le_bytes();
        assert_eq!(foreign_entity(&record(&[&entity, &guid, &guid])), Some(236));
        assert_eq!(foreign_entity(&record(&[&entity, &guid])), None);
    }

    #[test]
    fn a_carrier_ends_with_the_name_of_its_snapshot_stream() {
        let name = "BREP.00000000-0000-4000-8000-000000000000.smb";
        let mut text = u32::try_from(name.len()).unwrap().to_le_bytes().to_vec();
        text.extend(name.encode_utf16().flat_map(u16::to_le_bytes));
        assert_eq!(snapshot_stream(&record(&[&text])).as_deref(), Some(name));
        assert_eq!(snapshot_stream(&record(&[&text, &[0]])), None);
    }
}
