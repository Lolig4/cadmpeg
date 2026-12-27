// SPDX-License-Identifier: Apache-2.0
//! Select the face that the first prefix operand of a bounded-face recipe
//! names, for a recipe whose nodes bind no complete boundary.

use std::collections::{BTreeMap, BTreeSet, HashSet};

use cadmpeg_core::decode::{BudgetExhausted, WorkBudget};
use cadmpeg_ir::math::Vector3;

use super::{mixed_nodes, FaceRecipeIndex};
use crate::design::decode::dimension_frames::is_standard_recipe_reference_frame;
use crate::history::body_closures::stable_ref;
use crate::history::face_resolution::effective_faces;
use crate::history_records::{AsmHistoricalTopology, HistoricalFaceSurface};
use crate::records::dimensions::DesignRecipeReference;
use crate::records::topology::body_recipe::AsmHistoricalEntityKind;
use crate::records::topology::face::DesignFaceOperand;

/// How far apart the planes of two copies of one face lie at most, in
/// millimetres and as one minus the cosine of their normals.
const EPS_COPY: f64 = 1e-9;

/// A persistent name of the recipe's own face.
struct OwnName<'a> {
    token_offset: u64,
    token: &'a str,
    token_integer: u32,
    discriminator: u32,
    design_references: Vec<i64>,
}

/// What a face that carries a name of the recipe's own face agrees with.
struct NamedFace {
    slot: i64,
    /// The recipe nodes that bind an edge of the face.
    nodes: BTreeSet<usize>,
    /// The stored names that a tag group of the face repeats in full.
    names: BTreeSet<usize>,
}

impl NamedFace {
    /// Whether this face agrees with everything that `other` agrees with, and
    /// with more.
    fn outranks(&self, other: &Self) -> bool {
        self.nodes.is_superset(&other.nodes)
            && self.names.is_superset(&other.names)
            && (self.nodes != other.nodes || self.names != other.names)
    }
}

/// The first prefix operand of a counted recipe, which names the recipe's own
/// face.
struct OwnOperand<'a> {
    references: Vec<&'a DesignRecipeReference>,
    /// By prefix reference, the ordinal of its prefix operand.
    ordinals: Vec<usize>,
    /// By node, the prefix operands that name the face across its edge. Of a
    /// node that counts more than two operands, one can name the own face too.
    across: Vec<Vec<usize>>,
}

impl<'a> OwnOperand<'a> {
    /// The first prefix operand of `operand`, where its prefix is standard and
    /// every node counts that operand as one of its two faces.
    fn read(operand: &'a DesignFaceOperand) -> Option<Self> {
        if !is_standard_recipe_reference_frame(&operand.recipe_prefix_bytes) {
            return None;
        }
        let (ordinals, across) = if let Some((ordinals, nodes)) = FaceRecipeIndex::counted(operand)
        {
            let across = nodes
                .iter()
                .map(|node| match [node.root, node.prelude[0]] {
                    [0, other] | [other, 0] => Some(vec![usize::try_from(other).ok()?]),
                    _ => None,
                })
                .collect::<Option<_>>()?;
            (ordinals, across)
        } else {
            let (ordinals, nodes) = mixed_nodes::face_group_nodes(operand)?;
            let across = nodes
                .into_iter()
                .map(|mut faces| {
                    let own = faces.iter().position(|&ordinal| ordinal == 0)?;
                    faces.remove(own);
                    Some(faces)
                })
                .collect::<Option<_>>()?;
            (ordinals, across)
        };
        let references = operand
            .recipe_references
            .iter()
            .zip(&ordinals)
            .filter(|(_, ordinal)| **ordinal == 0)
            .map(|(reference, _)| reference)
            .collect();
        Some(Self {
            references,
            ordinals,
            across,
        })
    }

    /// By prefix operand, the faces with a complete boundary in `index` that
    /// it names.
    fn lanes(
        &self,
        operand: &DesignFaceOperand,
        index: &FaceRecipeIndex,
    ) -> Option<Vec<BTreeSet<i64>>> {
        let mut lanes = Vec::<BTreeSet<i64>>::new();
        for (reference, &ordinal) in operand.recipe_references.iter().zip(&self.ordinals) {
            if ordinal == lanes.len() {
                lanes.push(BTreeSet::new());
            }
            let lane = lanes.get_mut(ordinal)?;
            if reference.design_reference >= 0 {
                lane.extend(
                    effective_faces(reference)
                        .iter()
                        .filter_map(|face| stable_ref(face.as_str()))
                        .filter(|slot| index.boundaries.contains_key(slot)),
                );
            }
        }
        Some(lanes)
    }

    /// The faces that carry a name of the operand.
    fn faces(&self) -> impl Iterator<Item = &'a cadmpeg_ir::ids::FaceId> + '_ {
        self.references
            .iter()
            .filter(|reference| reference.design_reference >= 0)
            .flat_map(|reference| effective_faces(reference))
    }
}

/// The faces of `topology` that carry a name of the own face of the recipe of
/// `operand`.
pub(in crate::history) fn named_faces(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
) -> BTreeSet<i64> {
    let Some(own) = OwnOperand::read(operand) else {
        return BTreeSet::new();
    };
    crate::history::selection::faces_in_topology(own.faces(), topology)
        .iter()
        .filter_map(|face| stable_ref(face.as_str()))
        .collect()
}

/// The faces of `topology` that the first prefix operand of the recipe of
/// `operand` names, for a standard prefix and a program that reads, whatever
/// the nodes state about the faces across their edges.
pub(in crate::history) fn first_operand_faces(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
) -> BTreeSet<i64> {
    if !is_standard_recipe_reference_frame(&operand.recipe_prefix_bytes)
        || !FaceRecipeIndex::reads(operand)
    {
        return BTreeSet::new();
    }
    let Some(ordinals) = super::prefix_operand_ordinals(&operand.recipe_references) else {
        return BTreeSet::new();
    };
    let faces = operand
        .recipe_references
        .iter()
        .zip(ordinals)
        .filter(|(reference, ordinal)| *ordinal == 0 && reference.design_reference >= 0)
        .flat_map(|(reference, _)| effective_faces(reference));
    crate::history::selection::faces_in_topology(faces, topology)
        .iter()
        .filter_map(|face| stable_ref(face.as_str()))
        .collect()
}

fn own_names<'a>(references: &[&'a DesignRecipeReference]) -> Vec<OwnName<'a>> {
    let mut names = Vec::<OwnName<'a>>::new();
    for reference in references {
        match names.last_mut() {
            Some(name) if name.token_offset == reference.token_offset => {
                name.design_references.push(reference.design_reference);
            }
            _ => names.push(OwnName {
                token_offset: reference.token_offset,
                token: &reference.token,
                token_integer: reference.token_integer,
                discriminator: reference.discriminator,
                design_references: vec![reference.design_reference],
            }),
        }
    }
    names
}

/// The names of `names` that the tag groups of each face of `faces`
/// repeat in full.
fn carried_names(
    faces: &BTreeSet<i64>,
    names: &[OwnName<'_>],
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<BTreeMap<i64, BTreeSet<usize>>, BudgetExhausted> {
    let tags = &topology.persistent_subentity_tags;
    if !work.charge_by(tags.len()) {
        return Err(BudgetExhausted);
    }
    let mut carried = BTreeMap::<i64, BTreeSet<usize>>::new();
    for tag in tags {
        if tag.entity_kind != AsmHistoricalEntityKind::Face || !faces.contains(&tag.entity_ref) {
            continue;
        }
        if !work.charge_by(names.len()) {
            return Err(BudgetExhausted);
        }
        for (ordinal, name) in names.iter().enumerate() {
            if tag.token.as_ref() == name.token
                && tag.token_integer == name.token_integer
                && tag.discriminator == name.discriminator
                && tag.design_references.as_ref() == name.design_references.as_slice()
            {
                carried.entry(tag.entity_ref).or_default().insert(ordinal);
            }
        }
    }
    Ok(carried)
}

/// Whether the recipe of `operand` states its own face by its first prefix
/// operand, so that [`FaceRecipeIndex::resolve_own_name`] can select it.
pub(in crate::history) fn names_own_face(operand: &DesignFaceOperand) -> bool {
    OwnOperand::read(operand).is_some()
}

/// By node, the faces that the prefix operands across its edge name.
fn lanes_across(own: &OwnOperand<'_>, lanes: &[BTreeSet<i64>]) -> Vec<BTreeSet<i64>> {
    own.across
        .iter()
        .map(|ordinals| {
            ordinals
                .iter()
                .filter_map(|&ordinal| lanes.get(ordinal))
                .flatten()
                .copied()
                .collect()
        })
        .collect()
}

impl FaceRecipeIndex {
    /// The one face of `topology` that the first prefix operand of `operand`
    /// names, where every node counts that operand as one of its two faces.
    ///
    /// Of several named faces, the one that outranks every other is selected.
    /// A face that no node binds an edge of, and that repeats no stored name in
    /// full, is not selected.
    pub(in crate::history) fn resolve_own_name(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Option<i64>, BudgetExhausted> {
        let ranked = self.rank_named_faces(operand, topology, work)?;
        Ok(ranked.map(|(own, _)| own.slot))
    }

    /// Several faces of `topology` that the first prefix operand of `operand`
    /// names with the same agreement, that outrank every other named face, and
    /// that lie in one plane and face the same way. The ASM state keeps a body
    /// that a join consumed next to the joined body, so such a face can be the
    /// copy on the consumed body; the input state tells them apart.
    pub(in crate::history) fn resolve_own_name_copies(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Vec<i64>, BudgetExhausted> {
        let Some((_, faces)) = self.named_face_evidence(operand, topology, work)? else {
            return Ok(Vec::new());
        };
        let (copies, others): (Vec<_>, Vec<_>) = faces
            .iter()
            .partition(|face| !faces.iter().any(|other| other.outranks(face)));
        let [first, rest @ ..] = copies.as_slice() else {
            return Ok(Vec::new());
        };
        let alike = !first.names.is_empty()
            && !first.nodes.is_empty()
            && rest
                .iter()
                .all(|face| face.names == first.names && face.nodes == first.nodes)
            && others.iter().all(|face| first.outranks(face));
        if rest.is_empty() || !alike || !work.charge_by(topology.face_samples.len()) {
            return Ok(Vec::new());
        }
        let plane = |slot| {
            let mut samples = topology.face_samples.iter().filter(|row| row.face == slot);
            match (samples.next(), samples.next()) {
                (Some(sample), None) => match &sample.surface {
                    HistoricalFaceSurface::Plane(plane) => {
                        let normal = Vector3::from(*plane.frame().axis());
                        let outward = if sample.reversed { -1.0 } else { 1.0 };
                        Some((plane.origin().get(), normal.scale(outward)))
                    }
                    _ => None,
                },
                _ => None,
            }
        };
        let Some((origin, normal)) = plane(first.slot) else {
            return Ok(Vec::new());
        };
        let one_plane = rest.iter().all(|face| {
            plane(face.slot).is_some_and(|(other, outward)| {
                1.0 - normal.dot(outward) <= EPS_COPY
                    && other.vector_from(origin).dot(normal).abs() <= EPS_COPY
            })
        });
        Ok(if one_plane {
            copies.iter().map(|face| face.slot).collect()
        } else {
            Vec::new()
        })
    }

    /// The face of [`Self::resolve_own_name`], or, where the operation deletes
    /// the faces `deleted` and keeps it, the one of `deleted` that repeats the
    /// same stored names in full. Several such faces select none.
    pub(in crate::history) fn resolve_deleted_own_name(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        deleted: &HashSet<i64>,
        work: &WorkBudget,
    ) -> Result<Option<i64>, BudgetExhausted> {
        let Some((own, others)) = self.rank_named_faces(operand, topology, work)? else {
            return Ok(None);
        };
        if own.names.is_empty() || deleted.contains(&own.slot) {
            return Ok(Some(own.slot));
        }
        let mut rivals = others
            .iter()
            .filter(|face| face.names == own.names && deleted.contains(&face.slot))
            .map(|face| face.slot);
        Ok(match (rivals.next(), rivals.next()) {
            (None, _) => Some(own.slot),
            (rival, None) => rival,
            _ => None,
        })
    }

    /// The faces of `deleted`, which the operation replaces, among several
    /// faces of `topology` that the recipe of `operand` does not tell apart:
    /// each repeats the same stored names of the recipe's own face, and the
    /// same nodes bind an edge of each.
    pub(in crate::history) fn replaced_alike_faces(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        deleted: &HashSet<i64>,
        work: &WorkBudget,
    ) -> Result<Vec<i64>, BudgetExhausted> {
        let Some((_, faces)) = self.named_face_evidence(operand, topology, work)? else {
            return Ok(Vec::new());
        };
        let alike = faces.len() > 1
            && faces.first().is_some_and(|first| {
                !first.names.is_empty()
                    && faces
                        .iter()
                        .all(|face| face.names == first.names && face.nodes == first.nodes)
            });
        Ok(faces
            .iter()
            .filter(|face| alike && deleted.contains(&face.slot))
            .map(|face| face.slot)
            .collect())
    }

    /// The named face that outranks every other, and these others.
    fn rank_named_faces(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Option<(NamedFace, Vec<NamedFace>)>, BudgetExhausted> {
        let Some((_, mut faces)) = self.named_face_evidence(operand, topology, work)? else {
            return Ok(None);
        };
        let Some(best) = (0..faces.len()).reduce(|best, face| {
            if faces[face].outranks(&faces[best]) {
                face
            } else {
                best
            }
        }) else {
            return Ok(None);
        };
        let best = faces.swap_remove(best);
        let unique = faces.iter().all(|face| best.outranks(face));
        Ok((unique && !(best.nodes.is_empty() && best.names.is_empty())).then_some((best, faces)))
    }

    /// The first prefix operand of the recipe of `operand`, and what each face
    /// that it names agrees with. `None` where a name has no readable face.
    fn named_face_evidence<'a>(
        &self,
        operand: &'a DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Option<(OwnOperand<'a>, Vec<NamedFace>)>, BudgetExhausted> {
        let Some(own) = OwnOperand::read(operand) else {
            return Ok(None);
        };
        let Some(lanes) = own.lanes(operand, self) else {
            return Ok(None);
        };
        let unreadable = own.faces().any(|face| {
            stable_ref(face.as_str()).is_none_or(|slot| !self.boundaries.contains_key(&slot))
        });
        let Some(named) = lanes.first().filter(|_| !unreadable) else {
            return Ok(None);
        };
        let neighbors = lanes_across(&own, &lanes);
        let mut carried = carried_names(named, &own_names(&own.references), topology, work)?;
        let mut faces = Vec::with_capacity(named.len());
        for &slot in named {
            faces.push(NamedFace {
                slot,
                nodes: self.bound_nodes(slot, &neighbors, work)?,
                names: carried.remove(&slot).unwrap_or_default(),
            });
        }
        Ok(Some((own, faces)))
    }

    /// The faces of `named`, faces that carry a name of the own face of the
    /// recipe of `operand`, that the most nodes bind an edge of.
    pub(in crate::history) fn closest_named_faces(
        &self,
        operand: &DesignFaceOperand,
        named: &BTreeSet<i64>,
        work: &WorkBudget,
    ) -> Result<Vec<i64>, BudgetExhausted> {
        let Some((own, lanes)) = OwnOperand::read(operand)
            .and_then(|own| own.lanes(operand, self).map(|lanes| (own, lanes)))
        else {
            return Ok(Vec::new());
        };
        let neighbors = lanes_across(&own, &lanes);
        let mut closest = Vec::new();
        let mut most = 0;
        for &face in named {
            let count = self.bound_nodes(face, &neighbors, work)?.len();
            if count > most {
                most = count;
                closest.clear();
            }
            if count == most {
                closest.push(face);
            }
        }
        Ok(closest)
    }

    /// The nodes whose other face, one of `neighbors`, shares an edge with
    /// `face`.
    fn bound_nodes(
        &self,
        face: i64,
        neighbors: &[BTreeSet<i64>],
        work: &WorkBudget,
    ) -> Result<BTreeSet<usize>, BudgetExhausted> {
        let edges = self.boundaries.get(&face).map_or(&[][..], Vec::as_slice);
        if !work.charge_by(edges.len()) {
            return Err(BudgetExhausted);
        }
        let mut around = BTreeSet::new();
        for edge in edges {
            if let Some([left, right]) = self.edge_faces.get(edge).map(Vec::as_slice) {
                around.insert(if *left == face { *right } else { *left });
            }
        }
        let mut nodes = BTreeSet::new();
        for (ordinal, lane) in neighbors.iter().enumerate() {
            if !work.charge_by(around.len()) || !work.charge_by(lane.len()) {
                return Err(BudgetExhausted);
            }
            if !around.is_disjoint(lane) {
                nodes.insert(ordinal);
            }
        }
        Ok(nodes)
    }
}
