// SPDX-License-Identifier: Apache-2.0
//! Select the face that the first prefix operand of a bounded-face recipe
//! names, for a recipe whose nodes bind no complete boundary, or that of a face
//! that the names of the recipe or its operation contradict.

use std::collections::{BTreeMap, BTreeSet, HashSet};

use cadmpeg_core::decode::{BudgetExhausted, WorkBudget};
use cadmpeg_ir::math::Vector3;

use super::{mixed_nodes, FaceRecipeIndex};
use crate::design::decode::dimension_frames::is_standard_recipe_reference_frame;
use crate::history::body_closures::stable_ref;
use crate::history::face_resolution::effective_faces;
use cadmpeg_f3d_native::history_records::fast_map::FastSet;
use cadmpeg_f3d_native::history_records::{AsmHistoricalTopology, HistoricalFaceSurface};
use cadmpeg_f3d_native::records::dimensions::DesignRecipeReference;
use cadmpeg_f3d_native::records::topology::body_recipe::AsmHistoricalEntityKind;
use cadmpeg_f3d_native::records::topology::face::{prefix_operand_ordinals, DesignFaceOperand};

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

struct NamedFace {
    slot: i64,
    nodes: BTreeSet<usize>,
    names: BTreeSet<usize>,
}

impl NamedFace {
    fn outranks(&self, other: &Self) -> bool {
        self.nodes.is_superset(&other.nodes)
            && self.names.is_superset(&other.names)
            && (self.nodes != other.nodes || self.names != other.names)
    }
}

struct OwnOperand<'a> {
    references: Vec<&'a DesignRecipeReference>,
    /// By prefix reference, the ordinal of its prefix operand.
    ordinals: Vec<usize>,
    /// By node, the prefix operands that name the face across its edge. Of a
    /// node that counts more than two operands, one can name the own face too.
    across: Vec<Vec<usize>>,
}

impl<'a> OwnOperand<'a> {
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
    ) -> Option<Vec<FastSet<i64>>> {
        let mut lanes = Vec::<FastSet<i64>>::new();
        for (reference, &ordinal) in operand.recipe_references.iter().zip(&self.ordinals) {
            if ordinal == lanes.len() {
                lanes.push(FastSet::default());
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

    fn faces(&self) -> impl Iterator<Item = &'a cadmpeg_ir::ids::FaceId> + '_ {
        self.references
            .iter()
            .filter(|reference| reference.design_reference >= 0)
            .flat_map(|reference| effective_faces(reference))
    }
}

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

/// Whether the first prefix operand of `operand` names a face of `topology`,
/// and no prefix operand names `face`. The names of such a recipe give its own
/// face and the faces around it, so `face` is neither.
pub(in crate::history) fn names_other_faces(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    face: i64,
) -> bool {
    let slots = |reference: &DesignRecipeReference| {
        effective_faces(reference)
            .iter()
            .filter_map(|face| stable_ref(face.as_str()))
            .collect::<Vec<_>>()
    };
    let Some(own) = OwnOperand::read(operand) else {
        return false;
    };
    own.references
        .iter()
        .copied()
        .flat_map(slots)
        .any(|slot| topology.faces.contains(&slot))
        && !operand
            .recipe_references
            .iter()
            .flat_map(slots)
            .any(|slot| slot == face)
}

/// Whether the first prefix operand of `operand` names a face that `admits`
/// accepts.
pub(in crate::history) fn own_operand_names(
    operand: &DesignFaceOperand,
    admits: impl Fn(i64) -> bool,
) -> bool {
    OwnOperand::read(operand).is_some_and(|own| {
        own.references
            .iter()
            .copied()
            .flat_map(effective_faces)
            .filter_map(|face| stable_ref(face.as_str()))
            .any(admits)
    })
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

/// The one face that `admits` accepts of the faces of `faces` that no other of
/// them outranks and that bind a node or repeat a name.
fn sole_leading(faces: &[NamedFace], admits: impl Fn(i64) -> bool) -> Option<i64> {
    let mut leading = faces
        .iter()
        .filter(|face| !(face.nodes.is_empty() && face.names.is_empty()))
        .filter(|face| !faces.iter().any(|other| other.outranks(face)))
        .map(|face| face.slot)
        .filter(|slot| admits(*slot));
    leading.next().filter(|_| leading.next().is_none())
}

fn carried_names(
    faces: &FastSet<i64>,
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

/// The one face of `topology` that repeats in full a name of the own face of
/// the recipe of `operand`, where every Design reference of these names is
/// negative.
pub(in crate::history) fn earlier_feature_name_face(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<Option<i64>, BudgetExhausted> {
    let Some(own) = OwnOperand::read(operand) else {
        return Ok(None);
    };
    if own
        .references
        .iter()
        .any(|reference| reference.design_reference >= 0)
    {
        return Ok(None);
    }
    let faces = topology.faces.iter().copied().collect();
    let carried = carried_names(&faces, &own_names(&own.references), topology, work)?;
    let mut faces = carried.into_keys();
    Ok(faces.next().filter(|_| faces.next().is_none()))
}

/// The face of `faces` that outranks every other, and these others.
fn rank_named_faces(mut faces: Vec<NamedFace>) -> Option<(NamedFace, Vec<NamedFace>)> {
    let best = (0..faces.len()).reduce(|best, face| {
        if faces[face].outranks(&faces[best]) {
            face
        } else {
            best
        }
    })?;
    let best = faces.swap_remove(best);
    let unique = faces.iter().all(|face| best.outranks(face));
    (unique && !(best.nodes.is_empty() && best.names.is_empty())).then_some((best, faces))
}

/// The resolved faces of the simple recipe of `operand` whose tag groups repeat
/// every name of its first prefix operand in full.
pub(in crate::history) fn repeated_names(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<BTreeSet<i64>, BudgetExhausted> {
    let Some(ordinals) = prefix_operand_ordinals(&operand.recipe_references) else {
        return Ok(BTreeSet::new());
    };
    let references = operand
        .recipe_references
        .iter()
        .zip(ordinals)
        .filter(|(_, ordinal)| *ordinal == 0)
        .map(|(reference, _)| reference)
        .collect::<Vec<_>>();
    let faces = operand.resolved_face_slots.iter().copied().collect();
    let names = own_names(&references);
    let carried = carried_names(&faces, &names, topology, work)?;
    Ok(carried
        .into_iter()
        .filter(|(_, repeated)| repeated.len() == names.len())
        .map(|(face, _)| face)
        .collect())
}

/// Whether the recipe of `operand` states its own face by its first prefix
/// operand, so that [`FaceRecipeIndex::resolve_own_name`] can select it.
pub(in crate::history) fn names_own_face(operand: &DesignFaceOperand) -> bool {
    OwnOperand::read(operand).is_some()
}

/// By node, the faces that the prefix operands across its edge name.
fn lanes_across(own: &OwnOperand<'_>, lanes: &[FastSet<i64>]) -> Vec<FastSet<i64>> {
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

/// The faces of `topology` that repeat in full a name of the first prefix
/// operand of `operand`, also where the nodes of its recipe do not read.
pub(in crate::history) fn faces_with_full_name(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<BTreeSet<i64>, BudgetExhausted> {
    let (carried, _) = carried_own_names(operand, topology, work)?;
    Ok(carried.into_keys().collect())
}

/// The faces of `topology` that repeat in full every name of the first prefix
/// operand of `operand`.
pub(in crate::history) fn faces_with_every_name(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<BTreeSet<i64>, BudgetExhausted> {
    let (carried, names) = carried_own_names(operand, topology, work)?;
    Ok(carried
        .into_iter()
        .filter(|(_, repeated)| repeated.len() == names)
        .map(|(face, _)| face)
        .collect())
}

/// The names of the first prefix operand of `operand` that each face of
/// `topology` repeats in full, and the number of these names.
fn carried_own_names(
    operand: &DesignFaceOperand,
    topology: &AsmHistoricalTopology,
    work: &WorkBudget,
) -> Result<(BTreeMap<i64, BTreeSet<usize>>, usize), BudgetExhausted> {
    if !is_standard_recipe_reference_frame(&operand.recipe_prefix_bytes) {
        return Ok((BTreeMap::new(), 0));
    }
    let Some(ordinals) = prefix_operand_ordinals(&operand.recipe_references) else {
        return Ok((BTreeMap::new(), 0));
    };
    let references = operand
        .recipe_references
        .iter()
        .zip(ordinals)
        .filter(|(_, ordinal)| *ordinal == 0)
        .map(|(reference, _)| reference)
        .collect::<Vec<_>>();
    let faces = topology.faces.iter().copied().collect();
    let names = own_names(&references);
    let carried = carried_names(&faces, &names, topology, work)?;
    Ok((carried, names.len()))
}

impl FaceRecipeIndex {
    pub(in crate::history) fn resolve_own_name(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Option<i64>, BudgetExhausted> {
        let ranked = rank_named_faces(self.own_named_faces(operand, topology, work)?);
        Ok(ranked.map(|(own, _)| own.slot))
    }

    /// The one face that `admits` accepts of the named faces that no other
    /// named face outranks.
    pub(in crate::history) fn resolve_admitted_own_name(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        admits: impl Fn(i64) -> bool,
        work: &WorkBudget,
    ) -> Result<Option<i64>, BudgetExhausted> {
        let faces = self.own_named_faces(operand, topology, work)?;
        Ok(sole_leading(&faces, admits))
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
        let faces = self.own_named_faces(operand, topology, work)?;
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
    /// same stored names in full. Several such faces select none. Where no
    /// named face outranks every other, it is the one of `deleted` that no
    /// other outranks.
    ///
    /// The flag tells whether it is a deleted face that the first prefix operand
    /// names alone and that repeats each of its names in full.
    pub(in crate::history) fn resolve_deleted_own_name<S: std::hash::BuildHasher>(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        deleted: &HashSet<i64, S>,
        work: &WorkBudget,
    ) -> Result<Option<(i64, bool)>, BudgetExhausted> {
        let faces = self.own_named_faces(operand, topology, work)?;
        let tied = sole_leading(&faces, |slot| deleted.contains(&slot));
        let Some((own, others)) = rank_named_faces(faces) else {
            return Ok(tied.map(|face| (face, false)));
        };
        if own.names.is_empty() || deleted.contains(&own.slot) {
            let sole = others.is_empty()
                && deleted.contains(&own.slot)
                && OwnOperand::read(operand)
                    .is_some_and(|read| own_names(&read.references).len() == own.names.len());
            return Ok(Some((own.slot, sole)));
        }
        let mut rivals = others
            .iter()
            .filter(|face| face.names == own.names && deleted.contains(&face.slot))
            .map(|face| face.slot);
        let face = match (rivals.next(), rivals.next()) {
            (None, _) => Some(own.slot),
            (rival, None) => rival,
            _ => None,
        };
        Ok(face.map(|face| (face, false)))
    }

    /// The faces of `deleted`, which the operation replaces, among several
    /// faces of `topology` that the recipe of `operand` does not tell apart:
    /// each repeats the same stored names of the recipe's own face, and the
    /// same nodes bind an edge of each.
    pub(in crate::history) fn replaced_alike_faces(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        deleted: &FastSet<i64>,
        work: &WorkBudget,
    ) -> Result<Vec<i64>, BudgetExhausted> {
        let faces = self.own_named_faces(operand, topology, work)?;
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

    /// The faces that a positive name of the first prefix operand of `operand`
    /// gives, or none where the recipe or one of these faces is unreadable.
    fn own_named_faces(
        &self,
        operand: &DesignFaceOperand,
        topology: &AsmHistoricalTopology,
        work: &WorkBudget,
    ) -> Result<Vec<NamedFace>, BudgetExhausted> {
        let Some(own) = OwnOperand::read(operand) else {
            return Ok(Vec::new());
        };
        let Some(lanes) = own.lanes(operand, self) else {
            return Ok(Vec::new());
        };
        let unreadable = own.faces().any(|face| {
            stable_ref(face.as_str()).is_none_or(|slot| !self.boundaries.contains_key(&slot))
        });
        let Some(named) = lanes.first().filter(|_| !unreadable) else {
            return Ok(Vec::new());
        };
        let neighbors = lanes_across(&own, &lanes);
        let mut carried = carried_names(named, &own_names(&own.references), topology, work)?;
        let mut sorted_named: Vec<i64> = named.iter().copied().collect();
        sorted_named.sort_unstable();
        let mut faces = Vec::with_capacity(sorted_named.len());
        for slot in sorted_named {
            faces.push(NamedFace {
                slot,
                nodes: self.bound_nodes(slot, &neighbors, work)?,
                names: carried.remove(&slot).unwrap_or_default(),
            });
        }
        Ok(faces)
    }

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

    fn bound_nodes(
        &self,
        face: i64,
        neighbors: &[FastSet<i64>],
        work: &WorkBudget,
    ) -> Result<BTreeSet<usize>, BudgetExhausted> {
        let edges = self.boundaries.get(&face).unwrap_or(&[]);
        if !work.charge_by(edges.len()) {
            return Err(BudgetExhausted);
        }
        let mut around = FastSet::default();
        for edge in edges {
            if let Some([left, right]) = self.edge_faces.slice(*edge) {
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
