//! Port of rageconv/skeleton/translate.py: GTA V skeleton (IR) -> GTA VI skeleton, joint limits, and the
//! standalone serializers (skeleton, joint limits) with their relocation lists.
use crate::hashes::{bone_tag, joaat};
use crate::ir::{ConversionReport, Skeleton};
use crate::pyobj::{field, obj, FromValue, NotByte, ToValue};
use crate::skeleton::derive::{local, worlds_any};
use crate::skeleton::la::{self, M4};
use crate::skeleton::vi_skeleton::{
    arr_f32, bind_worlds, build_name_trie, build_tag_map, encode_inverse, encode_local, f64s, m4_of_nd, nd_f32,
    pose_counts, py_repr_str, sibling_links, signatures, tag_capacity_for, ViBone, ViSkeleton, CPU_BASE,
    FLAGS_VI_CONSTANT, FLAG_HAS_CHILDREN, FLAG_LIMIT_ROTATION, FLAG_VI_DRIVEN,
};
use crate::value::{Dict, NdArray, Obj, Value};

const SUB: &str = "skeleton";

fn add(report: &mut Option<&mut ConversionReport>, sev: &str, msg: String) {
    if let Some(r) = report.as_deref_mut() {
        r.add(sev, SUB, msg);
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointLimit {
    pub bone_hash: i64,
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub source_tag: Option<i64>,
    pub extras: Dict,
}
impl NotByte for JointLimit {}

impl ToValue for JointLimit {
    fn to_value(&self) -> Value {
        let mut d = Dict::new();
        d.set("bone_hash", self.bone_hash);
        d.set("min", nd_f32(vec![3], &self.min));
        d.set("max", nd_f32(vec![3], &self.max));
        d.set("source_tag", self.source_tag);
        d.set("extras", Value::Dict(self.extras.clone()));
        Value::Obj(Box::new(Obj { class: "JointLimit".into(), fields: d }))
    }
}
impl FromValue for JointLimit {
    fn from_value(v: &Value) -> Result<Self, String> {
        let o = obj(v, "JointLimit")?;
        Ok(JointLimit {
            bone_hash: field(o, "JointLimit", "bone_hash")?,
            min: arr_f32::<3>(o.fields.get("min").unwrap_or(&Value::None))?,
            max: arr_f32::<3>(o.fields.get("max").unwrap_or(&Value::None))?,
            source_tag: field(o, "JointLimit", "source_tag")?,
            extras: field(o, "JointLimit", "extras")?,
        })
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TranslatedSkeleton {
    pub skeleton: ViSkeleton,
    pub joint_limits: Vec<JointLimit>,
    pub bone_remap: Vec<usize>,
}
impl NotByte for TranslatedSkeleton {}

impl TranslatedSkeleton {
    // A reduced source can omit the geometry used to derive controls (e.g.
    // wipers). In preorder this shifts every subsequent joint. Keep the high
    // layout and compose the *local* source remap before skinning or physics.
    pub(crate) fn match_body_layout(&mut self, high: &Self, report: &mut ConversionReport) {
        let local = &self.skeleton.bones;
        let full = &high.skeleton.bones;
        if local.iter().map(|b| &b.name).eq(full.iter().map(|b| &b.name)) {
            return;
        }
        let index: std::collections::HashMap<_, _> = full.iter().enumerate()
            .map(|(i, b)| (b.name.as_str(), i)).collect();
        let mut slots = Vec::with_capacity(local.len());
        for bone in local {
            let Some(&slot) = index.get(bone.name.as_str()) else {
                report.add("approximation", SUB, format!("Independent level rig: {} absent in high detail", bone.name));
                return;
            };
            let other = &full[slot];
            // Never reinterpret an unrelated rig or move a source bind.
            let parent = if bone.parent < 0 { -1 } else { slots[bone.parent as usize] as i64 };
            if parent != other.parent || bone.translation != other.translation
                || bone.rotation != other.rotation || bone.scale != other.scale
            {
                report.add("approximation", SUB, format!("Independent level rig: {} bind differs", bone.name));
                return;
            }
            slots.push(slot);
        }
        report.add("info", SUB, format!("Matched {} joints to {} high-detail slots", local.len(), full.len()));
        for i in &mut self.bone_remap {
            *i = slots[*i];
        }
        self.skeleton.clone_from(&high.skeleton);
        self.joint_limits.clone_from(&high.joint_limits);
    }
}

#[test]
fn reduced_level_keeps_door_and_pane_indices_after_extra_controls() {
    let bone = |name, parent| ViBone::new(name, 0, 0, parent, [0., 0., 0., 1.], [0.; 3], [1.; 3], 0);
    let mut high = TranslatedSkeleton::default();
    high.skeleton.bones = vec![
        bone("chassis", -1), bone("wiper_arm_lf", 0), bone("door_dside_f", 0), bone("window_lf", 2),
    ];
    let mut low = TranslatedSkeleton::default();
    low.skeleton.bones = vec![bone("chassis", -1), bone("door_dside_f", 0), bone("window_lf", 1)];
    low.bone_remap = vec![0, 2, 1, 1];
    let mut report = ConversionReport::default();
    let mut incompatible = low.clone();
    incompatible.skeleton.bones[2].parent = 0;
    let before = incompatible.clone();
    incompatible.match_body_layout(&high, &mut report);
    assert_eq!(incompatible, before);
    low.match_body_layout(&high, &mut report);
    assert_eq!(low.skeleton, high.skeleton);
    assert_eq!(low.bone_remap, [0, 3, 2, 2]);
}

impl ToValue for TranslatedSkeleton {
    fn to_value(&self) -> Value {
        let mut d = Dict::new();
        d.set("skeleton", self.skeleton.to_value());
        d.set("joint_limits", self.joint_limits.to_value());
        d.set("bone_remap", self.bone_remap.to_value());
        Value::Obj(Box::new(Obj { class: "TranslatedSkeleton".into(), fields: d }))
    }
}
impl FromValue for TranslatedSkeleton {
    fn from_value(v: &Value) -> Result<Self, String> {
        let o = obj(v, "TranslatedSkeleton")?;
        Ok(TranslatedSkeleton {
            skeleton: field(o, "TranslatedSkeleton", "skeleton")?,
            joint_limits: field(o, "TranslatedSkeleton", "joint_limits")?,
            bone_remap: field(o, "TranslatedSkeleton", "bone_remap")?,
        })
    }
}

fn preorder(parents: &[i64]) -> Result<Vec<usize>, String> {
    let mut kids: Vec<Vec<usize>> = vec![Vec::new(); parents.len()];
    let mut roots = Vec::new();
    for (i, &p) in parents.iter().enumerate() {
        if p < 0 {
            roots.push(i);
        } else if (p as usize) < parents.len() {
            kids[p as usize].push(i);
        }
    }
    let mut out = Vec::new();
    let mut stack: Vec<usize> = roots.iter().rev().copied().collect();
    while let Some(i) = stack.pop() {
        out.push(i);
        if out.len() > parents.len() {
            break;
        }
        stack.extend(kids[i].iter().rev());
    }
    if out.len() != parents.len() {
        return Err("bone hierarchy has a cycle or a parent past the bone count".into());
    }
    Ok(out)
}

/// HY rule for VI flag 0x40000.
pub fn is_driven_bone(name: &str, has_limit: bool) -> bool {
    has_limit || name.to_lowercase().starts_with("wheel_")
}

fn tag_resolution_order(src: &Skeleton) -> Option<Vec<usize>> {
    let table = src.extras.get("tag_table")?.as_seq()?;
    if table.is_empty() {
        return None;
    }
    Some(table.iter().map(|t| t.idx(2).as_int().unwrap() as usize).collect())
}

// A folded local transform includes the removed ancestors' scales. Split
// R * S by column, then let local() reject shear and reflections as usual.
pub(crate) fn reparent(b: &mut crate::ir::Bone, parent: &M4, world: &M4) -> Result<(), String> {
    let mut relative = la::matmul4(&la::try_inv4(parent)?, world);
    let mut scale = [0.0f32; 3];
    for (j, axis) in scale.iter_mut().enumerate() {
        let length = la::norm3([relative[0][j], relative[1][j], relative[2][j]]);
        *axis = length as f32;
        if !axis.is_normal() {
            return Err(format!("invalid folded scale for bone {}", b.name));
        }
        for row in &mut relative[..3] {
            row[j] /= length;
        }
    }
    let (t, q) = local(&la::EYE4, &relative)?;
    b.translation = NdArray::from_f32(vec![3], &t);
    b.rotation = NdArray::from_f32(vec![4], &q);
    b.scale = NdArray::from_f32(vec![3], &scale);
    let after = la::matmul4(parent, &super::vi_skeleton::local_affine(b));
    if after.iter().flatten().zip(world.iter().flatten()).any(|(&x, &y)| !la::isclose(x, y, 1e-5)) {
        return Err(format!("folding changed the bind transform of bone {}", b.name));
    }
    Ok(())
}

#[test]
fn folding_duplicate_parents_preserves_scaled_children_and_rejects_shear() {
    use crate::ir::Bone;
    let bone = |name: &str, parent, scale: [f32; 3]| Bone {
        name: name.into(), parent,
        translation: NdArray::from_f32(vec![3], &[0.2, 0.3, 0.4]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &scale),
        ..Default::default()
    };
    let mut src = Skeleton { bones: vec![
        bone("root", -1, [1.; 3]),
        bone("duplicate", 0, [0.99998474, 0.9999924, 0.99998474]),
        bone("child", 1, [1.0000153, 1.0000153, 1.]),
        bone("duplicate", 0, [1.; 3]),
    ], ..Default::default() };
    let before = worlds_any(&src.bones).unwrap();
    let (folded, map) = fold_shadowed_bones(&src, None).unwrap();
    assert_eq!(folded.bones[map[2]].parent, 0);
    let after = worlds_any(&folded.bones).unwrap();
    for (a, b) in before[2].iter().flatten().zip(after[map[2]].iter().flatten()) {
        assert!((a - b).abs() < 1e-6);
    }
    src.bones[1].scale = NdArray::from_f32(vec![3], &[2., 1., 1.]);
    src.bones[2].rotation = NdArray::from_f32(vec![4], &[0., 0., 0.38268343, 0.9238795]);
    assert!(fold_shadowed_bones(&src, None).is_err());
}

fn list_repr(v: &[usize]) -> String {
    format!("[{}]", v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(", "))
}

/// Fold GTA V bones that share a name ("shadowed" by the tag lookup) into their parents.
/// Returns (skeleton without shadowed bones, map source index -> index in that skeleton).
pub fn fold_shadowed_bones(src: &Skeleton, mut report: Option<&mut ConversionReport>)
                           -> Result<(Skeleton, Vec<usize>), String> {
    let n = src.bones.len();
    let mut groups: Vec<(String, Vec<usize>)> = Vec::new();
    for (i, b) in src.bones.iter().enumerate() {
        if !b.name.is_empty() {
            let k = b.name.to_lowercase();
            match groups.iter_mut().find(|(x, _)| *x == k) {
                Some(g) => g.1.push(i),
                None => groups.push((k, vec![i])),
            }
        }
    }
    let dups: Vec<&(String, Vec<usize>)> = groups.iter().filter(|(_, v)| v.len() > 1).collect();
    if dups.is_empty() {
        return Ok((src.clone(), (0..n).collect()));
    }
    let walk = tag_resolution_order(src);
    let mut shadowed: Vec<usize> = Vec::new();
    for (name, idx) in dups {
        let hits: Vec<usize> = match &walk {
            Some(w) => w.iter().copied().filter(|i| idx.contains(i)).collect(),
            None => vec![],
        };
        let (keep, how) = if let Some(&h) = hits.first() {
            (h, "first in the GTA V tag table chain")
        } else {
            add(&mut report, "approximation",
                format!("bone name {}: survivor chosen without tag-table evidence", py_repr_str(name)));
            (*idx.iter().max().unwrap(), "highest index (no GTA V tag table available)")
        };
        let others: Vec<usize> = idx.iter().copied().filter(|&i| i != keep).collect();
        for &i in &others {
            if !shadowed.contains(&i) {
                shadowed.push(i);
            }
        }
        add(&mut report, "approximation", format!(
            "bone name {} is used by {} source bones {}; GTA V resolves it to bone {keep} ({how}). Shadowed bone(s) \
             {} are folded into their parents (GTA VI needs unique names)",
            py_repr_str(&src.bones[keep].name), idx.len(), list_repr(idx), list_repr(&others)));
    }
    let worlds = worlds_any(&src.bones)?;
    let mut eff_parent = Vec::with_capacity(n);
    for b in &src.bones {
        let mut p = b.parent;
        while p >= 0 && shadowed.contains(&(p as usize)) {
            p = src.bones[p as usize].parent;
        }
        eff_parent.push(p);
    }
    let keep_idx: Vec<usize> = (0..n).filter(|i| !shadowed.contains(i)).collect();
    let mut new_of = vec![usize::MAX; n];
    for (k, &old) in keep_idx.iter().enumerate() {
        new_of[old] = k;
    }
    let pyidx = |i: i64| if i < 0 { (n as i64 + i) as usize } else { i as usize };
    let mut bones = Vec::with_capacity(keep_idx.len());
    for &old in &keep_idx {
        let mut b = src.bones[old].clone();
        if b.parent != eff_parent[old] {
            b.parent = eff_parent[old];
            reparent(&mut b, &worlds[pyidx(eff_parent[old])], &worlds[old])?;
            let mut r = Dict::new();
            r.set("from_shadowed", src.bones[pyidx(src.bones[old].parent)].name.clone());
            let mut ex = b.extras.clone();
            ex.set("reparented", Value::Dict(r));
            b.extras = ex;
            add(&mut report, "info", format!(
                "bone {} reparented out of shadowed bone to {} (bind world unchanged)",
                b.name, src.bones[pyidx(b.parent)].name));
        }
        b.parent = if b.parent < 0 { -1 } else { new_of[b.parent as usize] as i64 };
        bones.push(b);
    }
    let mut fold = vec![0usize; n];
    let mut worst = 0.0f64;
    for i in 0..n {
        if !shadowed.contains(&i) {
            fold[i] = new_of[i];
            continue;
        }
        let p = eff_parent[i];
        if p < 0 {
            return Err(format!("shadowed bone {} has no surviving ancestor", src.bones[i].name));
        }
        let p = p as usize;
        fold[i] = new_of[p];
        if let (Some(ib_s), Some(ib_p)) = (&src.bones[i].inverse_bind, &src.bones[p].inverse_bind) {
            let a = la::matmul4(&worlds[i], &m4_of_nd(ib_s));
            let c = la::matmul4(&worlds[p], &m4_of_nd(ib_p));
            for r in 0..3 {
                for k in 0..4 {
                    worst = worst.max((a[r][k] - c[r][k]).abs());
                }
            }
        }
    }
    if worst > 1e-4 {
        add(&mut report, "approximation", format!(
            "folded shadowed bones: rest skinning matrices differ from their parents' by up to {} (source inverse \
             binds not exact)", la::py_fmt_e(worst, 2)));
    }
    let mut extras = src.extras.clone();
    let mut sorted = shadowed.clone();
    sorted.sort();
    extras.set("folded_shadowed", Value::List(sorted.iter().map(|&x| Value::from(x)).collect()));
    Ok((Skeleton { bones, extras }, fold))
}

pub fn translate_skeleton(src: &Skeleton, joints: Option<&Value>, mut report: Option<&mut ConversionReport>)
                          -> Result<TranslatedSkeleton, String> {
    let mut local_report = ConversionReport::default();
    let rep: &mut ConversionReport = match report.as_deref_mut() {
        Some(r) => r,
        None => &mut local_report,
    };
    let (mut src, fold) = fold_shadowed_bones(src, Some(rep))?;
    // Strip stray ASCII controls after duplicate resolution so a damaged name
    // cannot silently fold into another bone. Derive all VI identifiers from
    // the cleaned name, keeping the original V tag for joint lookup.
    for (i, bone) in src.bones.iter_mut().enumerate() {
        if bone.name.bytes().any(|c| c.is_ascii_control()) {
            let original = bone.name.clone();
            bone.name.retain(|c| !c.is_ascii_control());
            rep.add("approximation", SUB, format!(
                "bone {i}: removed control characters from {original:?} -> {:?}", bone.name));
        }
        // VI name strings are printable ASCII; a lossy source name (e.g. a U+FFFD
        // replacement char) must not reach joaat/bone_tag as UTF-8.
        if bone.name.chars().any(|c| !c.is_ascii()) {
            let original = bone.name.clone();
            bone.name = bone.name.chars().map(|c| if c.is_ascii() { c } else { '?' }).collect();
            rep.add("approximation", SUB, format!(
                "bone {i}: replaced non-ASCII name characters from {original:?} -> {:?}", bone.name));
        }
    }
    resolve_tag_collisions(&mut src, rep);
    let mut tsk = translate_unique(&src, joints, rep)?;
    tsk.bone_remap = fold.iter().map(|&f| tsk.bone_remap[f]).collect();
    Ok(tsk)
}

/// Rename bones whose computed VI tag collides. The bone whose stored tag
/// already equals its computed tag is kept; every other member gets a `_N`
/// suffix so `translate_unique` can emit unique tags. `Bone.tag` is left
/// untouched because joint-limit lookup still keys off the source tag.
fn resolve_tag_collisions(src: &mut Skeleton, report: &mut ConversionReport) {
    use std::collections::{BTreeSet, HashSet};
    let computed: Vec<u32> = src.bones.iter()
        .map(|b| if b.parent < 0 { 0 } else { bone_tag(&b.name) })
        .collect();
    let mut groups: Vec<(u32, Vec<usize>)> = Vec::new();
    for (i, &tag) in computed.iter().enumerate() {
        match groups.iter_mut().find(|(t, _)| *t == tag) {
            Some((_, idx)) => idx.push(i),
            None => groups.push((tag, vec![i])),
        }
    }
    let mut used_tags: BTreeSet<u32> = computed.iter().copied().collect();
    let mut used_names: HashSet<String> = src.bones.iter().map(|b| b.name.to_lowercase()).collect();
    for (tag, idx) in groups.iter().filter(|g| g.1.len() > 1) {
        // Same-name groups (created by sanitization) keep translate_unique's collision
        // error; only distinct names that happen to hash equal are renamed here.
        let names: Vec<String> = idx.iter().map(|&i| src.bones[i].name.to_lowercase()).collect();
        if names.iter().enumerate().any(|(a, n)| names[..a].contains(n)) {
            continue;
        }
        let keeper = idx.iter().copied()
            .find(|&i| src.bones[i].tag as u32 == computed[i])
            .unwrap_or(idx[0]);
        let keeper_name = src.bones[keeper].name.clone();
        for &i in idx {
            if i == keeper {
                continue;
            }
            let original = src.bones[i].name.clone();
            let found = (1..=64u32)
                .map(|n| format!("{original}_{n}"))
                .map(|cand| { let t = bone_tag(&cand); (cand, t) })
                .find(|(cand, t)| !used_names.contains(&cand.to_lowercase()) && !used_tags.contains(t));
            if let Some((cand, new_tag)) = found {
                used_names.insert(cand.to_lowercase());
                used_tags.insert(new_tag);
                src.bones[i].name = cand.clone();
                report.add("approximation", SUB, format!(
                    "bone {original} collides with {keeper_name} on ElfHash tag {tag}; renamed to {cand} \
                     (tag {new_tag})"));
            }
        }
    }
}

#[test]
fn bone_controls_are_removed_before_hashing_and_collisions_still_fail() {
    let bone = |name: &str, parent| crate::ir::Bone {
        name: name.into(), parent,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let mut src = Skeleton { bones: vec![bone("root", -1), bone("part\x1f_a", 0)], ..Default::default() };
    let out = translate_skeleton(&src, None, None).unwrap();
    assert_eq!(out.skeleton.bones[1].name, "part_a");
    assert_eq!(out.skeleton.bones[1].tag, bone_tag("part_a") as i64);
    src.bones.push(bone("part_a", 0));
    assert!(translate_skeleton(&src, None, None).unwrap_err().contains("tags collide"));
}

#[cfg(test)]
fn named_bone(name: &str, parent: i64) -> crate::ir::Bone {
    crate::ir::Bone {
        name: name.into(),
        parent,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    }
}

#[test]
fn non_ascii_bone_names_are_replaced_before_hashing() {
    let src = Skeleton {
        bones: vec![named_bone("chassis", -1), named_bone("Cr\u{FFFD}ditos : SM 3D", 0)],
        ..Default::default()
    };
    let mut report = ConversionReport::default();
    let out = translate_skeleton(&src, None, Some(&mut report)).unwrap();
    let b = &out.skeleton.bones[1];
    assert_eq!(b.name, "Cr?ditos : SM 3D");
    assert!(b.name.bytes().all(|c| (0x20..=0x7E).contains(&c)));
    assert_eq!(b.name_hash, joaat(&b.name) as i64);
    assert_eq!(b.tag, bone_tag(&b.name) as i64);
    assert!(report.items.iter().any(|i| i.message.contains("non-ASCII")));
}

#[test]
fn non_ascii_only_name_becomes_question_mark() {
    let src = Skeleton { bones: vec![named_bone("root", -1), named_bone("\u{e9}", 0)], ..Default::default() };
    let out = translate_skeleton(&src, None, None).unwrap();
    let b = &out.skeleton.bones[1];
    assert_eq!(b.name, "?");
    assert_eq!(b.name_hash, joaat("?") as i64);
    assert_eq!(b.tag, bone_tag("?") as i64);
}

#[test]
fn non_ascii_names_that_collide_after_sanitizing_fail() {
    let src = Skeleton {
        bones: vec![named_bone("root", -1), named_bone("part_\u{e9}", 0), named_bone("part_?", 0)],
        ..Default::default()
    };
    assert!(translate_skeleton(&src, None, None).unwrap_err().contains("tags collide"));
}

#[test]
fn collision_keeps_the_standard_bone_and_renames_the_custom_one() {
    let bone = |name: &str, parent: i64, tag: i64| crate::ir::Bone {
        name: name.into(), parent, tag,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let src = Skeleton { bones: vec![
        bone("chassis", -1, 0),
        bone("extra_10", 0, 0x74AC),
        bone("headlight_r", 0, bone_tag("headlight_r") as i64),
    ], ..Default::default() };
    let mut report = ConversionReport::default();
    let out = translate_skeleton(&src, None, Some(&mut report)).unwrap();
    let headlight = out.skeleton.bones.iter().find(|b| b.name == "headlight_r").unwrap();
    assert_eq!(headlight.tag, bone_tag("headlight_r") as i64);
    let renamed = out.skeleton.bones.iter().find(|b| b.name.starts_with("extra_10_")).unwrap();
    assert_eq!(renamed.tag, bone_tag(&renamed.name) as i64);
    assert_eq!(renamed.name_hash, joaat(&renamed.name) as i64);
    let tags: Vec<i64> = out.skeleton.bones.iter().map(|b| b.tag).collect();
    let unique: std::collections::BTreeSet<i64> = tags.iter().copied().collect();
    assert_eq!(unique.len(), tags.len());
    assert!(report.items.iter().any(|i| i.message.contains("extra_10") && i.message.contains("collides")));
}

#[test]
fn collision_without_a_conforming_peer_renames_the_later_bone() {
    let bone = |name: &str, parent: i64, tag: i64| crate::ir::Bone {
        name: name.into(), parent, tag,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let collision = bone_tag("headlight_r") as i64;
    let src = Skeleton { bones: vec![
        bone("chassis", -1, 0),
        bone("headlight_r", 0, collision),
        bone("extra_10", 0, collision),
    ], ..Default::default() };
    let out = translate_skeleton(&src, None, None).unwrap();
    assert!(out.skeleton.bones.iter().any(|b| b.name == "headlight_r"));
    assert!(out.skeleton.bones.iter().any(|b| b.name.starts_with("extra_10_")));
}

#[test]
fn collision_without_a_conforming_member_keeps_the_first_bone() {
    let bone = |name: &str, parent: i64, tag: i64| crate::ir::Bone {
        name: name.into(), parent, tag,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let src = Skeleton { bones: vec![
        bone("chassis", -1, 0),
        bone("extra_10", 0, 0x1111),
        bone("headlight_r", 0, 0x2222),
    ], ..Default::default() };
    let mut report = ConversionReport::default();
    let out = translate_skeleton(&src, None, Some(&mut report)).unwrap();
    assert!(out.skeleton.bones.iter().any(|b| b.name == "extra_10"));
    let renamed = out.skeleton.bones.iter().find(|b| b.name.starts_with("headlight_r_")).unwrap();
    assert_eq!(renamed.tag, bone_tag(&renamed.name) as i64);
    assert_eq!(renamed.name_hash, joaat(&renamed.name) as i64);
    let tags: Vec<i64> = out.skeleton.bones.iter().map(|b| b.tag).collect();
    let unique: std::collections::BTreeSet<i64> = tags.iter().copied().collect();
    assert_eq!(unique.len(), tags.len());
    assert!(report.items.iter().any(|i| i.message.contains("headlight_r")
        && i.message.contains("extra_10") && i.message.contains("collides")));
}

#[test]
fn suffix_skips_existing_names_and_tags() {
    let bone = |name: &str, parent: i64, tag: i64| crate::ir::Bone {
        name: name.into(), parent, tag,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let src = Skeleton { bones: vec![
        bone("chassis", -1, 0),
        bone("extra_10", 0, 0x74AC),
        bone("headlight_r", 0, bone_tag("headlight_r") as i64),
        bone("extra_10_1", 0, bone_tag("extra_10_1") as i64),
    ], ..Default::default() };
    let out = translate_skeleton(&src, None, None).unwrap();
    assert!(out.skeleton.bones.iter().any(|b| b.name == "extra_10_1"));
    assert!(out.skeleton.bones.iter().any(|b| b.name == "extra_10_2"));
    let tags: Vec<i64> = out.skeleton.bones.iter().map(|b| b.tag).collect();
    let unique: std::collections::BTreeSet<i64> = tags.iter().copied().collect();
    assert_eq!(unique.len(), tags.len());
}

#[test]
fn non_colliding_names_are_unchanged() {
    let src = Skeleton { bones: vec![
        named_bone("chassis", -1),
        named_bone("headlight_r", 0),
        named_bone("extra_9", 0),
    ], ..Default::default() };
    let mut report = ConversionReport::default();
    let out = translate_skeleton(&src, None, Some(&mut report)).unwrap();
    let names: Vec<&str> = out.skeleton.bones.iter().map(|b| b.name.as_str()).collect();
    assert_eq!(names, ["chassis", "headlight_r", "extra_9"]);
    assert!(!report.items.iter().any(|i| i.message.contains("collides")));
}

fn translate_unique(src: &Skeleton, joints: Option<&Value>, report: &mut ConversionReport)
                    -> Result<TranslatedSkeleton, String> {
    let n = src.bones.len();
    if n == 0 {
        return Err("source skeleton has no bones".into());
    }
    let parents: Vec<i64> = src.bones.iter().map(|b| b.parent).collect();
    let order = preorder(&parents)?;
    if order != (0..n).collect::<Vec<_>>() {
        report.add("info", SUB, "source bones were not in pre-order; reordered (remap table provided)");
    }
    let mut remap = vec![0usize; n];
    for (new, &old) in order.iter().enumerate() {
        remap[old] = new;
    }
    // joint limits keyed by tag (GTA V)
    let mut limits_by_tag: Vec<(i64, Value)> = Vec::new();
    if let Some(j) = joints.filter(|j| !j.is_none() && !matches!(j, Value::Dict(d) if d.is_empty())) {
        if let Some(rl) = j.get("rotation_limits").and_then(|v| v.as_seq()) {
            for r in rl {
                let id = r.at("bone_id").as_int().unwrap() as i64;
                match limits_by_tag.iter_mut().find(|(t, _)| *t == id) {
                    Some(s) => s.1 = r.clone(),
                    None => limits_by_tag.push((id, r.clone())),
                }
            }
        }
        if let Some(tl) = j.get("translation_limits").and_then(|v| v.as_seq()) {
            if !tl.is_empty() {
                report.add("unsupported", SUB, format!(
                    "{} GTA V joint translation limits dropped: no GTA VI sample carries translation limits, layout \
                     unknown", tl.len()));
            }
        }
    }
    for b in &src.bones {
        if b.extras.get("derived").and_then(|d| d.get("role")).and_then(Value::as_str) == Some("door_droop")
            && !limits_by_tag.iter().any(|(tag, _)| *tag == b.tag)
        {
            // All three native front-door references allow five degrees about X.
            let mut limit = Dict::new();
            limit.set("min", Value::Nd(NdArray::from_f32(vec![3], &[0.0; 3])));
            limit.set("max", Value::Nd(NdArray::from_f32(vec![3], &[5f32.to_radians(), 0.0, 0.0])));
            limits_by_tag.push((b.tag, Value::Dict(limit)));
        }
    }
    let lim_of = |tag: i64| limits_by_tag.iter().find(|(t, _)| *t == tag).map(|(_, v)| v);
    let mut tags_seen: Vec<(i64, String)> = Vec::new();
    let mut bones: Vec<ViBone> = Vec::with_capacity(n);
    for (new, &old) in order.iter().enumerate() {
        let b = &src.bones[old];
        if b.name.is_empty() {
            return Err(format!("bone {old} has no name; VI needs names (hash, tag, trie)"));
        }
        let tag = if new == 0 && b.parent < 0 { 0 } else { bone_tag(&b.name) as i64 };
        if b.tag != tag {
            report.add("approximation", SUB,
                       format!("bone {}: source tag {} != ElfHash tag {tag}; using {tag}", b.name, b.tag));
        }
        if new != 0 {
            if let Some((_, other)) = tags_seen.iter().find(|(t, _)| *t == tag) {
                return Err(format!("bone tags collide: {} and {other}", b.name));
            }
        }
        match tags_seen.iter_mut().find(|(t, _)| *t == tag) {
            Some(s) => s.1 = b.name.clone(),
            None => tags_seen.push((tag, b.name.clone())),
        }
        let lim = lim_of(b.tag);
        let has_kids = parents.iter().any(|&p| p == old as i64);
        let mut low = b.flags & 0xFFFF;
        if low & !0x1FFF != 0 {
            report.add("unsupported", SUB, format!(
                "bone {}: source flag bits {:#x} have no VI meaning; dropped", b.name, low & !0x1FFF));
            low &= 0x1FFF;
        }
        low = (low & !FLAG_HAS_CHILDREN) | if has_kids { FLAG_HAS_CHILDREN } else { 0 };
        if (low & FLAG_LIMIT_ROTATION != 0) != lim.is_some() {
            report.add("approximation", SUB,
                       format!("bone {}: LimitRotation flag set to match the joint limits", b.name));
            low = (low & !FLAG_LIMIT_ROTATION) | if lim.is_some() { FLAG_LIMIT_ROTATION } else { 0 };
        }
        let flags = low | FLAGS_VI_CONSTANT | if is_driven_bone(&b.name, lim.is_some()) { FLAG_VI_DRIVEN } else { 0 };
        let f32_of = |a: &NdArray| -> Vec<f32> { a.as_f64_vec().iter().map(|&x| x as f32).collect() };
        let (r, t, s) = (f32_of(&b.rotation), f32_of(&b.translation), f32_of(&b.scale));
        let mut vb = ViBone::new(
            &b.name,
            joaat(&b.name) as i64,
            tag,
            if b.parent < 0 { -1 } else { remap[b.parent as usize] as i64 },
            [r[0], r[1], r[2], r[3]],
            [t[0], t[1], t[2]],
            [s[0], s[1], s[2]],
            flags,
        );
        vb.mirror = new as i64;
        bones.push(vb);
    }
    let (nxt, end) = sibling_links(&bones.iter().map(|b| b.parent).collect::<Vec<_>>());
    let worlds = bind_worlds(&bones)?;
    let mut worst = 0.0f64;
    for i in 0..n {
        bones[i].next_sibling = nxt[i];
        bones[i].subtree_end = end[i];
        let computed = la::try_inv4(&worlds[i])?;
        let srcb = &src.bones[order[i]];
        if let Some(ibn) = &srcb.inverse_bind {
            let mut ib: M4 = m4_of_nd(ibn);
            ib[3] = [0.0, 0.0, 0.0, 1.0];
            for r in 0..4 {
                for c in 0..4 {
                    worst = worst.max((ib[r][c] - computed[r][c]).abs());
                }
            }
            bones[i].inverse_bind = Some(ib);
        } else {
            bones[i].inverse_bind = Some(computed);
            report.add("info", SUB, format!(
                "bone {}: inverse bind derived from the bind pose (source had none)", bones[i].name));
        }
    }
    if worst > 1e-3 {
        report.add("approximation", SUB,
                   format!("source inverse binds deviate from the bind pose by up to {}", la::py_fmt_e(worst, 2)));
    }
    let cap = tag_capacity_for(n);
    let (s0, _s1, s2) = signatures(&bones);
    report.add("unsupported", SUB, "skeleton signature +0x64 (non-chiral?) algorithm unknown; written as 0");
    report.add("info", SUB, "skeleton +0x50 object (UN) omitted; the native base fragment banshee.#ft has none");
    let tag_map = build_tag_map(&bones, cap)?;
    let name_trie = build_name_trie(&bones.iter().map(|b| b.name.clone()).collect::<Vec<_>>())?;
    let sk = ViSkeleton {
        bones,
        tag_capacity: cap,
        signatures: (s0, Some(0), s2),
        tag_map,
        name_trie,
        header_raw: vec![],
        unk_50_present: false,
    };
    let mut jl: Vec<JointLimit> = Vec::new();
    for (tag, r) in &limits_by_tag {
        let nm = match tags_seen.iter().find(|(t, _)| t == tag) {
            Some((_, nm)) => nm.clone(),
            None => {
                report.add("error", SUB,
                           format!("joint limit names bone tag {tag} which the skeleton lacks; dropped"));
                continue;
            }
        };
        let raw = r.get("raw").and_then(|x| x.as_bytes()).map(|b| b.to_vec()).unwrap_or_default();
        let mn = f64s(r.at("min"))?;
        let mx = f64s(r.at("max"))?;
        let mut extras = Dict::new();
        extras.set("gta5_raw", r.get("raw").cloned().unwrap_or(Value::Bytes(vec![])));
        jl.push(JointLimit {
            bone_hash: joaat(&nm) as i64,
            min: [mn[0] as f32, mn[1] as f32, mn[2] as f32],
            max: [mx[0] as f32, mx[1] as f32, mx[2] as f32],
            source_tag: Some(*tag),
            extras,
        });
        if raw.len() == 0xC0 {
            let ok = raw[0x74..0xBC].chunks_exact(4).all(|c| {
                let v = f32::from_le_bytes(c.try_into().unwrap()).abs() as f64;
                la::isclose(v, std::f64::consts::PI, 1e-5)
            });
            if !ok {
                report.add("approximation", SUB, format!(
                    "joint limit {nm}: GTA V twist/swing limits beyond min/max are not representable in GTA VI and \
                     were dropped"));
            }
        }
    }
    let hashes: Vec<i64> = sk.bones.iter().map(|b| b.name_hash).collect();
    jl.sort_by_key(|j| hashes.iter().position(|&h| h == j.bone_hash).unwrap_or(usize::MAX));
    Ok(TranslatedSkeleton { skeleton: sk, joint_limits: jl, bone_remap: remap })
}

// ------------------------------------------------------------------------------------------- serialization
/// Minimal CPU image builder with relocations (offsets of pointer slots).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Image {
    pub buf: Vec<u8>,
    pub base: u64,
    pub relocs: Vec<usize>,
}
impl NotByte for Image {}

impl Image {
    pub fn new(base: u64) -> Image {
        Image { buf: Vec::new(), base, relocs: Vec::new() }
    }
    pub fn alloc(&mut self, n: usize, align: usize) -> usize {
        while self.buf.len() % align != 0 {
            self.buf.push(0);
        }
        let o = self.buf.len();
        self.buf.resize(o + n, 0);
        o
    }
    pub fn put_ptr(&mut self, at: usize, target: Option<usize>) {
        let v = match target {
            Some(t) => CPU_BASE + self.base + t as u64,
            None => 0,
        };
        self.buf[at..at + 8].copy_from_slice(&v.to_le_bytes());
        if target.is_some() {
            self.relocs.push(at);
        }
    }
    pub fn put(&mut self, at: usize, bytes: &[u8]) {
        self.buf[at..at + bytes.len()].copy_from_slice(bytes);
    }
}

impl ToValue for Image {
    fn to_value(&self) -> Value {
        let mut d = Dict::new();
        d.set("buf", Value::Bytes(self.buf.clone()));
        d.set("base", self.base);
        d.set("relocs", Value::List(self.relocs.iter().map(|&r| Value::from(r)).collect()));
        Value::Obj(Box::new(Obj { class: "Image".into(), fields: d }))
    }
}

fn le32f(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

/// Lay out a ViSkeleton as GTA VI bytes. Returns (image, skeleton offset).
pub fn serialize_skeleton(sk: &ViSkeleton, img: Option<Image>) -> (Image, usize) {
    let mut img = img.unwrap_or_default();
    let n = sk.bones.len();
    let at = img.alloc(0x80, 16);
    let tm = img.alloc(8 * sk.tag_capacity as usize, 16);
    for (k, &(key, v)) in sk.tag_map.iter().enumerate() {
        img.put(tm + 8 * k, &key.to_le_bytes());
        img.put(tm + 8 * k + 4, &v.to_le_bytes());
    }
    let ck = img.alloc(0x10 + 0x50 * n, 16);
    img.put(ck, &(n as u64).to_le_bytes());
    img.put(ck + 8, &0u64.to_le_bytes());
    let bo = ck + 0x10;
    let ib = img.alloc(0x40 * n, 16);
    let lt = img.alloc(0x40 * n, 16);
    let pa = img.alloc(2 * n, 16);
    let nt = img.alloc(sk.name_trie.len(), 16);
    img.put(nt, &sk.name_trie);
    for (i, b) in sk.bones.iter().enumerate() {
        let nb = b.name.as_bytes();
        let nm = img.alloc(nb.len() + 1, 1);
        img.put(nm, nb);
        let r = bo + 0x50 * i;
        let mut rec = le32f(&b.rotation);
        rec.extend(le32f(&b.translation));
        rec.extend((b.name_hash as u32).to_le_bytes());
        rec.extend(le32f(&b.scale));
        rec.extend((b.attach_hash as u32).to_le_bytes());
        img.put(r, &rec);
        img.put_ptr(r + 0x30, Some(nm));
        let mut tail = (b.flags as u32).to_le_bytes().to_vec();
        tail.extend((b.next_sibling as i16).to_le_bytes());
        tail.extend((b.parent as i16).to_le_bytes());
        tail.extend((i as u16).to_le_bytes());
        tail.extend((b.tag as u16).to_le_bytes());
        tail.extend((b.mirror as u16).to_le_bytes());
        tail.extend((b.subtree_end as u16).to_le_bytes());
        img.put(r + 0x40, &tail);
        img.put(ib + 0x40 * i, &encode_inverse(b.inverse_bind.as_ref().unwrap_or(&la::EYE4)));
        img.put(lt + 0x40 * i, &encode_local(b));
        img.put(pa + 2 * i, &(b.parent as i16).to_le_bytes());
    }
    img.put(at + 0x10, &1u32.to_le_bytes());
    img.put(at + 0x18, &(sk.tag_capacity as u32).to_le_bytes());
    img.put(at + 0x1C, &(2 * n as u32).to_le_bytes());
    for (off, tgt) in [(0x20, tm), (0x28, bo), (0x30, ib), (0x38, lt), (0x40, pa), (0x48, nt)] {
        img.put_ptr(at + off, Some(tgt));
    }
    let mut h = Vec::new();
    h.extend((sk.signatures.0 as u32).to_le_bytes());
    h.extend((sk.signatures.1.unwrap_or(0) as u32).to_le_bytes());
    h.extend((sk.signatures.2 as u32).to_le_bytes());
    h.extend((n as u16).to_le_bytes());
    for c in pose_counts(&sk.bones) {
        h.extend((c as u16).to_le_bytes());
    }
    img.put(at + 0x60, &h);
    (img, at)
}

/// Size of the drawable +0x90 joint-limit header.
pub const JOINT_LIMITS_HEAD: usize = 0x70;

pub fn serialize_joint_limits(limits: &[JointLimit], img: Option<Image>) -> (Image, Option<usize>) {
    let mut img = img.unwrap_or_default();
    if limits.is_empty() {
        return (img, None);
    }
    let h = img.alloc(JOINT_LIMITS_HEAD, 16);
    let e = img.alloc(0x30 * limits.len(), 16);
    let pi = std::f64::consts::PI as f32;
    for (k, j) in limits.iter().enumerate() {
        let mut rec = le32f(&j.min);
        rec.extend((-pi).to_le_bytes());
        rec.extend(le32f(&j.max));
        rec.extend(pi.to_le_bytes());
        rec.extend((j.bone_hash as u32).to_le_bytes());
        img.put(e + 0x30 * k, &rec);
    }
    img.put(h + 0x10, &1u32.to_le_bytes());
    img.put(h + 0x28, &(limits.len() as u32).to_le_bytes());
    img.put(h + 0x2C, &(limits.len() as u32).to_le_bytes());
    img.put_ptr(h + 0x30, Some(e));
    (img, Some(h))
}

/// Independent reader of the VI joints block (drawable +0x90).
pub fn read_joint_limits(cpu: &[u8], at: usize) -> Result<Vec<JointLimit>, String> {
    let u32_at = |o: usize| u32::from_le_bytes(cpu[o..o + 4].try_into().unwrap());
    let f32_at = |o: usize| f32::from_le_bytes(cpu[o..o + 4].try_into().unwrap());
    let cnt = u32_at(at + 0x28) as usize;
    let cnt2 = u32_at(at + 0x2C) as usize;
    if cnt != cnt2 || cnt > 1024 || u32_at(at + 0x10) != 1 {
        return Err("joints header does not hold the measured words".into());
    }
    let p = (u64::from_le_bytes(cpu[at + 0x30..at + 0x38].try_into().unwrap()) - CPU_BASE) as usize;
    let mut out = Vec::new();
    for k in 0..cnt {
        let o = p + 0x30 * k;
        let mn = [0, 1, 2, 3].map(|i| f32_at(o + 4 * i));
        let mx = [0, 1, 2, 3].map(|i| f32_at(o + 0x10 + 4 * i));
        let h = u32_at(o + 0x20);
        let z = [u32_at(o + 0x24), u32_at(o + 0x28), u32_at(o + 0x2C)];
        if (mn[3] as f64 + std::f64::consts::PI).abs() > 1e-5
            || (mx[3] as f64 - std::f64::consts::PI).abs() > 1e-5
            || z != [0, 0, 0]
        {
            return Err("joint limit entry does not hold the measured w lanes / padding".into());
        }
        out.push(JointLimit {
            bone_hash: h as i64,
            min: [mn[0], mn[1], mn[2]],
            max: [mx[0], mx[1], mx[2]],
            source_tag: None,
            extras: Dict::new(),
        });
    }
    Ok(out)
}

