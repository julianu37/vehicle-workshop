# Bone Tag Collision Resolution (Gol G5 Pancadão) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Resolve computed bone-tag collisions before skeleton translation so the Gol G5 Pancadão (`blista`) converts, without ever renaming a standard conforming bone such as `headlight_r`.

**Architecture:** `translate_skeleton` already sanitizes bone names (controls, non-ASCII) before `translate_unique` recomputes each bone's tag (`bone_tag`). Add a pre-pass that groups the computed tags; for each collision, keep the bone whose stored source tag already equals its computed tag (a conforming standard bone) and rename the other bone with a `_1`, `_2`, … suffix until its computed tag and name are unique. Report the rename; `translate_unique` then hashes the final names and the validator's `tag_formula` holds.

**Tech Stack:** Rust 2021 (`rageconv` library/CLI), `cargo test`, Windows x64.

**Spec:** This document's Context and Requirements sections.

---

## Context

The Gol G5 Pancadão archive contains a `blista` add-on (`blista.yft`, `blista_hi.yft`, `blista.ytd`). Conversion aborts before writing any level:

```
rageconv: error: bone tags collide: headlight_r and extra_10
```

The skeleton has 68+ bones. `extra_10` is index 1, parented to `chassis`, and carries 61,806 rigidly bound vertices — it is the model's main body, not an optional extra. Its **stored** tag is `0x74AC`, but `bone_tag("extra_10")` is `0x2A5A`, the same computed tag as `headlight_r` (whose stored tag matches its computed `0x2A5A`). The mod author gave `extra_10` an explicit custom tag to avoid the collision in GTA V. `translate_unique` recomputes tags from names, sees the computed collision, and returns `bone tags collide`. All other bones in this model have stored tag == computed tag; this is the only collision.

Renaming `headlight_r` would break the standard lamp mapping. Renaming `extra_10` preserves the body geometry (palettes are remapped by bone index) and gives the output a formula-consistent tag, which the validator requires.

## Requirements

1. Before `translate_unique`, resolve groups of equal computed bone tags (root tag 0 excluded):
   - keep the first bone in source order whose stored tag equals its computed tag (the conforming standard bone);
   - if none is conforming, keep the first bone in the group;
   - rename every other bone in the group by appending `_1`, `_2`, … until the candidate name is unused and its computed tag is unused;
   - if no unique suffix is found within 64 attempts, leave the bones unchanged and let `translate_unique` report the collision.
2. The rename is reported as an `approximation` containing the old name, the keeper name, and the new name/tag.
3. The renamed bone keeps its source `tag` field (joint-limit lookup by source tag still works) while its output name/hash/tag come from the new name.
4. No collision means no change: printable, non-colliding models produce the same skeleton as today.
5. The real `blista` conversion passes validation on `_hi`, `_mid` and base, with no `skeleton.tag_formula` or collision errors; the exported skeleton has unique tags and the renamed bone is still present (its geometry palette index is unchanged).
6. Both test suites stay green; no new dependencies, no version bump, no app/package/VISE changes. Only `skeleton/translate.rs` production code changes, plus tests and `CLAUDE.md`.

## Review Focus

- A standard conforming bone must never be renamed when a non-conforming peer collides. Pinned by `collision_keeps_the_standard_bone_and_renames_the_custom_one` using the real Gol names/tags.
- Two bones that both conform (equal stored and computed tags) must still resolve by renaming the later one, not abort. Pinned by `collision_without_a_conforming_peer_renames_the_later_bone`.
- A suffix candidate must not collide with an existing bone name or any existing computed tag. Pinned by `suffix_skips_existing_names_and_tags`.
- The renamed bone's geometry and source-tag joint limits must still resolve. Pinned by the real `blista` conversion plus the existing joint-limit tests.
- Models without collisions must be byte-identical. Pinned by `non_colliding_names_are_unchanged` and the existing suite.

---

## Task 1: Resolve computed tag collisions

**Files:**
- Modify: `crates/rageconv/src/skeleton/translate.rs` (after the non-ASCII sanitization pass in `translate_skeleton`, before `translate_unique`)
- Test: inline `#[cfg(test)]` tests in `translate.rs`

**Interfaces:**
- Consumes: `translate_skeleton(src: &Skeleton, joints: Option<&Value>, report: Option<&mut ConversionReport>) -> Result<TranslatedSkeleton, String>`; `crate::hashes::bone_tag(&str) -> u32`; `crate::ir::Bone { name, tag, parent, .. }`.
- Produces: no public API; a private `resolve_tag_collisions(src: &mut Skeleton, report: &mut ConversionReport)` called after the name sanitization.

- [ ] **Step 1: Write the failing tests**

```rust
#[test]
fn collision_keeps_the_standard_bone_and_renames_the_custom_one() {
    let bone = |name: &str, parent, tag: i64| crate::ir::Bone {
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
    assert_eq!(renamed.name_hash, crate::hashes::joaat(&renamed.name) as i64);
    let tags: Vec<i64> = out.skeleton.bones.iter().map(|b| b.tag).collect();
    let unique: std::collections::BTreeSet<i64> = tags.iter().copied().collect();
    assert_eq!(unique.len(), tags.len());
    assert!(report.items.iter().any(|i| i.message.contains("extra_10") && i.message.contains("collides")));
}

#[test]
fn collision_without_a_conforming_peer_renames_the_later_bone() {
    // both stored tags equal the colliding computed tag; the later bone is renamed
}

#[test]
fn suffix_skips_existing_names_and_tags() {
    // an existing "extra_10_1" bone/name forces "extra_10_2" (or the next free)
}

#[test]
fn non_colliding_names_are_unchanged() {
    // chassis + headlight_r + extra_9 with unique tags: names unchanged
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `cargo test -p rageconv skeleton::translate`
Expected: FAIL — the translation still returns `bone tags collide: headlight_r and extra_10` (or the rename tests fail because nothing is renamed).

- [ ] **Step 3: Implement `resolve_tag_collisions`**

After the non-ASCII sanitization loop in `translate_skeleton`, compute `computed[i]` (`0` for a parentless root, else `bone_tag(&name)`), group indices by computed tag, and for every group with more than one member:
- choose the keeper: the first member (source order) whose `bones[i].tag as u32 == computed[i]`; if none, the first member;
- for each other member, search suffixes `_1`..`_64`: candidate = `format!("{}_{}", original_name, n)`; accept it when no bone name already equals it (case-insensitive) and `bone_tag(&candidate)` is not in the set of existing computed tags or already-assigned new tags;
- set the bone's `name` to the candidate, add the new tag to the used set, and add an `"approximation"` report item naming the old bone, the keeper, and the new name/tag;
- on no candidate, leave it and let `translate_unique` report the collision.

Do not mutate `Bone.tag` (the stored source tag is still used for joint-limit lookup); `translate_unique` derives the output hash/tag from the final name.

- [ ] **Step 4: Run the tests and the suite**

Run: `cargo test -p rageconv skeleton::translate` then `cargo test -p rageconv`
Expected: PASS, including the existing control/printable-name and joint-limit tests.

- [ ] **Step 5: Commit**

```bash
git add crates/rageconv/src/skeleton/translate.rs
git commit -m "fix(skeleton): resolve computed bone tag collisions by renaming"
```

---

## Task 2: Real Gol verification, portable build and docs

**Files:**
- Create: `crates/rageconv/tests/bone_tag_collision.rs`
- Modify: `CLAUDE.md` (skeleton footgun: computed tag collisions rename the non-conforming bone)
- Rebuild: portable `rageconv.exe`

**Interfaces:**
- Consumes: `rageconv::convert::pipeline::{convert_levels, ConvertOptions}` from Task 1.
- Produces: no API; end-to-end evidence.

- [ ] **Step 1: Add the ignored real-asset test**

```rust
#[test]
#[ignore = "set GOL_DIR to the extracted Gol G5 folder"]
fn gol_blista_converts_with_colliding_bone_tags() {
    let dir = std::path::PathBuf::from(std::env::var_os("GOL_DIR").unwrap());
    let sources = vec![
        dir.join("blista.yft").display().to_string(),
        dir.join("blista_hi.yft").display().to_string(),
    ];
    let ytd = vec![dir.join("blista.ytd").display().to_string()];
    let options = ConvertOptions {
        name: Some("blista_gta5".into()), textures: "embedded".into(),
        recover_physics: true, validate: true, ..Default::default()
    };
    let results = convert_levels(&sources, &ytd, false, &options).unwrap();
    assert!(!results.is_empty());
    for (_, result, _) in &results {
        assert!(result.validation.as_ref().is_some_and(|v| v.passed()));
        let bad: Vec<&str> = result.validation.as_ref().unwrap().issues.iter()
            .filter(|i| i.code == "skeleton.tag_formula" || i.code == "skeleton.name_hash")
            .map(|i| i.code.as_str()).collect();
        assert!(bad.is_empty(), "unexpected tag issues: {bad:?}");
    }
}
```

- [ ] **Step 2: Run the real test**

The extracted folder is `C:/Users/revenda33/Desktop/Vehicle Workshop/gol-asset` (`blista.yft`, `blista_hi.yft`, `blista.ytd`).

PowerShell: `$env:GOL_DIR="C:/Users/revenda33/Desktop/Vehicle Workshop/gol-asset"; cargo test -p rageconv gol_blista_converts_with_colliding_bone_tags -- --ignored --nocapture`
Expected: PASS; all levels `validation.passed()`. If a further validation issue appears, report it before changing anything else.

- [ ] **Step 3: Rebuild and replace the portable converter**

`cargo build --release -p rageconv`; copy `target/release/rageconv.exe` over the portable root's `rageconv.exe`; verify SHA-256 and `--help`. Run the installed converter on the Gol folder (both levels, `--ytd blista.ytd --name blista_gta5 --levels --textures embedded --recover-physics`) with `RAGECONV_ROOT` at the portable root; expected exit 0 and three `validation PASS` lines. Create a folder named `blista` with the three files, run the gallery, and confirm the preview renders the complete Gol (it already did; no visual change expected).

- [ ] **Step 4: Update `CLAUDE.md`**

In the skeleton footguns, note that computed `bone_tag` collisions are resolved before translation by renaming the non-conforming bone (`_1`… suffix); a conforming standard bone is kept, and the rename is reported as an approximation.

- [ ] **Step 5: Run full suites and commit**

Run: `cargo test -p rageconv` and `cargo test --manifest-path workshop/src-tauri/Cargo.toml`.
Expected: all green. Commit:

```bash
git add crates/rageconv/tests/bone_tag_collision.rs CLAUDE.md
git commit -m "test(rageconv): verify Gol bone tag collision; document the rename"
```

---

## Acceptance Checklist

- [ ] `headlight_r` keeps its name/tag; `extra_10` is renamed to a unique name and formula-consistent tag.
- [ ] The output skeleton has unique tags; `translate_unique` no longer errors.
- [ ] The renamed bone is still in the skeleton (geometry palette index unchanged) and the Gol renders the same body.
- [ ] The real Gol conversion passes validation on `_hi`, `_mid` and base with no `skeleton.tag_formula`/`skeleton.name_hash` issues.
- [ ] Non-colliding models produce identical skeletons; existing tests and suites green.
- [ ] Portable `rageconv.exe` rebuilt and replaced; no app/package/version/VISE changes.

## Known Limits

- The renamed bone's source name changes in the output (e.g. `extra_10` → `extra_10_1`); a tuning/extra selector that references the source bone by name would need the new name. The geometry and skinning are unaffected because palettes use bone indices.
- The source custom tag (`0x74AC` for `extra_10`) is not preserved; the output uses the formula tag of the renamed name, as the validator requires.
- Only computed `bone_tag` collisions are resolved; duplicate bone names are handled earlier by `fold_shadowed_bones`.
