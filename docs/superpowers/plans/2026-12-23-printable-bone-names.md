# Printable Bone Names (Saveiro) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Sanitize non-printable/non-ASCII bone names before the GTA VI skeleton is written, so the Saveiro G7 Cross (`felon2`) conversion passes validation instead of failing with `string.nonprintable`.

**Architecture:** The skeleton translator already removes ASCII control characters from bone names before hashing. Extend that pre-pass to replace any remaining non-ASCII character with `?`, then let the existing translator recompute the name hash (`joaat`) and bone tag (`bone_tag`) from the sanitized name. No new public API; conversion, preview and packaging are untouched.

**Tech Stack:** Rust 2021 (`rageconv` library/CLI), `cargo test`, Windows x64.

**Spec:** This document's Context and Requirements sections.

---

## Context

The Saveiro archive's `felon2_hi.yft`/`felon2.yft` contains a credits bone (index 60) named `Cr�ditos : SM 3D`; the name bytes are `43 72 EF BF BD 64 69 74 6F 73 …` (the UTF-8 replacement character `EF BF BD`). GTA VI name strings must be printable ASCII, so validation fails:

```
string.nonprintable          name string at V 0x15709 has non-printable bytes
skeleton.name_hash           joaat('Crýditos : SM 3D')=0xDB4AA7B2 != stored 0x6FBF6927
skeleton.tag_formula         tag 0x4FA1 != formula 0x1F5 for 'Crýditos : SM 3D'
```

`translate_skeleton` (`crates/rageconv/src/skeleton/translate.rs:360-370`) currently strips only `is_ascii_control()` characters. The `�` (U+FFFD) survives; `translate_unique` then hashes/encodes the non-ASCII name, producing the non-printable string and hash/tag mismatches. Sanitizing the name before hashing fixes all three issues at the source. A scan of the model found no other non-ASCII name among bones, shaders, params, textures, or the drawable/fragment.

## Requirements

1. After the existing control-character removal, replace every non-ASCII character in every bone name with `?` (`Cr�ditos : SM 3D` → `Cr?ditos : SM 3D`) and add a report note.
2. All output bone names contain only bytes 0x20..=0x7E; name hash and tag are derived from the sanitized name (already done by `translate_unique`).
3. The real Saveiro conversion passes validation on `_hi`, `_mid` and base and produces no `string.nonprintable`, `skeleton.name_hash` or `skeleton.tag_formula` issues.
4. Existing behavior is unchanged for printable names and for ASCII control characters (still removed, as today).
5. Rebuild and replace the portable `rageconv.exe`; no app/package/version/VISE changes.

## Global Constraints

- No new crate dependencies; no version bump (0.1.4).
- Outputs remain standard GTA VI 1.0.2.1 add-ons for VISE; package/registration/SDK/plugins unchanged.
- `cargo test -p rageconv` and `cargo test --manifest-path workshop/src-tauri/Cargo.toml` stay green.
- Real-asset tests are `#[ignore]` and env-gated; no binary fixtures committed.
- Only `crates/rageconv/src/skeleton/translate.rs` changes in production code (plus tests and `CLAUDE.md`).
- Complete/printable models must produce the same skeleton as before.

## Review Focus

- A name that becomes identical to another after `?` replacement must fail with the existing `bone tags collide` error, not silently merge. Pinned by a unit test.
- The credits bone's name hash/tag change but geometry palette indices and source-tag joint limits must still resolve; pinned by the real Saveiro conversion.
- Other non-ASCII name strings (shader params, textures, drawable/fragment names) would still fail validation; the real test scans all validation issues, not only the bone.
- ASCII control characters must still be removed (not replaced) so the existing test and names stay unchanged. Pinned by the existing control test.
- The sanitized name must never become empty: a name made only of non-ASCII becomes `?`, which is printable. Pinned by a unit test.

---

## Task 1: Sanitize non-ASCII bone names

**Files:**
- Modify: `crates/rageconv/src/skeleton/translate.rs:360-370`
- Test: inline `#[cfg(test)] mod tests` in `translate.rs`

**Interfaces:**
- Consumes: `translate_skeleton(src: &Skeleton, joints: Option<&Value>, report: Option<&mut ConversionReport>) -> Result<TranslatedSkeleton, String>`; the existing control-character pre-pass.
- Produces: no new API; sanitized `src.bones[i].name` before `translate_unique`, so `ViBone.name_hash = joaat(&name)` and `tag = bone_tag(&name)` use the printable name.

- [ ] **Step 1: Write the failing test**

```rust
#[test]
fn non_ascii_bone_names_are_replaced_before_hashing() {
    let bone = |name: &str, parent| crate::ir::Bone {
        name: name.into(), parent,
        translation: NdArray::from_f32(vec![3], &[0.; 3]),
        rotation: NdArray::from_f32(vec![4], &[0., 0., 0., 1.]),
        scale: NdArray::from_f32(vec![3], &[1.; 3]),
        ..Default::default()
    };
    let src = Skeleton {
        bones: vec![bone("chassis", -1), bone("Cr\u{FFFD}ditos : SM 3D", 0)],
        ..Default::default()
    };
    let mut report = ConversionReport::default();
    let out = translate_skeleton(&src, None, Some(&mut report)).unwrap();
    let b = &out.skeleton.bones[1];
    assert_eq!(b.name, "Cr?ditos : SM 3D");
    assert!(b.name.bytes().all(|c| (0x20..=0x7E).contains(&c)));
    assert_eq!(b.name_hash, crate::hashes::joaat(&b.name) as i64);
    assert_eq!(b.tag, crate::hashes::bone_tag(&b.name) as i64);
    assert!(report.items.iter().any(|i| i.message.contains("non-ASCII")));
}

#[test]
fn non_ascii_only_name_becomes_question_mark() {
    // bone named "é" (U+00E9) -> "?", printable, hash/tag from "?"
    // assert the output name "?", tag == bone_tag("?"), name_hash == joaat("?")
}

#[test]
fn non_ascii_names_that_collide_after_sanitizing_fail() {
    // bones "part_é" and "part_?" both sanitize to "part_?":
    // translate_skeleton returns Err containing "tags collide"
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `cargo test -p rageconv non_ascii_bone_names_are_replaced_before_hashing`
Expected: FAIL — the output name still contains U+FFFD / non-ASCII.

- [ ] **Step 3: Implement the replacement in `translate_skeleton`**

After the existing control-character loop, add a second pass over the same bones: if `bone.name.chars().any(|c| !c.is_ascii())`, clone the original for the report, replace every non-ASCII char with `'?'`, and add an `"approximation"` report item `bone {i}: replaced non-ASCII name characters from {original:?} -> {:?}`. Do not alter the control-character removal.

- [ ] **Step 4: Run the tests and the suite**

Run: `cargo test -p rageconv skeleton::translate` then `cargo test -p rageconv`
Expected: PASS; the existing `bone_controls_are_removed_before_hashing_and_collisions_still_fail` still passes.

- [ ] **Step 5: Commit**

```bash
git add crates/rageconv/src/skeleton/translate.rs
git commit -m "fix(skeleton): replace non-ASCII bone names before hashing"
```

---

## Task 2: Real Saveiro verification, portable build and docs

**Files:**
- Create: `crates/rageconv/tests/printable_names.rs`
- Modify: `CLAUDE.md` (skeleton footgun: non-ASCII names are replaced; only printable ASCII reaches GTA VI)
- Rebuild: portable `rageconv.exe`

**Interfaces:**
- Consumes: `rageconv::convert::pipeline::{convert_levels, ConvertOptions}` from Task 1's sanitized translator.
- Produces: no API; end-to-end evidence.

- [ ] **Step 1: Add the ignored real-asset test**

```rust
#[test]
#[ignore = "set SAVEIRO_DIR to the extracted G7 CROSS folder"]
fn saveiro_converts_with_printable_bone_names() {
    let dir = std::path::PathBuf::from(std::env::var_os("SAVEIRO_DIR").unwrap());
    let sources = vec![
        dir.join("felon2.yft").display().to_string(),
        dir.join("felon2_hi.yft").display().to_string(),
    ];
    let ytd = vec![dir.join("felon2.ytd").display().to_string()];
    let options = ConvertOptions {
        name: Some("felon2_gta5".into()), textures: "embedded".into(),
        recover_physics: true, validate: true, ..Default::default()
    };
    let results = convert_levels(&sources, &ytd, false, &options).unwrap();
    assert!(!results.is_empty());
    for (_, result, _) in &results {
        assert!(result.validation.as_ref().is_some_and(|v| v.passed()));
        let bad: Vec<&str> = result.validation.as_ref().unwrap().issues.iter()
            .filter(|i| i.code == "string.nonprintable"
                || i.code == "skeleton.name_hash"
                || i.code == "skeleton.tag_formula")
            .map(|i| i.code.as_str()).collect();
        assert!(bad.is_empty(), "unexpected name issues: {bad:?}");
    }
}
```

- [ ] **Step 2: Run the real test and watch it pass**

The extracted folder is `C:/Users/revenda33/Desktop/Vehicle Workshop/saveiro-asset/G7 CROSS` (contains `felon2.yft`, `felon2_hi.yft`, `felon2.ytd`).

PowerShell: `$env:SAVEIRO_DIR="C:/Users/revenda33/Desktop/Vehicle Workshop/saveiro-asset/G7 CROSS"; cargo test -p rageconv saveiro_converts_with_printable_bone_names -- --ignored --nocapture`
Expected: PASS; all levels `validation.passed()`.

- [ ] **Step 3: Rebuild and replace the portable converter**

`cargo build --release -p rageconv`; copy `source/target/release/rageconv.exe` over `C:\Users\revenda33\Desktop\Vehicle Workshop\rageconv.exe`; verify SHA-256 equality and `rageconv.exe --help`. Run the portable converter on the extracted Saveiro (same arguments as the app: both levels, `--ytd`, `--name felon2_gta5 --levels --textures embedded --recover-physics`) with `RAGECONV_ROOT` at the portable root; expected exit 0 and three `validation PASS` lines. Run the gallery on a folder named `felon2` containing the three files and confirm the preview renders the complete pickup (the preview already worked; no visual change expected).

- [ ] **Step 4: Update `CLAUDE.md`**

In the skeleton footgun/conventions area, note that bone names are sanitized to printable ASCII: ASCII controls are removed and remaining non-ASCII characters are replaced with `?` before hashing, because GTA VI name strings must be printable.

- [ ] **Step 5: Run full suites and commit**

Run: `cargo test -p rageconv` and `cargo test --manifest-path workshop/src-tauri/Cargo.toml`.
Expected: all green. Commit:

```bash
git add crates/rageconv/tests/printable_names.rs CLAUDE.md
git commit -m "test(rageconv): verify Saveiro printable bone names; document sanitization"
```

---

## Acceptance Checklist

- [ ] A bone named with U+FFFD (or any non-ASCII char) is written as `?`; all output names are printable ASCII.
- [ ] Name hash and tag are recomputed from the sanitized name and match the validator's formulas.
- [ ] ASCII control characters are still removed (existing test unchanged).
- [ ] A name made only of non-ASCII becomes `?`, never empty.
- [ ] The real Saveiro conversion passes validation on `_hi`, `_mid` and base, with no `string.nonprintable`, `skeleton.name_hash` or `skeleton.tag_formula` issues.
- [ ] Existing conversions produce identical skeleton output for printable names.
- [ ] Both test suites green; portable `rageconv.exe` rebuilt and replaced; no app/package/version/VISE changes.

## Known Limits

- Any non-ASCII character is replaced with `?`; no transliteration (e.g. `é`→`?`, not `e`). The credits watermark stays recognizable but is not accent-correct.
- Two names that differ only in non-ASCII characters sanitize to the same string and are rejected by the existing tag-collision check; the conversion reports the collision instead of silently merging.
- Only bone names are sanitized here. The Saveiro scan found no non-ASCII shader, param, texture, drawable or fragment names; a future model with such a name would still need a separate fix.
