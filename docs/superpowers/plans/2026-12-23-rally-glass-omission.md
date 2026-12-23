# Low-LOD Glass Omission Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Convert the Gol G5 Rally (`blista2`) without aborting when its lowest exported LOD has no glass draw.

**Architecture:** `physics_stage` already maps recovered glass records to a draw in the exported level. When the level has no exterior `vehicle_vehglass` draw at all, omit `vehicle_glass_raw` for that level and report it, matching the existing non-recovered ambiguous-glass path. A level that does contain glass draws but cannot resolve a pane still fails, so real damage maps are never silently dropped.

**Tech Stack:** Rust, `crates/rageconv`, GTA V YFT/IR, existing `window_collision::remap_glass`.

**Spec:** No separate spec; the diagnosis in this plan is the authority. Root cause: Gol G5 Rally `blista2.yft` has body/glass only in LOD0. The base VI level is planned from the last present LOD (LOD3, a 64-vertex tire), so `pane_draw` finds zero geometries on the recovered pane bone. The asset's `recovered_glass_raw` makes this fatal today; other low-LOD-only assets already omit glass with a report item.

## Global Constraints

- No changes to VISE SDK/plugins, package layout, registration, handling, or launcher paths.
- No new dependencies.
- Production change stays in `crates/rageconv/src/gta6/from_v.rs`.
- Tests run on Windows with the local toolchain; real-asset tests stay `#[ignore]`d behind an env var.
- Do not execute code from extracted mod folders; pass paths as arguments only.

## Review Focus

- A level with glass draws but an ambiguous pane must still return the existing error.
- A level with no exterior glass draw must convert, omit `vehicle_glass_raw`, and add exactly one `unsupported` report item.
- The `_hi` level must keep its recovered glass block.
- Error text and report text must remain distinguishable.

---

### Task 1: Omit glass when the exported LOD has no glass draw

**Files:**
- Modify: `crates/rageconv/src/gta6/from_v.rs` (`pane_draw` tests module around line 1081; glass block around line 1234)
- Create: `crates/rageconv/tests/rally_glass_levels.rs`

**Interfaces:**
- Produces: `fn has_exterior_glass_draw(geos: &[Geometry], shaders: &[Shader]) -> bool` (private, same module).
- Consumes: existing `pane_draw`, `window_collision::remap_glass`, `ConversionReport`.

- [ ] **Step 1: Write the failing unit test**

In the `from_v.rs` test module next to `recovered_glass_distinguishes_inner_skin_from_breakable_pane`:

```rust
#[test]
fn level_without_exterior_glass_draw_is_recognized() {
    let mut exterior = Shader { name_hash: 0xfa9cc069, ..Default::default() };
    exterior.extras.set("v_shader", "vehicle_vehglass");
    let mut inner = Shader { name_hash: 0xfa9cc069, ..Default::default() };
    inner.extras.set("v_shader", "vehicle_vehglass_inner");
    let geos = [0, 1].map(|shader_index| Geometry {
        shader_index,
        ..Default::default()
    });
    let shaders = [inner, exterior];
    assert!(has_exterior_glass_draw(&geos[1..], &shaders));
    assert!(!has_exterior_glass_draw(&geos[..1], &shaders));
    assert!(!has_exterior_glass_draw(&[], &shaders));
}
```

- [ ] **Step 2: Run the test and watch it fail**

Run: `cargo test -p rageconv level_without_exterior_glass_draw_is_recognized`
Expected: compile error `cannot find function has_exterior_glass_draw`.

- [ ] **Step 3: Implement the helper and the omission branch**

Add near `pane_draw`:

```rust
fn has_exterior_glass_draw(geos: &[Geometry], shaders: &[Shader]) -> bool {
    geos.iter().any(|g| {
        let shader = &shaders[g.shader_index as usize];
        shader.name_hash as u32 == 0xfa9cc069
            && shader.extras.get("v_shader").and_then(Value::as_str) == Some("vehicle_vehglass")
    })
}
```

In `physics_stage`, hoist the first-model lookup out of the closure (`let model = ...;`), use `pane_draw(&model.as_ref()?.geometries, ...)` inside it, and replace the recovered error branch with:

```rust
if src.extras.get("recovered_glass_raw").is_some() {
    let has_glass = model
        .as_ref()
        .is_some_and(|m| has_exterior_glass_draw(&m.geometries, &frag.drawable.shaders));
    if has_glass {
        return Err("Recovered pane has no unique final glass draw".into());
    }
    report.add(
        "unsupported",
        SUB,
        "vehicle glass omitted: the exported LOD has no exterior glass draw",
    );
}
```

Implementation note: the recovered branch is wrapped in the existing `else`, not substituted for it. Non-recovered glass sources (`quarter_glass_raw`, `projected_glass_raw`, `vehicle_glass_windows`) keep their existing generic `"vehicle glass omitted: invalid block or ambiguous pane geometry"` report; a literal replacement of the whole `else` would silently drop it.

- [ ] **Step 4: Run the unit test and the suite**

Run: `cargo test -p rageconv`
Expected: all tests pass, including the new test.

- [ ] **Step 5: Add the real-asset integration test**

Create `crates/rageconv/tests/rally_glass_levels.rs`:

```rust
//! Real-asset check: the Gol G5 Rally lowest LOD has no glass geometry, so its base level must omit
//! vehicle glass instead of failing the whole conversion.
use rageconv::convert::pipeline::{convert_levels, ConvertOptions};

#[test]
#[ignore = "set GOL_RALLY_DIR to the extracted Gol G5 Rally folder"]
fn gol_rally_converts_all_levels_without_low_lod_glass() {
    let dir = std::path::PathBuf::from(std::env::var_os("GOL_RALLY_DIR").unwrap());
    let sources = vec![
        dir.join("blista2.yft").display().to_string(),
        dir.join("blista2_hi.yft").display().to_string(),
    ];
    let ytd = vec![dir.join("blista2.ytd").display().to_string()];
    let options = ConvertOptions {
        name: Some("blista2_gta5".into()),
        textures: "embedded".into(),
        recover_physics: true,
        validate: true,
        ..Default::default()
    };
    let results = convert_levels(&sources, &ytd, false, &options).unwrap();
    assert_eq!(results.len(), 3);
    let omitted = |level: &str| {
        results
            .iter()
            .find(|(l, _, _)| l == level)
            .unwrap()
            .1
            .report
            .items
            .iter()
            .any(|i| i.message.contains("has no exterior glass draw"))
    };
    assert!(omitted(""), "base level should report omitted glass");
    assert!(!omitted("_hi"), "high level has glass and must not omit it");
    for (level, result, _) in &results {
        assert!(
            result.validation.as_ref().is_some_and(|v| v.passed()),
            "{level}: validation did not pass"
        );
    }
}
```

- [ ] **Step 6: Run the real-asset test**

Run:
```powershell
$env:GOL_RALLY_DIR="C:\Users\revenda33\Desktop\Vehicle Workshop\gol-rally-asset"
cargo test -p rageconv --test rally_glass_levels -- --ignored
```
Expected: PASS; base level reports omitted glass, `_hi` does not, all three levels validate.

- [ ] **Step 7: Commit**

```powershell
git add crates/rageconv/src/gta6/from_v.rs crates/rageconv/tests/rally_glass_levels.rs docs/superpowers/plans/2026-12-23-rally-glass-omission.md
git commit -m "fix(glass): omit vehicle glass on levels without a glass draw"
```

---

### Task 2: Verify CLI/portable output and document the rule

**Files:**
- Modify: `CLAUDE.md` (convert step, glass paragraph)
- Verify only: `target/release/rageconv.exe`, portable `rageconv.exe`

**Interfaces:**
- Consumes: Task 1 behavior and test.

- [ ] **Step 1: Document the fallback**

Add one sentence to the convert section of `CLAUDE.md`, after the glass/shader sentence:

> When a level has recovered glass records but exports no exterior `vehicle_vehglass` draw (for example the base level of a mod whose low LODs contain only wheels), that level omits `vehicle_glass_raw` and reports it; an ambiguous pane draw within a level that does have glass remains fatal.

- [ ] **Step 2: Verify the CLI conversion**

```powershell
.\target\debug\rageconv.exe convert "C:\Users\revenda33\Desktop\Vehicle Workshop\gol-rally-asset\blista2.yft" "C:\Users\revenda33\Desktop\Vehicle Workshop\gol-rally-asset\blista2_hi.yft" --name blista2_gta5 -o "C:\Users\revenda33\Desktop\Vehicle Workshop\gol-rally-out" --levels --recover-physics --ytd "C:\Users\revenda33\Desktop\Vehicle Workshop\gol-rally-asset\blista2.ytd"
```
Expected: three lines `validation PASS` (`_hi`, `_mid`, base), exit code 0.

- [ ] **Step 3: Rebuild and verify the portable binary**

```powershell
cargo build --release -p rageconv
Copy-Item target\release\rageconv.exe "C:\Users\revenda33\Desktop\Vehicle Workshop\rageconv.exe" -Force
```
Run the same conversion with the portable `rageconv.exe`; expect the same three PASS lines. Render the gallery for the import folder and confirm previews are written.

- [ ] **Step 4: Run the full suite**

Run: `cargo test -p rageconv`
Expected: green.

- [ ] **Step 5: Commit**

```powershell
git add CLAUDE.md
git commit -m "docs: note low-LOD glass omission"
```
