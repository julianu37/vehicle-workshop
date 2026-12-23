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
