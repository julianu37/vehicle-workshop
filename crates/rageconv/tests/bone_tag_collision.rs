//! Real-asset check: the Gol G5 Pancadao source has a custom bone whose computed tag collides with a
//! standard bone (`headlight_r`). Every level must convert and validate without tag/name-hash issues.
use rageconv::convert::pipeline::{convert_levels, ConvertOptions};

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
        name: Some("blista_gta5".into()),
        textures: "embedded".into(),
        recover_physics: true,
        validate: true,
        ..Default::default()
    };
    let results = convert_levels(&sources, &ytd, false, &options).unwrap();
    assert!(!results.is_empty());
    for (level, result, _) in &results {
        assert!(
            result.validation.as_ref().is_some_and(|v| v.passed()),
            "{level}: validation did not pass"
        );
        let bad: Vec<&str> = result
            .validation
            .as_ref()
            .unwrap()
            .issues
            .iter()
            .filter(|i| i.code == "skeleton.tag_formula" || i.code == "skeleton.name_hash")
            .map(|i| i.code.as_str())
            .collect();
        assert!(bad.is_empty(), "{level}: unexpected tag issues: {bad:?}");
    }
}
