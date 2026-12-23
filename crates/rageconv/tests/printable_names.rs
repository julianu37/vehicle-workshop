//! Real-asset check: the Saveiro G7 Cross source has a credits bone whose name contains a non-ASCII char;
//! every level must still convert and validate with sanitized printable names.
use rageconv::convert::pipeline::{convert_levels, ConvertOptions};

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
        name: Some("felon2_gta5".into()),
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
            .filter(|i| {
                i.code == "string.nonprintable"
                    || i.code == "skeleton.name_hash"
                    || i.code == "skeleton.tag_formula"
            })
            .map(|i| i.code.as_str())
            .collect();
        assert!(bad.is_empty(), "{level}: unexpected name issues: {bad:?}");
    }
}
