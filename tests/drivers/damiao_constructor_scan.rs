/// B1 R-B: production code builds the Damiao driver with the strict constructor only. The
/// unchecked constructor (no enable-time TIMEOUT verification) is for tests and benches.
#[test]
fn production_code_does_not_use_the_unchecked_damiao_constructor() {
    fn scan(dir: &std::path::Path, hits: &mut Vec<String>) {
        for entry in std::fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                scan(&path, hits);
            } else if path.extension().is_some_and(|e| e == "rs") {
                let name = path.file_name().unwrap().to_string_lossy().to_string();
                if name.ends_with("_tests.rs") || name == "engine.rs" {
                    continue;
                }
                let text = std::fs::read_to_string(&path).unwrap();
                if text.contains("new_without_timeout_check(") {
                    hits.push(path.display().to_string());
                }
            }
        }
    }
    let mut hits = Vec::new();
    scan(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut hits);
    assert!(hits.is_empty(), "unchecked Damiao constructor used in production code: {hits:?}");
}
