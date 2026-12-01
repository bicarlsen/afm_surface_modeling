use std::path::PathBuf;

use bric_afm_surface_modeling as asm;

fn data_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

const HEMISPHERE_1: &str = "probe-hemisphere.stl";

#[test]
fn stl_to_mesh_to_stl() {
    struct F0;

    let path = data_dir().join(HEMISPHERE_1);
    let mut model = asm::stl::load_stl::<F0>(path).expect("stl should load correctly");
    // model.remove_duplicates(asm::geometry::RetainDuplicate::Max);
    let surface = model.build().expect("surface should build");
    asm::stl::save_stl(&surface, "out.stl").expect("could not save stl")
}
