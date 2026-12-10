use std::{fs, path::PathBuf};

use bric_afm_surface_modeling as asm;

fn data_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

const PROBE_HEMISPHERE_1: &str = "probe-hemisphere.stl";
const PROBE_HEMISPHERE_2: &str = "probe-hemisphere-2.stl";
const REF_BOULDER: &str = "reference-boulder.stl";
const REF_STEP: &str = "reference-step.stl";

#[test]
fn stl_to_mesh_to_stl() {
    struct F0;

    let path = data_dir().join(REF_BOULDER);
    let mut file = fs::File::open(path).unwrap();
    let mut model = asm::stl::load_stl::<_, F0>(&mut file).expect("stl should load correctly");
    // model.remove_duplicates(asm::geometry::RetainDuplicate::Max);
    let surface = model.build().expect("surface should build");
    asm::stl::save_stl(&surface, "out.stl").expect("could not save stl")
}
