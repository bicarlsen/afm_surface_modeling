use std::{fs, path::PathBuf};

use bric_afm_surface_modeling as asm;

fn data_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

const REF_BOULDER: &str = "reference-boulder.stl";

#[test]
fn stl_to_mesh_to_stl() {
    struct F0;

    let path = data_dir().join(REF_BOULDER);
    let mut file = fs::File::open(path).unwrap();
    let model = asm::stl::load_stl::<_, F0>(&mut file).expect("stl should load correctly");
    let surface = model.build().expect("surface should build");
    asm::stl::save_stl(&surface, "out.stl").expect("could not save stl")
}
