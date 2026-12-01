#[cfg(all(test, not(feature = "cli")))]
fn main() {}

#[cfg(feature = "cli")]
fn main() {
    main::main()
}

#[cfg(feature = "cli")]
mod main {
    use bric_afm_surface_modeling::{cli, geometry, stl};
    use clap::Parser;

    struct R;
    struct P;

    #[cfg(feature = "cli")]
    pub(super) fn main() {
        let args = cli::Cli::parse();
        let mut reference = stl::load_stl::<R>(&args.reference).unwrap();
        let mut probe = stl::load_stl::<P>(&args.probe).unwrap();
        reference.remove_duplicates(geometry::RetainDuplicate::Max);
        probe.remove_duplicates(geometry::RetainDuplicate::Min);
        if let Some(scale) = args.scale {
            probe.scale(scale);
        }

        let reference = reference.build().unwrap();
        let probe = probe.build().unwrap();
        let trace = match args.grid {
            None => reference.height_probe(&probe).unwrap(),
            Some(grid) => reference.height_probe_on_grid(&probe, grid, grid).unwrap(),
        };
        stl::save_stl(&trace, args.out).unwrap();
    }
}
