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
    use glob::glob;
    use std::fmt;

    struct R;
    struct P;

    pub(super) fn main() {
        let args = cli::Cli::parse();
        match args.command {
            cli::Command::ToSurface(args) => to_surface(args),
            cli::Command::Probe(args) => probe(args),
        }
    }

    fn to_surface(args: cli::ToSurface) {
        let paths = glob(&args.glob)
            .unwrap()
            .filter_map(|res| res.ok())
            .collect::<Vec<_>>();
        if paths.is_empty() {
            panic!("no paths")
        }

        for path in paths.iter() {
            let filename = path.file_name().unwrap();
            let filename = format!("{}{}", args.prefix, filename.to_string_lossy());
            let outpath = path.parent().unwrap().join(filename);

            let surface = stl::load_stl::<R>(path).unwrap().build().unwrap();
            // TODO: serialize surfaces
            stl::save_stl(&surface, outpath).unwrap()
        }
    }

    fn probe(args: cli::Probe) {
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
