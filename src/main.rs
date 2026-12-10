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
    use std::path::Path;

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
            let surface = stl::load_stl::<R>(path).unwrap().build().unwrap();
            let mut filename = path.clone();
            filename.set_extension("");
            let filename = filename.file_name().unwrap().to_string_lossy();
            let filename = if let Some(prefix) = &args.prefix {
                format!("{prefix}{filename}.{}", geometry::SURFACE_FILE_EXT)
            } else {
                format!("{filename}.{}", geometry::SURFACE_FILE_EXT)
            };
            let outpath = path.parent().unwrap().join(filename);
            surface.save(outpath).unwrap();
        }
    }

    fn probe(args: cli::Probe) {
        let mut reference = load::<R>(&args.reference);
        let mut probe = load::<P>(&args.probe);
        reference.remove_duplicates(geometry::RetainDuplicate::Max);
        probe.remove_duplicates(geometry::RetainDuplicate::Min);
        if let Some(scale) = args.scale {
            probe.scale(scale);
        }

        let reference = reference.build().unwrap();
        let probe = probe.build().unwrap();

        let anchor = probe.center();
        let anchor = match args.anchor_offset.as_deref() {
            None => anchor,
            Some([dx, dy]) => {
                let scale = args.scale.unwrap_or(1.);
                geometry::Point2::build(anchor.x() + dx * scale, anchor.y() + dy * scale)
            }
            Some(_) => unreachable!("clap requires exactly 2 values"),
        };

        let trace = match args.grid {
            None => reference.height_probe(&probe, &anchor).unwrap(),
            Some(grid) => reference
                .height_probe_on_grid(&probe, &anchor, grid, grid)
                .unwrap(),
        };
        stl::save_stl(&trace, args.out).unwrap();
    }

    /// Load a surface from an `.stl` or `.surface` file, based on its extension.
    fn load<In>(path: &Path) -> geometry::Builder<In> {
        let ext = path
            .extension()
            .map(|ext| ext.to_string_lossy().to_lowercase());
        match ext.as_deref() {
            Some("stl") => stl::load_stl(path)
                .unwrap_or_else(|err| panic!("could not load {}: {err:?}", path.display())),
            Some(ext) if ext == geometry::SURFACE_FILE_EXT => geometry::Surface::load(path)
                .unwrap_or_else(|err| panic!("could not load {}: {err:?}", path.display()))
                .into(),
            _ => panic!(
                "unsupported file type: {}. Expected a `.stl` or `.{}` file.",
                path.display(),
                geometry::SURFACE_FILE_EXT
            ),
        }
    }
}
