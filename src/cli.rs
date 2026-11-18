use std::path::PathBuf;

#[derive(clap::Parser)]
#[command(version, about, long_about = None)]
pub struct Cli {
    /// Reference surface.
    #[arg(short = 'r', long = "reference", value_name = "FILE1")]
    pub reference: PathBuf,

    /// Probe surface.
    #[arg(short = 'p', long = "probe", value_name = "FILE2")]
    pub probe: PathBuf,

    /// Output file.
    #[arg(short = 'o', long = "out", value_name = "FILE")]
    pub out: PathBuf,

    /// Scale of probe relative to reference.
    /// e.g. `-s 0.5` will scale the probe surface in half.
    #[arg(short = 's', long = "scale", value_name = "scale")]
    pub scale: Option<f64>,

    /// Square grid defining where the probe should measure.
    /// The value indicates the number of divisions both the
    /// x and y axes of the reference surface will be divided upon.
    /// A probe measurement is taken at each grid line intersection.
    #[arg(short = 'g', long = "grid", value_name = "grid")]
    pub grid: Option<usize>,
}
