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
}
