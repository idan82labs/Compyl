//! `forma-world` command-line entry point. Subcommands are added by the surface track.

fn main() {
    eprintln!(
        "forma-world {}: no subcommands yet",
        env!("CARGO_PKG_VERSION")
    );
    std::process::exit(2);
}
