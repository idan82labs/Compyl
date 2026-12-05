//! `forma-world` command line: see [`forma_world::cli`].
//!
//! ```text
//! forma-world <tool> <text…> [--session DIR] [--json] [--seed N]
//! forma-world spec
//! forma-world mcp [--session DIR]
//! ```
//!
//! Exit codes: 0 ok, 1 the reply reports an error, 2 usage error.

use std::process::ExitCode;

fn main() -> ExitCode {
    // CONTRACT CHANGE (studio): the body moved to `forma_world::cli::run`.
    let argv: Vec<String> = std::env::args().skip(1).collect();
    forma_world::cli::run("forma-world", &argv)
}
