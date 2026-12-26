//! Prints two saved drives as JSON, for a program that draws them without this crate.
//!
//! It takes the paths of two logs from the same track. `docs/export-format.md` describes
//! the output. Every measurement in it comes from the replayed recordings, unrounded. The
//! road is sampled from the course for display and nothing is measured on it.

#[path = "../shared/course.rs"]
mod course;
mod document;
#[path = "../shared/drives.rs"]
mod drives;
mod road;

use std::ffi::OsString;
use std::io::{self, Write};
use std::process::ExitCode;

const USAGE: &str = "Usage: cargo run --locked --example export -- a.log b.log > replay.json";

const FAILURE: u8 = 1;
const USAGE_ERROR: u8 = 2;

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let exported = open_stdout()
        .map_err(cannot_write)
        .and_then(|mut out| export(&args, &mut out));
    match exported {
        Ok(()) => ExitCode::SUCCESS,
        Err((status, message)) => {
            // Nothing useful is left to do if stderr is unwritable too.
            let _ = writeln!(io::stderr(), "export: {message}");
            ExitCode::from(status)
        }
    }
}

/// `io::stdout` treats a bad file descriptor as success, which would hide a standard
/// output that is open but not writable. A `File` reports it, as in `src/main.rs`.
#[cfg(unix)]
fn open_stdout() -> io::Result<impl Write> {
    use std::os::fd::AsFd;

    let stdout = io::stdout().as_fd().try_clone_to_owned()?;
    Ok(std::fs::File::from(stdout))
}

#[cfg(not(unix))]
fn open_stdout() -> io::Result<impl Write> {
    Ok(io::stdout())
}

fn cannot_write(error: io::Error) -> (u8, String) {
    (FAILURE, format!("cannot write the JSON: {error}"))
}

/// Writes the document for the two files, or fails with an exit status and a message.
/// Nothing is written unless both files can be used.
fn export(args: &[OsString], out: &mut impl Write) -> Result<(), (u8, String)> {
    // Both are always files, whatever their names look like.
    let [a, b] = args else {
        return Err((USAGE_ERROR, format!("expected two logs\n{USAGE}")));
    };
    let document = drives::open([a, b])
        .and_then(|drives| document::document(&drives))
        .map_err(|message| (FAILURE, message))?;
    match out
        .write_all(document.as_bytes())
        .and_then(|()| out.flush())
    {
        // The reader needs no more, as in `export a.log b.log | head`.
        Err(error) if error.kind() == io::ErrorKind::BrokenPipe => Ok(()),
        written => written.map_err(cannot_write),
    }
}

#[cfg(test)]
mod tests;
