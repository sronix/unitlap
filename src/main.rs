mod report;

use std::ffi::OsString;
use std::io::{self, BufWriter, Write};
use std::process::ExitCode;

use unitlap::study::Study;

const HELP: &str = "\
Reproduce a steering delay failure in one simulated corner.

Usage: unitlap [--csv | --help]

Without an option, prints each controller's finish count and first sampled
failure.

Options:
  --csv   Print all 63 runs as CSV (seconds and metres)
  --help  Print this help
";

const FAILURE: u8 = 1;
const USAGE_ERROR: u8 = 2;

#[derive(Debug, PartialEq)]
enum Mode {
    Summary,
    Csv,
    Help,
}

fn main() -> ExitCode {
    let mode = match parse(std::env::args_os().skip(1)) {
        Ok(mode) => mode,
        Err(message) => {
            // Nothing useful is left to do if stderr is unwritable too.
            let _ = writeln!(
                io::stderr(),
                "unitlap: {message}\nTry 'unitlap --help' for usage."
            );
            return ExitCode::from(USAGE_ERROR);
        }
    };
    ExitCode::from(finish(
        open_stdout().and_then(|out| write_mode(&mode, BufWriter::new(out))),
        io::stderr(),
    ))
}

/// `io::stdout` treats a bad file descriptor as success, which would hide a
/// standard output that is open but not writable. A `File` reports it.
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

fn parse(mut args: impl Iterator<Item = OsString>) -> Result<Mode, String> {
    let Some(first) = args.next() else {
        return Ok(Mode::Summary);
    };
    let mode = match first.to_str() {
        Some("--csv") => Mode::Csv,
        Some("--help") => Mode::Help,
        _ => return Err(format!("unrecognized argument {first:?}")),
    };
    match args.next() {
        Some(extra) => Err(format!("unexpected argument {extra:?}")),
        None => Ok(mode),
    }
}

fn write_mode(mode: &Mode, mut out: impl Write) -> io::Result<()> {
    match mode {
        Mode::Summary => report::write_summary(&mut out, &Study::run())?,
        Mode::Csv => report::write_csv(&mut out, &Study::run())?,
        Mode::Help => out.write_all(HELP.as_bytes())?,
    }
    out.flush()
}

/// Turns the result of writing the output into an exit status. A reader that
/// stops early, as in `unitlap --csv | head`, is not an error.
fn finish(written: io::Result<()>, mut err: impl Write) -> u8 {
    match written {
        Ok(()) => 0,
        Err(error) if error.kind() == io::ErrorKind::BrokenPipe => 0,
        Err(error) => {
            let _ = writeln!(err, "unitlap: cannot write output: {error}");
            FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Accepts writes and fails on flush, like a full disk behind a buffer.
    struct FailingFlush(io::ErrorKind);

    impl Write for FailingFlush {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Err(self.0.into())
        }
    }

    #[test]
    fn output_errors_are_reported_except_a_closed_pipe() {
        for mode in [Mode::Summary, Mode::Csv, Mode::Help] {
            let mut err = Vec::new();
            let written = write_mode(&mode, FailingFlush(io::ErrorKind::StorageFull));
            assert_eq!(finish(written, &mut err), FAILURE);
            assert!(err.starts_with(b"unitlap: cannot write output: "));

            let mut err = Vec::new();
            let written = write_mode(&mode, FailingFlush(io::ErrorKind::BrokenPipe));
            assert_eq!(finish(written, &mut err), 0);
            assert!(err.is_empty());
        }
    }
}
