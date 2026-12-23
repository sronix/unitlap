use std::process::{Command, Output, Stdio};

fn unitlap(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_unitlap"))
        .args(args)
        .output()
        .expect("unitlap should start")
}

fn stdout_of(args: &[&str]) -> String {
    let output = unitlap(args);
    assert!(output.status.success(), "{args:?}: {output:?}");
    assert!(output.stderr.is_empty(), "{args:?}: {output:?}");
    String::from_utf8(output.stdout).expect("stdout should be UTF-8")
}

#[test]
fn default_output_shows_the_failure_and_the_revised_result() {
    let text = stdout_of(&[]);
    for line in [
        "Each controller runs at 21 delays from 0 to 200 ms",
        "short (original): 11 m/s, 2 m lookahead",
        "  finishes: 16/21",
        "  first sampled failure: 160 ms, exit at 4.329 s",
        "  preceding sample: 150 ms, finish at 7.735 s, minimum clearance 0.111 m",
        "  revised at the same delay: 160 ms, finish at 7.600 s, minimum clearance 1.003 m",
    ] {
        assert!(text.lines().any(|l| l == line), "missing {line:?}:\n{text}");
    }
    assert_eq!(text.matches("finishes: 21/21").count(), 2);
    assert_eq!(text.matches("first sampled failure: none").count(), 2);
}

#[test]
fn csv_has_a_header_and_63_ordered_rows() {
    let text = stdout_of(&["--csv"]);
    let mut lines = text.lines();
    assert_eq!(
        lines.next(),
        Some("driver,speed,lookahead,delay_ms,outcome,seconds,min_margin")
    );

    let rows: Vec<Vec<&str>> = lines.map(|line| line.split(',').collect()).collect();
    assert_eq!(rows.len(), 63);
    let settings = [
        ["short", "11", "2"],
        ["long", "9.5", "4"],
        ["revised", "11", "4"],
    ];
    for (index, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), 7, "{row:?}");
        assert_eq!(row[..3], settings[index / 21]);
        assert_eq!(row[3], (index % 21 * 10).to_string());
        let exits = (16..21).contains(&index);
        assert_eq!(row[4], if exits { "exit" } else { "finish" }, "{row:?}");
        assert_eq!(row[5].split_once('.').map(|(_, d)| d.len()), Some(5));
        assert_eq!(row[6].split_once('.').map(|(_, d)| d.len()), Some(6));
        let margin: f64 = row[6].parse().expect("margin should be a number");
        assert_eq!(margin < 0.0, exits, "{row:?}");
    }
    assert_eq!(rows[16][5], "4.32900");
    assert_eq!(rows[42 + 16][5], "7.60000");
}

#[test]
fn help_describes_the_options() {
    let text = stdout_of(&["--help"]);
    assert!(text.contains("Usage: unitlap [--csv | --help]"));
}

#[test]
fn invalid_arguments_fail_with_a_diagnostic() {
    for (args, culprit) in [
        (&["--json"][..], "--json"),
        (&["160"], "160"),
        (&[""], "\"\""),
        (&["--csv", "--csv"], "--csv"),
        (&["--csv", "extra"], "extra"),
        (&["--help", "--json"], "--json"),
    ] {
        let output = unitlap(args);
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(output.stdout.is_empty(), "{args:?}");
        let message = String::from_utf8(output.stderr).expect("stderr should be UTF-8");
        assert!(message.starts_with("unitlap: "), "{message}");
        assert!(message.contains(culprit), "{message}");
        assert!(message.contains("--help"), "{message}");
    }
}

#[cfg(unix)]
#[test]
fn an_argument_that_is_not_utf8_is_rejected() {
    use std::ffi::OsStr;
    use std::os::unix::ffi::OsStrExt;

    let output = Command::new(env!("CARGO_BIN_EXE_unitlap"))
        .arg(OsStr::from_bytes(b"--csv\xff"))
        .output()
        .expect("unitlap should start");
    assert_eq!(output.status.code(), Some(2));
    assert!(output.stdout.is_empty());
    assert!(output.stderr.starts_with(b"unitlap: "));
}

#[cfg(unix)]
#[test]
fn a_read_only_stdout_is_reported() {
    use std::fs::File;

    for args in [&[][..], &["--csv"], &["--help"]] {
        let read_only = File::open("/dev/null").expect("/dev/null should open");
        let output = Command::new(env!("CARGO_BIN_EXE_unitlap"))
            .args(args)
            .stdout(read_only)
            .output()
            .expect("unitlap should start");
        assert_eq!(output.status.code(), Some(1), "{args:?}: {output:?}");
        assert!(
            output.stderr.starts_with(b"unitlap: cannot write output: "),
            "{args:?}: {output:?}"
        );
    }
}

#[test]
fn a_reader_that_leaves_early_is_not_an_error() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_unitlap"))
        .arg("--csv")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("unitlap should start");
    drop(child.stdout.take());
    let output = child.wait_with_output().expect("unitlap should exit");
    assert!(output.status.success(), "{output:?}");
    assert!(output.stderr.is_empty(), "{output:?}");
}
