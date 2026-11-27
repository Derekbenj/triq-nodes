//! The program says what it takes when it is started with `--help`, and ends: for a person at
//! a terminal, and for whatever lists programs to start, which asks each what it takes.
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

#[test]
fn the_program_says_what_it_takes_and_ends_without_starting_a_runtime() {
    let mut asked = Command::new(env!("CARGO_BIN_EXE_triq-stack-quadcopter"));
    let mut program = asked.arg("--help").stdout(Stdio::piped()).stderr(Stdio::null()).spawn().expect("start it");
    // It ends by itself: taken for a name, the word would start a runtime that runs on.
    let deadline = Instant::now() + Duration::from_secs(5);
    while program.try_wait().expect("look at it").is_none() {
        if Instant::now() > deadline {
            program.kill().expect("end it");
            panic!("started with --help, it runs on");
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let said = program.wait_with_output().expect("what it said");
    let text = String::from_utf8_lossy(&said.stdout);
    assert!(said.status.success(), "{text}");
    assert!(text.starts_with("usage: triq-stack-quadcopter [runtime name] [--speed <times>] [--lock-step]"), "{text}");
    for named in ["runtime name", "--speed <times>", "--lock-step", "quadcopter"] {
        assert!(text.lines().skip(1).any(|line| line.contains(named)), "nothing about {named}: {text}");
    }
}
