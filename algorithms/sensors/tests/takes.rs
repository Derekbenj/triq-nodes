//! What the program does with what it is told: started with `--help` it says what it takes and
//! ends, and its runtime is called what follows `--runtime`, or a name that stands alone.
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

const PROGRAM: &str = env!("CARGO_BIN_EXE_triq-algorithm-sensors");

/// A program that is ended when the test is done with it, however that goes.
struct Started(Child);

impl Drop for Started {
    fn drop(&mut self) {
        _ = self.0.kill();
        _ = self.0.wait();
    }
}

fn started(told: &[&str]) -> Started {
    Started(Command::new(PROGRAM).args(told).stdout(Stdio::piped()).stderr(Stdio::null()).spawn().expect("start it"))
}

/// Whether something comes to hold within ten seconds: a program takes a while to start on a
/// machine that is busy with something else.
fn in_time(mut holds: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline {
        if holds() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    holds()
}

fn is_a_runtime(name: &str) -> bool {
    triq::discover().is_ok_and(|all| all.iter().any(|inventory| inventory.runtime == name))
}

#[test]
fn the_program_says_what_it_takes_and_ends_without_starting_a_runtime() {
    let mut asked = started(&["--help"]);
    assert!(in_time(|| asked.0.try_wait().expect("look at it").is_some()), "started with --help, it runs on");
    let mut said = String::new();
    std::io::Read::read_to_string(asked.0.stdout.as_mut().expect("what it printed"), &mut said).expect("read it");
    let lines: Vec<&str> = said.lines().collect();
    assert_eq!(lines[0], "usage: triq-algorithm-sensors [--runtime <name>]", "{said}");
    // Each thing it takes has a line that begins with it, and the last is about `--help` itself.
    assert!(lines.iter().any(|line| line.starts_with("  --runtime <name>  ") && line.contains("sensors")), "{said}");
    assert!(lines.last().is_some_and(|last| last.starts_with("  --help ")), "{said}");
}

#[test]
fn its_runtime_is_called_what_follows_runtime_or_a_name_that_stands_alone() {
    for (tag, word) in [("said", Some("--runtime")), ("alone", None)] {
        let name = format!("t{}-sensors-{tag}", std::process::id());
        let told: Vec<&str> = word.into_iter().chain([name.as_str()]).collect();
        let _program = started(&told);
        assert!(in_time(|| is_a_runtime(&name)), "told {told:?}, it is no runtime called {name}");
        triq::Remote::open(&name).and_then(|remote| remote.shutdown()).expect("shut it down");
    }
}
