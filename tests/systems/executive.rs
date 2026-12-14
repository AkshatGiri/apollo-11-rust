use super::{compare, live};
use apollo11::executive::{Alarm, Executive, Job};
use std::fmt::Write;

const JOBS: [Job; 6] = [
    Job::Servicer,
    Job::Guidance,
    Job::Rate,
    Job::Display,
    Job::Background,
    Job::Calculation,
];

fn execute(line: &str) -> Vec<i64> {
    let mut fields = line.split_whitespace().skip(1);
    let sequence = fields.next().unwrap();
    let mut cpu = Executive::default();
    for value in fields
        .map(|v| v.parse::<u16>().unwrap())
        .take_while(|v| *v != 0)
    {
        // Recreate history through the public overload paths.
        if value & 0o40000 != 0 {
            cpu.overload(Alarm::NoCore);
        }
        cpu.overload(if value & 0o37777 == 0o1201 {
            Alarm::NoVac
        } else {
            Alarm::NoCore
        });
    }
    // Match the recorder's empty initial queue after seeding FAILREG.
    if cpu.restarts() != 0 {
        assert_eq!(cpu.dispatch(), Some(Job::Display));
    }
    let mut selected = 0;
    let mut count = 0;
    for c in sequence.bytes() {
        let j = JOBS[b"sgrdbc".iter().position(|&x| x == c).unwrap()];
        if cpu.request(j).is_err() {
            break;
        }
        selected = cpu.next_core().unwrap() as i64;
        count += 1;
    }
    let [a, b, c] = cpu.alarms().map(i64::from);
    vec![count, selected, a, b, c]
}

#[test]
fn executive_allocations_and_bailout() {
    let input = include_str!("../yaagc/executive.in");
    let expected = include_str!("../yaagc/executive.txt");
    compare(input, expected, execute);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        let mut seed = 0x84a713_u32;
        for i in 0..1000 {
            let mut jobs = String::new();
            for _ in 0..(1 + i % 9) {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                jobs.push(b"sgrdbc"[(seed >> 16) as usize % 6] as char);
            }
            let history = ["0 0 0", "642 0 0", "641 642 0", "642 641 642"][i % 4];
            writeln!(sweep, "E {jobs} {history}").unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), execute);
    }
}

fn queue(line: &str) -> Vec<i64> {
    let mut fields = line.split_whitespace().skip(1);
    let n: usize = fields.next().unwrap().parse().unwrap();
    let mut cpu = Executive::default();
    let mut accepted = Vec::new();
    for (i, s) in fields.enumerate() {
        let delay = s.parse::<u16>().unwrap();
        let job = JOBS[i % 6];
        if cpu.schedule(delay, job).is_err() {
            break;
        }
        accepted.push((u64::from(delay), job, i));
    }
    let mut out = vec![accepted.len() as i64, i64::from(cpu.alarms()[0])];
    if accepted.len() == n {
        for (due, j) in cpu.waiting() {
            let index = accepted
                .iter()
                .position(|&(t, job, _)| due == t && j == job)
                .unwrap();
            out.extend([due as i64, accepted.remove(index).2 as i64]);
        }
    }
    out
}

#[test]
fn waitlist_deadlines_and_overflow() {
    let input = include_str!("../yaagc/waitlist.in");
    let expected = include_str!("../yaagc/waitlist.txt");
    compare(input, expected, queue);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        for i in 0..1000 {
            let n = 1 + i % 10;
            write!(sweep, "W {n}").unwrap();
            for j in 0..n {
                let t = 1 + (i * 17 + j * (i + 471)) % if i % 3 == 0 { 5 } else { 16250 };
                write!(sweep, " {t}").unwrap();
            }
            sweep.push('\n');
        }
        compare(&sweep, &live(&sweep).unwrap(), queue);
    }
}

// X <centiseconds since the last PIPA read> <pending work> <expendable load>
fn recover(line: &str) -> Vec<i64> {
    let mut words = line.split_whitespace().skip(1);
    let age = words.next().unwrap().parse().unwrap();
    let mut cpu = Executive::default();
    cpu.schedule(200, Job::Servicer).unwrap();
    cpu.advance(age).unwrap();
    // A future, unprotected display and rate pass must both disappear.
    cpu.schedule(1, Job::Display).unwrap();
    cpu.schedule(1, Job::Rate).unwrap();
    match words.next().unwrap() {
        "s" => cpu.request(Job::Servicer).unwrap(),
        "g" => cpu.request(Job::Guidance).unwrap(),
        "-" => (),
        _ => unreachable!(),
    }
    let alarm = if words.next() == Some("b") {
        Alarm::NoCore
    } else {
        Alarm::NoVac
    };
    assert_eq!(cpu.overload(alarm), alarm);
    assert_eq!(cpu.timers(), 1);
    let (due, job) = cpu.waiting().next().unwrap();
    assert_eq!(job, Job::Servicer);
    vec![
        i64::from(cpu.alarms()[0]),
        cpu.jobs() as i64,
        cpu.workspaces() as i64,
        (due - cpu.clock()) as i64,
        i64::from(cpu.dispatch().unwrap().priority()),
        i64::from(cpu.dispatch().map_or(0, Job::priority)),
    ]
}

#[test]
fn software_restart_restores_descent() {
    let input = include_str!("../yaagc/recovery.in");
    let expected = include_str!("../yaagc/recovery.txt");
    compare(input, expected, recover);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        for age in 0..200 {
            for job in ["-", "s", "g"] {
                for load in ["b", "c"] {
                    writeln!(sweep, "X {age} {job} {load}").unwrap();
                }
            }
        }
        compare(&sweep, &live(&sweep).unwrap(), recover);
        eprintln!("Verified 1,200 restarts through ENDRSTRT.");
    }
}
