//! Job-level model of Luminary's EXECUTIVE, WAITLIST and alarm recovery.
//! Jobs finish atomically. Interrupt timing, instruction preemption and
//! register swaps lie below this interface.
use std::cmp::Reverse;

/// Number of 12-word core sets.
pub const CORE_SETS: usize = 8;
/// Interpreter vector accumulator work areas.
pub const VAC_AREAS: usize = 5;
/// Maximum number of pending WAITLIST tasks.
pub const TIMERS: usize = 9;

/// Resource failures reported in FAILREG. Codes are conventionally octal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Alarm {
    /// FINDVAC could not reserve an interpreter workspace.
    NoVac = 0o1201,
    /// NOVAC or FINDVAC could not reserve a core set.
    NoCore = 0o1202,
    /// WAITLIST is full.
    Waitlist = 0o1203,
}

impl std::fmt::Display for Alarm {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:04o}", *self as u16)
    }
}

/// Work in the powered descent simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Job {
    /// REREADAC / SERVICER, the two-second navigation cycle.
    Servicer,
    /// Guidance after a navigation solution.
    Guidance,
    /// Extra RODCOMP between navigation cycles in P66.
    Rate,
    /// Major mode display job.
    Display,
    /// Low-priority synthetic load requiring a core set only.
    Background,
    /// Low-priority synthetic load requiring an interpreter area too.
    Calculation,
}

impl Job {
    /// Nominal priority, following the PRIO constants (octal).
    pub fn priority(self) -> u8 {
        match self {
            Self::Servicer => 0o20,
            Self::Guidance => 0o21,
            Self::Rate => 0o22,
            Self::Display => 0o30,
            Self::Background | Self::Calculation => 1,
        }
    }

    fn needs_vac(self) -> bool {
        !matches!(self, Self::Background | Self::Display)
    }

    // Group 5 protects REREADAC and SERVICER, group 3 protects guidance.
    // P66VERTA terminates group 3 before it schedules the extra RODTASK.
    fn protected(self) -> bool {
        matches!(self, Self::Servicer | Self::Guidance)
    }
}

#[derive(Clone, Copy, Debug)]
struct Entry {
    job: Job,
    vac: Option<usize>,
}
impl Entry {
    // The low nine bits are FIXLOC. Two jobs with identical nominal
    // priority can therefore have different effective priority.
    fn priority(self) -> u16 {
        let fixloc = self.vac.map_or(0o110, |n| 0o401 + 44 * n as u16);
        (u16::from(self.job.priority()) << 9) | fixloc
    }
}

#[derive(Clone, Copy, Debug)]
struct Timer {
    due: u64,
    job: Job,
}

/// WAITLIST accepts only nonzero delays of at most 162.5 seconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScheduleError {
    /// The relative time was outside 1 through 16,250 centiseconds.
    Delay,
    /// The request caused a 1203 software restart.
    Full,
}

/// The executive owns all eight core sets, five VAC areas and nine timers.
/// A failed allocation logs the alarm and rebuilds restart-protected work.
/// No failed request consumes a slot.
#[derive(Clone, Copy, Debug, Default)]
pub struct Executive {
    cores: [Option<Entry>; CORE_SETS],
    timers: [Option<Timer>; TIMERS],
    clock: u64,
    alarms: [u16; 3],
    restarts: u32,
    restart_light: bool,
}

impl Executive {
    /// Time in centiseconds since the scheduler was initialized.
    pub fn clock(&self) -> u64 {
        self.clock
    }
    /// Number of pending timed tasks.
    pub fn timers(&self) -> usize {
        self.timers.iter().flatten().count()
    }
    /// Occupied core sets, including basic jobs.
    pub fn jobs(&self) -> usize {
        self.cores.iter().flatten().count()
    }
    /// Reserved interpreter areas.
    pub fn workspaces(&self) -> usize {
        self.cores
            .iter()
            .flatten()
            .filter(|e| e.vac.is_some())
            .count()
    }
    /// Number of recoveries, including explicit restarts, even after RSET.
    pub fn restarts(&self) -> u32 {
        self.restarts
    }
    /// FAILREG as shown by V05N09. The first two alarms are retained.
    /// On the fourth and subsequent alarms, bit 15 marks a replaced R3.
    pub fn alarms(&self) -> [u16; 3] {
        self.alarms
    }
    /// A hardware restart lights RESTART. A software bailout lights PROG.
    pub fn restart_light(&self) -> bool {
        self.restart_light
    }
    /// Acknowledge the lights and clear the three alarm registers.
    pub fn reset_lights(&mut self) {
        self.alarms = [0; 3];
        self.restart_light = false;
    }

    /// Simulate a hardware restart between jobs.
    pub fn restart(&mut self) {
        self.restart_light = true;
        self.rebuild();
    }

    fn bailout(&mut self, alarm: Alarm) -> Alarm {
        if let Some(word) = self.alarms.iter_mut().find(|v| **v == 0) {
            *word = alarm as u16;
        } else {
            self.alarms[2] = 0o40000 | alarm as u16;
        }
        self.rebuild();
        alarm
    }

    fn rebuild(&mut self) {
        self.restarts = self.restarts.saturating_add(1);
        let timers = std::mem::take(&mut self.timers);
        for (i, t) in timers
            .into_iter()
            .flatten()
            .filter(|t| t.job.protected())
            .enumerate()
        {
            self.timers[i] = Some(t);
        }
        let old = std::mem::take(&mut self.cores);
        // GOPROG3 calls MMDSPLAY before processing the active phases.
        // The display uses a basic core set. Protected jobs each need a
        // VAC, so there can be at most five of them and all fit here.
        self.allocate(Job::Display).expect("empty core sets");
        for entry in old.into_iter().flatten().filter(|e| e.job.protected()) {
            self.allocate(entry.job)
                .expect("protected jobs fit after restart");
        }
    }

    fn allocate(&mut self, job: Job) -> Result<(), Alarm> {
        // FINDVAC looks for a workspace before NOVAC checks core sets.
        let vac = if job.needs_vac() {
            let free =
                (0..VAC_AREAS).find(|v| !self.cores.iter().flatten().any(|e| e.vac == Some(*v)));
            Some(free.ok_or(Alarm::NoVac)?)
        } else {
            None
        };
        let slot = self
            .cores
            .iter_mut()
            .find(|slot| slot.is_none())
            .ok_or(Alarm::NoCore)?;
        *slot = Some(Entry { job, vac });
        Ok(())
    }

    /// Request a runnable job. Failure discards unprotected work.
    pub fn request(&mut self, job: Job) -> Result<(), Alarm> {
        self.allocate(job).map_err(|alarm| self.bailout(alarm))
    }

    /// Queue a task for a future job request, using a relative delay in centiseconds.
    pub fn schedule(&mut self, delay: u16, job: Job) -> Result<(), ScheduleError> {
        if !(1..=16250).contains(&delay) {
            return Err(ScheduleError::Delay);
        }
        if self.timers[TIMERS - 1].is_some() {
            self.bailout(Alarm::Waitlist);
            return Err(ScheduleError::Full);
        }
        let due = self.clock + u64::from(delay);
        // WAITLIST inserts after existing tasks with the same deadline.
        let index = self
            .timers
            .partition_point(|slot| slot.is_some_and(|t| t.due <= due));
        self.timers[index..].rotate_right(1);
        self.timers[index] = Some(Timer { due, job });
        Ok(())
    }

    /// Absolute centisecond deadlines and job requests in WAITLIST order.
    pub fn waiting(&self) -> impl Iterator<Item = (u64, Job)> + '_ {
        self.timers
            .iter()
            .flatten()
            .map(|timer| (timer.due, timer.job))
    }

    /// Advance time, releasing due jobs in chronological order. A protected
    /// job that encounters an overload is reissued after the bailout.
    pub fn advance(&mut self, cs: u16) -> Result<(), Alarm> {
        let end = self.clock + u64::from(cs);
        while let Some(t) = self.timers[0].filter(|t| t.due <= end) {
            self.timers[0] = None;
            self.timers.rotate_left(1);
            self.clock = t.due;
            if self.request(t.job).is_err() && t.job.protected() {
                self.allocate(t.job)?;
            }
        }
        self.clock = end;
        Ok(())
    }

    fn highest(&self) -> Option<usize> {
        self.cores
            .iter()
            .enumerate()
            .filter_map(|(i, e)| Some((i, e.as_ref()?.priority())))
            .max_by_key(|&(i, p)| (p, Reverse(i)))
            .map(|(i, _)| i)
    }

    /// Core set selected by the priority scan, numbered from zero.
    pub fn next_core(&self) -> Option<usize> {
        self.highest()
    }

    /// Dispatch the highest priority job and release its resources at this
    /// job boundary. Returns None when the executive is idle.
    pub fn dispatch(&mut self) -> Option<Job> {
        let i = self.highest()?;
        self.cores[i].take().map(|e| e.job)
    }

    /// Generate enough expendable work to trigger the specified failure.
    /// All three cases use the normal allocation and recovery paths.
    pub fn overload(&mut self, kind: Alarm) -> Alarm {
        match kind {
            Alarm::Waitlist => {
                while self.schedule(100, Job::Background).is_ok() {}
                Alarm::Waitlist
            }
            _ => {
                let load = if kind == Alarm::NoVac {
                    Job::Calculation
                } else {
                    Job::Background
                };
                loop {
                    if let Err(alarm) = self.request(load) {
                        return alarm;
                    }
                }
            }
        }
    }
}
