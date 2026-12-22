//! Ordinary equal-priority, unlocked two-clip activation and clock rules.
//! Transition matching/locks and special playback modes must be resolved by caller.
#[derive(Clone, Debug)]
pub struct Clock {
    pub entry: usize,
    pub frame: f32,
    pub rate: f32,
    pub original_frames: usize,
    pub first_frame: u16,
    pub duration: f32,
    pub hold: bool,
    pub completed: bool,
}
#[derive(Clone, Debug)]
pub struct Crossfade {
    pub current: Clock,
    pub incoming: Option<Clock>,
    pub weight: f32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activation {
    Unchanged,
    Started,
    Replaced,
    Reversed,
}
pub fn advance_weight(weight: f32, dt: f32, duration: f32) -> Result<(f32, bool), &'static str> {
    if !weight.is_finite()
        || !(0.0..=1.0).contains(&weight)
        || !dt.is_finite()
        || dt < 0.0
        || !duration.is_finite()
    {
        return Err("Invalid crossfade weight input");
    }
    let next = if duration > 0.0 {
        (f64::from(weight) + f64::from(dt) / f64::from(duration)) as f32
    } else {
        1.0
    };
    if !next.is_finite() {
        return Err("Crossfade weight overflow");
    }
    Ok((next, next >= 1.0))
}
impl Crossfade {
    pub fn new(current: Clock) -> Self {
        Self {
            current,
            incoming: None,
            weight: 0.0,
        }
    }
    pub fn request(&mut self, target: Clock, reversible: bool) -> Result<Activation, &'static str> {
        self.request_at(target, reversible, 0.0, false)
    }

    /// Source transition policy resolves the start frame and matched zero-blend
    /// promotion before calling this. Ordinary unmatched requests use (0,false).
    pub fn request_at(
        &mut self,
        mut target: Clock,
        reversible: bool,
        start_frame: f32,
        immediate_promotion: bool,
    ) -> Result<Activation, &'static str> {
        if !target.duration.is_finite()
            || target.duration < 0.0
            || !target.rate.is_finite()
            || target.rate < 0.0
            || target.original_frames == 0
            || !start_frame.is_finite()
            || start_frame < -1.0
            || (immediate_promotion && target.duration != 0.0)
        {
            return Err("Invalid ordinary crossfade activation");
        }
        if self
            .incoming
            .as_ref()
            .is_some_and(|c| c.entry == target.entry)
        {
            return Ok(Activation::Unchanged);
        }
        if self.current.entry == target.entry && self.incoming.is_none() {
            return Ok(Activation::Unchanged);
        }
        if self.current.entry == target.entry && reversible {
            if let Some(incoming) = &mut self.incoming {
                std::mem::swap(&mut self.current, incoming);
                self.weight = 1.0 - self.weight;
                return Ok(Activation::Reversed);
            }
            return Ok(Activation::Unchanged);
        }
        target.frame = start_frame;
        target.completed = false;
        let action = if self.incoming.is_some() {
            Activation::Replaced
        } else {
            Activation::Started
        };
        self.weight = self.weight.min(1.0 - self.weight);
        self.incoming = Some(target);
        if immediate_promotion {
            self.current = self.incoming.take().unwrap();
            self.weight = 0.0;
        }
        Ok(action)
    }
    /// A forced re-request (activation flag 4, e.g. the NEXTANIMAUTO clock's flags 6) of the settled primary's own
    /// group: no "unchanged" shortcut, a fresh copy blends in from `start_frame` over its duration [Observed
    /// 0x535b20: flag 4 without snap = A-to-fresh-A crossfade].
    pub fn request_forced(&mut self, mut target: Clock, start_frame: f32) -> Result<Activation, &'static str> {
        if !target.duration.is_finite() || target.duration < 0.0 || !start_frame.is_finite() || start_frame < -1.0 {
            return Err("Invalid forced activation");
        }
        target.frame = start_frame;
        target.completed = false;
        let action = if self.incoming.is_some() { Activation::Replaced } else { Activation::Started };
        self.weight = self.weight.min(1.0 - self.weight);
        if target.duration == 0.0 {
            self.current = target;
            self.incoming = None;
            self.weight = 0.0;
        } else {
            self.incoming = Some(target);
        }
        Ok(action)
    }
    pub fn advance(&mut self, dt: f32) -> Result<(), &'static str> {
        if !dt.is_finite()
            || dt < 0.0
            || !self.weight.is_finite()
            || !(0.0..=1.0).contains(&self.weight)
        {
            return Err("Invalid crossfade timestep or weight");
        }
        let mut next = self.clone();
        for clock in std::iter::once(&mut next.current).chain(next.incoming.iter_mut()) {
            if !clock.duration.is_finite()
                || clock.duration < 0.0
                || !clock.rate.is_finite()
                || clock.rate < 0.0
            {
                return Err("Invalid active animation clock");
            }
            if clock.hold {
                (clock.frame, clock.completed) = crate::animation::advance_hold(
                    clock.frame,
                    dt * clock.rate,
                    clock.original_frames,
                    clock.first_frame,
                )?;
            } else {
                clock.frame = crate::animation::advance_cycle(
                    clock.frame,
                    dt * clock.rate,
                    clock.original_frames,
                    clock.first_frame,
                )?;
                clock.completed = false;
            }
        }
        if let Some(incoming) = &next.incoming {
            // The original divides and adds in x87 before a single float store;
            // promotion then compares that stored value, not an extended sum.
            let (weight, promoted) = advance_weight(next.weight, dt, incoming.duration)?;
            next.weight = weight;
            if promoted {
                next.current = next.incoming.take().unwrap();
                next.weight = 0.0;
            }
        }
        *self = next;
        Ok(())
    }
    pub fn target(&self) -> &Clock {
        self.incoming.as_ref().unwrap_or(&self.current)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn c(entry: usize) -> Clock {
        Clock {
            entry,
            frame: 3.0,
            rate: 30.0,
            original_frames: 120,
            first_frame: 0,
            duration: 0.2,
            hold: false,
            completed: false,
        }
    }
    #[test]
    fn matched_start_and_immediate_promotion_preserve_pre_first_frame() {
        let mut p = Crossfade::new(c(0));
        let mut target = c(1);
        target.duration = 0.0;
        target.hold = true;
        p.request_at(target, false, -1.0, true).unwrap();
        assert!(p.incoming.is_none());
        assert_eq!(p.current.frame, -1.0);
        p.advance(1.0 / 60.0).unwrap();
        assert_eq!(p.current.frame, -0.5);
        p.advance(4.0).unwrap();
        assert_eq!(p.current.frame, 119.0);
        assert!(p.current.completed);
    }

    #[test]
    fn both_clocks_advance_then_incoming_promotes_at_endpoint() {
        let mut p = Crossfade::new(c(0));
        assert_eq!(p.request(c(1), true), Ok(Activation::Started));
        p.advance(0.1).unwrap();
        assert_eq!(p.current.frame, 6.0);
        assert_eq!(p.incoming.as_ref().unwrap().frame, 3.0);
        assert_eq!(p.weight, 0.5);
        p.advance(0.1).unwrap();
        assert_eq!(p.current.entry, 1);
        assert_eq!(p.current.frame, 6.0);
        assert!(p.incoming.is_none());
    }
    #[test]
    fn reverse_keeps_both_clocks_and_third_target_keeps_original_current() {
        let mut p = Crossfade::new(c(1));
        p.request(c(2), true).unwrap();
        p.advance(0.05).unwrap();
        let frames = (p.current.frame, p.incoming.as_ref().unwrap().frame);
        assert_eq!(p.request(c(1), true), Ok(Activation::Reversed));
        assert_eq!(p.current.frame, frames.1);
        assert_eq!(p.incoming.as_ref().unwrap().frame, frames.0);
        assert_eq!(p.weight, 0.75);
        assert_eq!(p.request(c(0), false), Ok(Activation::Replaced));
        assert_eq!(p.current.entry, 2);
        assert_eq!(p.weight, 0.25);
        assert_eq!(p.incoming.as_ref().unwrap().frame, 0.0);
    }
    #[test]
    fn idle_request_does_not_use_walk_run_reversal() {
        let mut p = Crossfade::new(c(0));
        assert_eq!(p.request(c(0), false), Ok(Activation::Unchanged));
        assert_eq!(p.current.frame, 3.0);
        p.request(c(1), true).unwrap();
        p.advance(0.05).unwrap();
        assert_eq!(p.request(c(0), false), Ok(Activation::Replaced));
        assert_eq!(p.current.entry, 0);
        assert_eq!(p.incoming.as_ref().unwrap().entry, 0);
        assert_eq!(p.weight, 0.25);
    }
    #[test]
    fn immediate_blend_promotes_and_invalid_advance_is_atomic() {
        let mut p = Crossfade::new(c(0));
        let mut target = c(1);
        target.duration = 0.0;
        p.request(target, true).unwrap();
        assert!(p.advance(f32::NAN).is_err());
        assert_eq!(p.current.frame, 3.0);
        assert_eq!(p.weight, 0.0);
        p.advance(0.0).unwrap();
        assert_eq!(p.current.entry, 1);
        assert_eq!(p.current.frame, 0.0);
        assert!(p.incoming.is_none());
    }
}
