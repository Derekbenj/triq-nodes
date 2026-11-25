//! The extended Kalman filter: the state and its covariance, a prediction with each IMU reading
//! and a correction with each reading of another sensor.
use crate::model::{
    Covariance, ImuReading, InputJacobian, PITCH, PITCH_LIMIT, ROLL, State, YAW, input_jacobian, rate_of_change,
    state_jacobian, wrapped,
};
use nalgebra::{SMatrix, SVector};

/// What moves the state that its motion does not say: as densities, so that what a second adds
/// to the covariance is the same in whatever steps the second is taken.
#[derive(Debug, Clone, PartialEq)]
pub struct ProcessNoise {
    /// The variance each state gains in a second besides its motion: its unit squared per second.
    pub states: State,
    /// The accelerometer's white noise: (m/s²)² per hertz. A reading of an IMU that reads f times
    /// a second has f times this as its variance.
    pub accelerometer: f64,
    /// The gyroscope's white noise: (rad/s)² per hertz.
    pub gyroscope: f64,
    /// How fast the specific force may change, on each axis, as a variance: (m/s³)². It is what a
    /// reading held across a gap misses.
    pub jerk: f64,
    /// How fast the rates may change, on each axis: (rad/s²)².
    pub angular_acceleration: f64,
}

impl ProcessNoise {
    /// The IMU's white noise on each of a reading's numbers, the accelerometer's three and then
    /// the gyroscope's, per hertz.
    fn imu(&self) -> SMatrix<f64, 6, 6> {
        SMatrix::from_diagonal(&SVector::from_iterator([self.accelerometer; 3].into_iter().chain([self.gyroscope; 3])))
    }
}

/// Why a correction was not made.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    /// The reading is further from what was expected than the gate: this many standard
    /// deviations of its innovation, √(νᵀS⁻¹ν).
    Improbable(f64),
    /// The correction could not be made, or would leave a state or covariance that is no use.
    Unusable(String),
}

/// A state and its covariance. Each is checked when it changes: the state is finite and short of
/// the pitch limit, and the covariance finite, symmetric and positive definite. A step that would
/// leave either otherwise is not taken.
#[derive(Debug, Clone, PartialEq)]
pub struct Filter {
    state: State,
    covariance: Covariance,
    /// The reading it is predicted with, while it is held across a gap.
    held: Option<Held>,
}

impl Filter {
    pub fn new(state: State, covariance: Covariance) -> Result<Self, String> {
        check(&state, &covariance)?;
        Ok(Self { state, covariance, held: None })
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    pub fn covariance(&self) -> &Covariance {
        &self.covariance
    }

    /// Hold the reading it is predicted with across a gap, from here until [`Filter::release`], as
    /// `Held` says. The IMU's readings were coming `rate` times a second, and the one held
    /// stands for the moment `since` seconds before where the filter is: the middle of its
    /// interval.
    pub fn hold(&mut self, noise: &ProcessNoise, rate: f64, since: f64) {
        self.held = Some(Held::new(noise, rate, since));
    }

    /// End a hold. The covariance has in it all that the held reading's error and its change did.
    pub fn release(&mut self) {
        self.held = None;
    }

    pub fn holding(&self) -> bool {
        self.held.is_some()
    }

    /// Move on `dt` seconds, with `reading` held over them: the reading is the mean of what the
    /// IMU felt over the interval before it.
    ///
    /// The state takes a step of Heun's method, x + (f(x, u) + f(x + f(x, u)·dt, u))·dt/2, which
    /// is right to the second order in dt for an input held over the step, where Euler's
    /// x + f(x, u)·dt is right to the first: halving dt quarters what it leaves out, where
    /// Euler's halves it. Its covariance is carried by the step's own Jacobian in the state,
    /// Φ = I + dt·(A + Ã)/2 + dt²·Ã·A/2, with A the motion's at the state the step starts from and
    /// Ã at the end of an Euler step from there, so that the covariance is carried as far as the
    /// state is; and it gains (Q + G·N·Gᵀ)·dt, for Q the states' densities, N the IMU's, and G at
    /// the state the step starts from, which is the step's own slope in the reading to the first
    /// order in dt. The IMU's error over a step is that of its reading: white noise read at 1/dt
    /// has the variance N/dt, and moves the state by G·e·dt, of variance G·N·Gᵀ·dt. Across a gap,
    /// where a reading is held, the reading's error is one for the whole gap, and the covariance
    /// gains what `Held` says in place of G·N·Gᵀ·dt.
    pub fn predict(&mut self, reading: &ImuReading, dt: f64, noise: &ProcessNoise) -> Result<(), String> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("a step of {dt} s: it must be more than 0"));
        }
        if !reading.specific_force.iter().chain(reading.rates.iter()).all(|value| value.is_finite()) {
            return Err(format!("the IMU reading {reading:?} is not a number"));
        }
        let motion = state_jacobian(&self.state, reading);
        let input = input_jacobian(&self.state);
        let rate = rate_of_change(&self.state, reading);
        let ahead = self.state + rate * dt;
        let mut state = self.state + (rate + rate_of_change(&ahead, reading)) * (dt / 2.0);
        wrap(&mut state);
        // The Jacobian of Heun's step: with Ã the motion's at the Euler end,
        // I + dt·(A + Ã)/2 + dt²·Ã·A/2.
        let ahead_motion = state_jacobian(&ahead, reading);
        let transition =
            Covariance::identity() + (motion + ahead_motion) * (dt / 2.0) + ahead_motion * motion * (dt * dt / 2.0);
        let mut covariance =
            transition * self.covariance * transition.transpose() + Covariance::from_diagonal(&noise.states) * dt;
        let mut held = self.held.clone();
        match &mut held {
            Some(held) => held.step(&mut covariance, &transition, &input, dt),
            None => covariance += input * noise.imu() * input.transpose() * dt,
        }
        let covariance = symmetric(covariance);
        check(&state, &covariance)?;
        (self.state, self.covariance, self.held) = (state, covariance, held);
        Ok(())
    }

    /// Correct by a reading that is `innovation` from what was expected, ν = z − h(x), where h
    /// changes with the state as `jacobian`, H, and the reading has the covariance `noise`, R.
    ///
    /// The innovation's covariance is S = H·P·Hᵀ + R. A reading more than `gate` standard
    /// deviations of it away, √(νᵀS⁻¹ν), is refused. Otherwise the gain is K = P·Hᵀ·S⁻¹, found by
    /// solving S·Kᵀ = H·P with S's Cholesky factor rather than by inverting S, and
    ///
    /// ```text
    /// x ← x + K·ν
    /// P ← (I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ
    /// ```
    ///
    /// Joseph's form of the covariance: with e the state's error and v the reading's, the error
    /// after is (I − K·H)·e − K·v, whose covariance this is for any gain. It is a sum of two
    /// positive semidefinite terms, so rounding cannot make it negative. The shorter (I − K·H)·P,
    /// equal to it only for the exact optimal gain, takes a small variance as the difference of
    /// two large ones, and a reading far more precise than the state leaves it to rounding.
    pub fn correct<const M: usize>(
        &mut self,
        innovation: &SVector<f64, M>,
        jacobian: &SMatrix<f64, M, 12>,
        noise: &SMatrix<f64, M, M>,
        gate: f64,
    ) -> Result<(), Refusal> {
        self.correct_only(innovation, jacobian, noise, gate, &[true; 12])
    }

    /// Correct as [`Filter::correct`] does, but only the states `corrected` says: the gain's rows
    /// of the others are zero, so the reading moves those states not at all, and their variances
    /// only as their covariances with the corrected ones change.
    ///
    /// The innovation's covariance S keeps the whole H: the reading is gated, and the gain worked
    /// out, knowing everything that moves what it reads. The covariance after is Joseph's, which
    /// holds for any gain, so it stays the covariance of the error after this one. The filter is
    /// told less than the reading could tell it, and is not told anything that is not so.
    pub fn correct_only<const M: usize>(
        &mut self,
        innovation: &SVector<f64, M>,
        jacobian: &SMatrix<f64, M, 12>,
        noise: &SMatrix<f64, M, M>,
        gate: f64,
        corrected: &[bool; 12],
    ) -> Result<(), Refusal> {
        let numbers = innovation.iter().chain(jacobian.iter()).chain(noise.iter());
        if !numbers.copied().all(f64::is_finite) {
            return Err(Refusal::Unusable(format!(
                "the reading's innovation {innovation:?}, its Jacobian or its noise is not a number"
            )));
        }
        let innovations = symmetric(jacobian * self.covariance * jacobian.transpose() + noise);
        let Some(factor) = innovations.cholesky() else {
            return Err(Refusal::Unusable(format!(
                "the innovation's covariance {innovations:?} is not positive definite"
            )));
        };
        let distance = innovation.dot(&factor.solve(innovation)).sqrt();
        if distance > gate {
            return Err(Refusal::Improbable(distance));
        }
        let mut gain = factor.solve(&(jacobian * self.covariance)).transpose();
        for (row, kept) in corrected.iter().enumerate() {
            if !kept {
                gain.row_mut(row).fill(0.0);
            }
        }
        let mut state = self.state + gain * innovation;
        wrap(&mut state);
        let residual = Covariance::identity() - gain * jacobian;
        let covariance = symmetric(residual * self.covariance * residual.transpose() + gain * noise * gain.transpose());
        check(&state, &covariance).map_err(Refusal::Unusable)?;
        let held = self.held.as_ref().map(|held| held.corrected(&residual));
        (self.state, self.covariance, self.held) = (state, covariance, held);
        Ok(())
    }

    /// Take `state` for the state, where its error is `follows` times the error the filter had,
    /// A, and an error of its own, of covariance `own`, independent of that: the covariance
    /// becomes A·P·Aᵀ + `own`, positive definite if `own` is where A lets go, and how the state
    /// depends on a reading held across a gap A·Γ. What it cannot take, it does not, and says why.
    pub fn take(&mut self, state: State, follows: &Covariance, own: &Covariance) -> Result<(), String> {
        let mut state = state;
        wrap(&mut state);
        let covariance = symmetric(follows * self.covariance * follows.transpose() + own);
        check(&state, &covariance)?;
        let held = self.held.as_ref().map(|held| held.corrected(follows));
        (self.state, self.covariance, self.held) = (state, covariance, held);
        Ok(())
    }

    /// Take `values` for the `N` states from `first` on, with `covariance` for them, and let go of
    /// what the filter held of how they go with the rest: their covariances with every other
    /// state are zero after, and so is how they depend on a reading held across a gap.
    pub fn replace<const N: usize>(
        &mut self,
        first: usize,
        values: &SVector<f64, N>,
        covariance: &SMatrix<f64, N, N>,
    ) -> Result<(), String> {
        let mut state = self.state;
        state.fixed_rows_mut::<N>(first).copy_from(values);
        let mut follows = Covariance::identity();
        follows.fixed_rows_mut::<N>(first).fill(0.0);
        let mut own = Covariance::zeros();
        own.fixed_view_mut::<N, N>(first, first).copy_from(covariance);
        self.take(state, &follows, &own)
    }
}

/// A reading held across a gap in the IMU's readings, as the filter carries it.
///
/// The readings lost in a gap were each the mean of what the IMU felt over its own interval; the
/// one before the gap is held in their place. Its own error is one error for the whole gap, not a
/// new one at each step, and holding it misses how the specific force and the rates change
/// through the gap. The filter carries how its state depends on each: Γ on the reading's error,
/// and Γ_m on a change at a steady rate, each from nothing where the gap begins. At each step of
/// dt, Γ ← Φ·Γ + G·dt and Γ_m ← Φ·Γ_m + G·τ·dt, with τ the time from the moment the reading stands
/// for, the middle of its interval, to the middle of the step. In place of the IMU's white noise
/// the covariance gains at each step what the error and the change add and their covariance with
/// the state, Γ·R and Γ_m·M, carried by the step: so that with nothing put in during the gap, at
/// its end it is the covariance stepped without the IMU's noise, and Γ·R·Γᵀ + Γ_m·M·Γ_mᵀ besides.
/// A correction within the gap takes what it reads out of the slopes as it takes it out of the
/// state's error: Γ ← (I − K·H)·Γ. The error and the change are consider parameters, as the tilt
/// is for the heading: their uncertainty is counted, and they are not estimated.
#[derive(Debug, Clone, PartialEq)]
struct Held {
    /// R: the variance of the held reading's error on each of its numbers, the accelerometer's
    /// three and then the gyroscope's.
    error_variance: SMatrix<f64, 6, 6>,
    /// M: the variance of how fast each changes.
    change_variance: SMatrix<f64, 6, 6>,
    /// Γ and Γ_m.
    error: InputJacobian,
    change: InputJacobian,
    /// τ where the filter is, in seconds.
    since: f64,
}

impl Held {
    /// A reading of an IMU that reads `rate` times a second, and so has `rate` times its noise
    /// density as its variance, standing for the moment `since` seconds back.
    fn new(noise: &ProcessNoise, rate: f64, since: f64) -> Self {
        let change = [noise.jerk; 3].into_iter().chain([noise.angular_acceleration; 3]);
        Self {
            error_variance: noise.imu() * rate,
            change_variance: SMatrix::from_diagonal(&SVector::from_iterator(change)),
            error: InputJacobian::zeros(),
            change: InputJacobian::zeros(),
            since,
        }
    }

    /// Step across `dt` seconds of the gap, where the state moves by `transition` and changes with
    /// the reading as `input`: add to `covariance` what the error and the change make of the step,
    /// with their covariance with the state carried by it.
    fn step(&mut self, covariance: &mut Covariance, transition: &Covariance, input: &InputJacobian, dt: f64) {
        let error = input * dt;
        let change = input * (dt * (self.since + dt / 2.0));
        let (r, m) = (&self.error_variance, &self.change_variance);
        let with_state = transition * (self.error * r * error.transpose() + self.change * m * change.transpose());
        *covariance +=
            with_state + with_state.transpose() + error * r * error.transpose() + change * m * change.transpose();
        self.error = transition * self.error + error;
        self.change = transition * self.change + change;
        self.since += dt;
    }

    /// What is left of the slopes when the state's error after is `residual` times its error
    /// before: I − K·H after a correction.
    fn corrected(&self, residual: &Covariance) -> Self {
        Self { error: residual * self.error, change: residual * self.change, ..self.clone() }
    }
}

/// Roll and yaw, from −π up to π. Pitch is held short of ±90° and is not wrapped.
fn wrap(state: &mut State) {
    state[ROLL] = wrapped(state[ROLL]);
    state[YAW] = wrapped(state[YAW]);
}

/// The mean of a matrix and its transpose: what rounding has taken from its symmetry, put back.
fn symmetric<const N: usize>(matrix: SMatrix<f64, N, N>) -> SMatrix<f64, N, N> {
    (matrix + matrix.transpose()) * 0.5
}

/// Why this state and covariance are no use, if they are not.
fn check(state: &State, covariance: &Covariance) -> Result<(), String> {
    if !state.iter().all(|value| value.is_finite()) {
        return Err(format!("the state {state:?} is not a number"));
    }
    if state[PITCH].abs() > PITCH_LIMIT {
        return Err(format!(
            "a pitch of {:.1}° is past the {:.0}° the filter works to",
            state[PITCH].to_degrees(),
            PITCH_LIMIT.to_degrees()
        ));
    }
    // Cholesky's factor reads one triangle only, and takes what is not a number for a number.
    if !covariance.iter().all(|value| value.is_finite())
        || covariance != &covariance.transpose()
        || covariance.cholesky().is_none()
    {
        return Err(format!("the covariance {covariance:?} is not finite, symmetric and positive definite"));
    }
    Ok(())
}
