//! The extended Kalman filter: the state and its covariance, a prediction with each IMU reading
//! and a correction with each reading of another sensor.
use crate::model::{
    Covariance, ImuReading, InputJacobian, PITCH, PITCH_LIMIT, RECEIVER_ERROR, ROLL, STATES, State, YAW,
    input_jacobian, rate_of_change, state_jacobian, wrapped,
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
    /// Seconds: how long the receiver's slow error in down takes to forget all but e⁻¹ of itself.
    /// It wanders about nothing, as a first-order Gauss–Markov error does, where every other state
    /// keeps what it has. Infinite, it forgets nothing.
    pub receiver_time_constant: f64,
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
///
/// The covariance has in it what the accelerometer's bias, which it considers and does not
/// estimate, does to the state: see [`Considered`].
#[derive(Debug, Clone, PartialEq)]
pub struct Filter {
    state: State,
    covariance: Covariance,
    /// The accelerometer's bias, on its three axes.
    bias: Considered<3>,
    /// The reading it is predicted with, while it is held across a gap.
    held: Option<Hold>,
}

impl Filter {
    /// A filter at `state`, its error of covariance `covariance`, that considers no bias of the
    /// accelerometer.
    pub fn new(state: State, covariance: Covariance) -> Result<Self, String> {
        Self::considering(state, covariance, Considered::none())
    }

    /// A filter at `state` whose error is of covariance `covariance` besides what the
    /// accelerometer's bias, `bias`, has made of it: its covariance is that and Γ·V·Γᵀ.
    pub fn considering(state: State, covariance: Covariance, bias: Considered<3>) -> Result<Self, String> {
        let covariance = covariance + bias.covariance();
        check(&state, &covariance)?;
        Ok(Self { state, covariance, bias, held: None })
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    pub fn covariance(&self) -> &Covariance {
        &self.covariance
    }

    /// The accelerometer's bias, as the filter considers it.
    pub fn bias(&self) -> &Considered<3> {
        &self.bias
    }

    /// Hold the reading it was last predicted with across a gap, from here until
    /// [`Filter::release`], as `Hold` says. That reading was the mean over `span` seconds before
    /// where the filter is, and moved the state over them.
    pub fn hold(&mut self, noise: &ProcessNoise, span: f64) {
        self.held = Some(Hold::new(noise, &input_jacobian(&self.state), span));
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
    /// Ã at the end of an Euler step from there, so that what the covariance had is carried as far
    /// as the state is. What the step adds is first order: (Q + G·N·Gᵀ)·dt, for Q the states'
    /// densities, N the IMU's, and G at the state the step starts from, the step's slope in the
    /// reading to the first order in dt, where Heun's own is G·dt + (Ã·G + G̃)·dt²/2; at 400 Hz the
    /// difference is 3.6e-5 of it. The IMU's error over a step is that of its reading: white noise
    /// read at 1/dt has the variance N/dt, and moves the state by G·e·dt, of variance G·N·Gᵀ·dt.
    /// Across a gap, where a reading is held, the reading's error is one for the whole gap, and the
    /// covariance gains what `Hold` says in place of G·N·Gᵀ·dt. The accelerometer's bias, which is
    /// the same in every reading, moves the state by G_f·b·dt, G_f the columns of G for the
    /// specific force, and the covariance gains what [`Considered::step`] says of it.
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
        let mut transition =
            Covariance::identity() + (motion + ahead_motion) * (dt / 2.0) + ahead_motion * motion * (dt * dt / 2.0);
        // The receiver's slow error, which no motion moves, keeps e^(−dt/τ) of itself.
        let kept = (-dt / noise.receiver_time_constant).exp();
        state[RECEIVER_ERROR] *= kept;
        transition[(RECEIVER_ERROR, RECEIVER_ERROR)] *= kept;
        let mut covariance =
            transition * self.covariance * transition.transpose() + Covariance::from_diagonal(&noise.states) * dt;
        let mut bias = self.bias.clone();
        bias.step(&mut covariance, &transition, &(input.fixed_columns::<3>(0) * dt));
        let mut held = self.held.clone();
        match &mut held {
            Some(held) => held.step(&mut covariance, &transition, &input, dt),
            None => covariance += input * noise.imu() * input.transpose() * dt,
        }
        let covariance = symmetric(covariance);
        check(&state, &covariance)?;
        (self.state, self.covariance, self.bias, self.held) = (state, covariance, bias, held);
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
        jacobian: &SMatrix<f64, M, STATES>,
        noise: &SMatrix<f64, M, M>,
        gate: f64,
    ) -> Result<(), Refusal> {
        self.correct_only(innovation, jacobian, noise, gate, &[true; STATES])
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
        jacobian: &SMatrix<f64, M, STATES>,
        noise: &SMatrix<f64, M, M>,
        gate: f64,
        corrected: &[bool; STATES],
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
        self.follow(state, covariance, &residual);
        Ok(())
    }

    /// Take `state` for the state, where its error is `follows` times the error the filter had,
    /// A, and an error of its own, of covariance `own`, independent of that: the covariance
    /// becomes A·P·Aᵀ + `own`, positive definite if `own` is where A lets go, and how the state
    /// depends on what it considers A·Γ. What it cannot take, it does not, and says why.
    pub fn take(&mut self, state: State, follows: &Covariance, own: &Covariance) -> Result<(), String> {
        let mut state = state;
        wrap(&mut state);
        let covariance = symmetric(follows * self.covariance * follows.transpose() + own);
        check(&state, &covariance)?;
        self.follow(state, covariance, follows);
        Ok(())
    }

    /// Take `state` and `covariance`, where the state's error is `follows` times its error before:
    /// so too is how it depends on everything it considers.
    fn follow(&mut self, state: State, covariance: Covariance, follows: &Covariance) {
        (self.state, self.covariance) = (state, covariance);
        self.bias.follow(follows);
        if let Some(held) = &mut self.held {
            held.follow(follows);
        }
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

/// Something the filter considers and does not estimate, as the Schmidt filter considers a
/// parameter: an error of `K` numbers, the same at every step, of a known variance V, that moves
/// the state. The filter carries how its state's error depends on it, Γ, from what it was when the
/// filter began to consider it. Over a step whose transition is Φ, in which it moves the state by
/// D times itself, Γ ← Φ·Γ + D, and the covariance gains what it adds, D·V·Dᵀ, and the covariance
/// of that with what it had already done, Φ·Γ·V·Dᵀ and its transpose: so that the covariance less
/// Γ·V·Γᵀ is carried as if it were not there. After a correction or a take, where the state's error
/// is A times its error before, (I − K·H) for a correction, so is how it depends on this: Γ ← A·Γ.
/// Its uncertainty is counted, and it is not estimated, as the tilt is not for the heading.
#[derive(Debug, Clone, PartialEq)]
pub struct Considered<const K: usize> {
    variance: SMatrix<f64, K, K>,
    slope: SMatrix<f64, STATES, K>,
}

impl<const K: usize> Considered<K> {
    /// An error of variance `variance` that has so far moved the state by `slope` times itself.
    pub fn new(variance: SMatrix<f64, K, K>, slope: SMatrix<f64, STATES, K>) -> Self {
        Self { variance, slope }
    }

    /// Nothing: an error of no variance, that has not moved the state.
    pub fn none() -> Self {
        Self::new(SMatrix::zeros(), SMatrix::zeros())
    }

    /// V.
    pub fn variance(&self) -> &SMatrix<f64, K, K> {
        &self.variance
    }

    /// Γ.
    pub fn slope(&self) -> &SMatrix<f64, STATES, K> {
        &self.slope
    }

    /// Γ·V·Γᵀ: what it has made of the state's covariance.
    pub fn covariance(&self) -> Covariance {
        symmetric(self.slope * self.variance * self.slope.transpose())
    }

    /// Over a step whose transition is `transition`, in which it moves the state by `moves` times
    /// itself: add to `covariance` what it makes of the step.
    fn step(&mut self, covariance: &mut Covariance, transition: &Covariance, moves: &SMatrix<f64, STATES, K>) {
        let carried = transition * self.slope;
        let with_state = carried * self.variance * moves.transpose();
        *covariance += with_state + with_state.transpose() + moves * self.variance * moves.transpose();
        self.slope = carried + moves;
    }

    /// The state's error is now `follows` times what it was.
    fn follow(&mut self, follows: &Covariance) {
        self.slope = follows * self.slope;
    }
}

/// A reading held across a gap in the IMU's readings, as the filter carries it.
///
/// The readings lost in a gap were each the mean of what the IMU felt over its own interval; the
/// one before the gap is held in their place. Its own error is one error for the whole gap, not a
/// new one at each step, and holding it misses how the specific force and the rates change
/// through the gap: two things considered (see [`Considered`]). The error moves the state by G·dt
/// a step, and the change, at a steady rate, by G·τ·dt, with τ the time from the moment the reading
/// stands for, the middle of its interval, to the middle of the step. The error had moved the
/// state already, over the reading's own interval T, as white noise of the same variance: so its Γ
/// begins at G·T, and the change's at nothing, since over the reading's own interval it is as much
/// before its middle as after. In place of the IMU's white noise, at each step the covariance gains
/// what the error and the change make of it.
#[derive(Debug, Clone, PartialEq)]
struct Hold {
    /// The reading's error on each of its numbers, the accelerometer's three and then the
    /// gyroscope's, of variance R; and how fast each changes, of variance M.
    error: Considered<6>,
    change: Considered<6>,
    /// τ where the filter is, in seconds.
    since: f64,
}

impl Hold {
    /// The reading that moved the state through `input` over the `span` seconds before: a mean
    /// over them, so that its variance is the IMU's noise density over the span, and standing for
    /// their middle.
    fn new(noise: &ProcessNoise, input: &InputJacobian, span: f64) -> Self {
        let change = [noise.jerk; 3].into_iter().chain([noise.angular_acceleration; 3]);
        Self {
            error: Considered::new(noise.imu() / span, input * span),
            change: Considered::new(SMatrix::from_diagonal(&SVector::from_iterator(change)), SMatrix::zeros()),
            since: span / 2.0,
        }
    }

    /// Step across `dt` seconds of the gap, where the state moves by `transition` and changes with
    /// the reading as `input`: add to `covariance` what the error and the change make of the step.
    fn step(&mut self, covariance: &mut Covariance, transition: &Covariance, input: &InputJacobian, dt: f64) {
        self.error.step(covariance, transition, &(input * dt));
        self.change.step(covariance, transition, &(input * (dt * (self.since + dt / 2.0))));
        self.since += dt;
    }

    /// The state's error is now `follows` times what it was.
    fn follow(&mut self, follows: &Covariance) {
        self.error.follow(follows);
        self.change.follow(follows);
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
