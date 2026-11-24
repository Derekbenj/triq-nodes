//! The extended Kalman filter: the state and its covariance, a prediction with each IMU reading
//! and a correction with each reading of another sensor.
use crate::model::{
    Covariance, ImuReading, PITCH, PITCH_LIMIT, ROLL, State, YAW, input_jacobian, rate_of_change, state_jacobian,
    wrapped,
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
}

impl Filter {
    pub fn new(state: State, covariance: Covariance) -> Result<Self, String> {
        check(&state, &covariance)?;
        Ok(Self { state, covariance })
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    pub fn covariance(&self) -> &Covariance {
        &self.covariance
    }

    /// Move on `dt` seconds, with `reading` held over them: the reading is the mean of what the
    /// IMU felt over the interval before it.
    ///
    /// The state takes a step of Heun's method, x + (f(x, u) + f(x + f(x, u)·dt, u))·dt/2, which
    /// is right to the second order in dt for an input held over the step, where Euler's
    /// x + f(x, u)·dt is right to the first: halving dt quarters what it leaves out, where
    /// Euler's halves it. Its covariance is carried by the
    /// linearised motion's transition to second order, Ad = I + A·dt + A²·dt²/2, with A at the
    /// state the step starts from, and gains (Q + G·N·Gᵀ)·dt, for Q the states' densities and N
    /// the IMU's. The IMU's error over a step is that of its reading, held: white noise read at
    /// 1/dt has the variance N/dt, and moves the state by G·e·dt, of variance G·N·Gᵀ·dt.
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
        let transition = Covariance::identity() + motion * dt + motion * motion * (dt * dt / 2.0);
        let imu = SVector::<f64, 6>::from_iterator([noise.accelerometer; 3].into_iter().chain([noise.gyroscope; 3]));
        let added = (Covariance::from_diagonal(&noise.states)
            + input * SMatrix::<f64, 6, 6>::from_diagonal(&imu) * input.transpose())
            * dt;
        let covariance = symmetric(transition * self.covariance * transition.transpose() + added);
        check(&state, &covariance)?;
        (self.state, self.covariance) = (state, covariance);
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
        (self.state, self.covariance) = (state, covariance);
        Ok(())
    }

    /// Hold the variance of `state` at no less than `variance`. Raising one variance adds a
    /// positive semidefinite matrix, uncertainty in that state alone, so the covariance stays
    /// positive definite.
    pub fn hold_at_least(&mut self, state: usize, variance: f64) {
        if self.covariance[(state, state)] < variance {
            self.covariance[(state, state)] = variance;
        }
    }

    /// Take `values` for the `N` states from `first` on, with `covariance` for them, and let go of
    /// what the filter held of how they go with the rest: their covariances with every other
    /// state are zero after. The covariance stays positive definite, as two blocks of a positive
    /// definite one are. What it cannot take, it does not, and says why.
    pub fn replace<const N: usize>(
        &mut self,
        first: usize,
        values: &SVector<f64, N>,
        covariance: &SMatrix<f64, N, N>,
    ) -> Result<(), String> {
        let mut state = self.state;
        state.fixed_rows_mut::<N>(first).copy_from(values);
        wrap(&mut state);
        let mut whole = self.covariance;
        whole.fixed_rows_mut::<N>(first).fill(0.0);
        whole.fixed_columns_mut::<N>(first).fill(0.0);
        whole.fixed_view_mut::<N, N>(first, first).copy_from(&symmetric(*covariance));
        check(&state, &whole)?;
        (self.state, self.covariance) = (state, whole);
        Ok(())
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
