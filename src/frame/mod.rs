use std::ops::Mul;

pub mod d1;
pub mod d2;
pub mod d3;

struct Transform<From, To> {
    inner: d3::RigidBodyTransform<From, To>,
}

// manual impls of Clone and Copy to avoid requiring From/To: Copy + Clone
impl<From, To> Clone for Transform<From, To> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<From, To> Copy for Transform<From, To> {}

#[cfg(test)]
impl<From, To> Transform<From, To> {
    /// # Safety
    ///
    /// Calling this method asserts that the provided translation and rotation
    /// represents a correct way to transform any input from `From` to `To`.
    /// If this is _not_ the correct transform, then this allows moving values between different
    /// coordinate system types without adjusting the values correctly, leading to a defeat of
    /// their type safety.
    pub unsafe fn new(
        translation: d2::Translation<From, To>,
        rotation: d3::Rotation<From, To>,
    ) -> Self {
        let translation = d2::Vector::from_nalgebra_vector(translation.inner.vector);
        let inner =
            unsafe { d3::RigidBodyTransform::new(d3::Vector::lift_from(translation), rotation) };

        Self { inner }
    }
}

impl<From, To> Mul<Transform<From, To>> for d3::Coordinate<From> {
    type Output = d3::Coordinate<To>;

    fn mul(self, rhs: Transform<From, To>) -> Self::Output {
        self * rhs.inner
    }
}

impl<From, To> Mul<d3::Coordinate<To>> for Transform<From, To> {
    type Output = d3::Coordinate<From>;

    fn mul(self, rhs: d3::Coordinate<To>) -> Self::Output {
        self.inner * rhs
    }
}

impl<From, To> Mul<Transform<From, To>> for d3::Vector<From> {
    type Output = d3::Vector<To>;

    fn mul(self, rhs: Transform<From, To>) -> Self::Output {
        self * rhs.inner
    }
}

impl<From, To> Mul<d3::Vector<To>> for Transform<From, To> {
    type Output = d3::Vector<From>;

    fn mul(self, rhs: d3::Vector<To>) -> Self::Output {
        self.inner * rhs
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::{coordinate, vector};
    use approx::assert_relative_eq;
    use std::f64::consts::FRAC_PI_2;
    use uom::si::{angle::radian, f64::Angle};

    #[test]
    fn basic() {
        #[derive(Debug)]
        struct F0;
        #[derive(Debug)]
        struct F1;

        let f1_translation = unsafe { d2::Translation::new(vector!(1., 0.)) };
        let f1_orientation = d3::Orientation::<F0>::from_axis_angle(
            &vector!(0., 0., 1.),
            Angle::new::<radian>(FRAC_PI_2),
        );

        let f0_to_f1 =
            unsafe { Transform::new(f1_translation, f1_orientation.map_as_zero_in::<F1>()) };

        let f0_pt = coordinate!(0.,0.,0.; in F0);
        assert_relative_eq!(f0_pt * f0_to_f1, coordinate!(0., 1., 0.));

        let f0_pt = coordinate!(1.,0.,0.; in F0);
        assert_relative_eq!(f0_pt * f0_to_f1, coordinate!(0., 0., 0.));

        let f0_pt = coordinate!(1.,1.,0.; in F0);
        assert_relative_eq!(f0_pt * f0_to_f1, coordinate!(1., 0., 0.));

        let f1_pt = coordinate!(0., 0., 0.; in F1);
        assert_relative_eq!(f0_to_f1 * f1_pt, coordinate!(1., 0., 0.));

        let f1_pt = coordinate!(0., 1., 0.; in F1);
        assert_relative_eq!(f0_to_f1 * f1_pt, coordinate!(0., 0., 0.));

        let f1_pt = coordinate!(1., 1., 0.; in F1);
        assert_relative_eq!(
            f0_to_f1 * f1_pt,
            coordinate!(0., 1., 0.),
            epsilon = 2. * f64::EPSILON
        );
    }
}
