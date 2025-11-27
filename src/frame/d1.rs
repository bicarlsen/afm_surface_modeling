//! # Acknowledgements
//! Inspired heavily by [`sguaba`](https://docs.rs/sguaba/latest/sguaba/index.html).
//! Much of this code is copy-pasted from it.

pub use coordinate::Coordinate;
pub use math::Translation;
pub use vector::Vector;

type Point1 = nalgebra::Point1<f64>;
type Vector1 = nalgebra::Vector1<f64>;

pub mod vector {
    use super::Vector1;
    use std::marker::PhantomData;

    /// Quickly construct a [`Vector`].
    ///
    /// ```rust
    /// # use bric_afm_surface_modeling::{vector, frame::d1::Vector};
    /// struct MyFrame;
    /// let v1: Vector<MyFrame> = vector!{ 1. };
    /// let v2 = vector!{ 1.; in MyFrame };
    /// ```
    #[macro_export]
    macro_rules! vector_1d {
        ($x:expr $(,)?) => {
            $crate::vector_1d!($x; in _)
        };
        ($x:expr; in $in:ty) => {
            $crate::frame::d1::Vector::<$in>::build($x)
        };
    }

    /// Defines a vector (i.e., direction with magnitude) in the coordinate system specified by `In`.
    pub struct Vector<In> {
        /// x
        pub(crate) inner: Vector1,
        system: PhantomData<In>,
    }

    impl<In> Vector<In> {
        pub(crate) fn from_nalgebra_vector(value: Vector1) -> Self {
            Self {
                inner: value,
                system: PhantomData::<In>,
            }
        }

        /// Constructs a [`Vector`] at the given (x) Cartesian point in the [`CoordinateSystem`]
        /// `In`.
        pub fn build(x: f64) -> Self {
            Self::from_nalgebra_vector(Vector1::new(x))
        }

        /// Constructs a vector in coordinate system `In` whose components are all 0.
        ///
        /// This is the [additive identity][id] for `In` under vector addition, meaning adding this
        /// vector to any coordinate or vector in `In` will yield the origin coordinate or vector
        /// unchanged.
        ///
        /// [id]: https://en.wikipedia.org/wiki/Zero_element#Additive_identities
        #[must_use]
        pub fn zero() -> Self {
            Self {
                inner: Vector1::zeros(),
                system: PhantomData::<In>,
            }
        }
    }
}

pub mod coordinate {
    use super::Point1;
    use std::{cmp, fmt, marker::PhantomData};

    #[cfg(any(test, feature = "approx"))]
    use approx::{AbsDiffEq, RelativeEq};

    #[macro_export]
    macro_rules! coordinate_1d {
        ($x:expr $(,)?) => {
            $crate::coordinate_1d!($x; in _)
        };
        ($x:expr; in $in:ty) => {
            $crate::frame::d1::Coordinate::<$in>::build($x)
        };
    }

    /// A point within a reference frame.
    pub struct Coordinate<In> {
        pub(crate) point: Point1,
        system: PhantomData<In>,
    }

    impl<In> Coordinate<In> {
        pub(crate) fn from_nalgebra_point(p: Point1) -> Self {
            Self {
                point: p,
                system: PhantomData,
            }
        }

        /// Constructs a coordinate at the given (x) Cartesian point in the [`CoordinateSystem`]
        /// `In`.
        #[must_use]
        pub fn build(x: f64) -> Self {
            Self::from_nalgebra_point(Point1::new(x))
        }

        /// Constructs a coordinate at the origin of the coordinate system `In`.
        #[must_use]
        pub fn origin() -> Self {
            Self {
                point: Point1::origin(),
                system: PhantomData,
            }
        }
    }

    impl<In> Default for Coordinate<In> {
        fn default() -> Self {
            Self::origin()
        }
    }

    impl<In> Clone for Coordinate<In> {
        fn clone(&self) -> Self {
            *self
        }
    }
    impl<In> Copy for Coordinate<In> {}

    impl<In> cmp::PartialEq<Self> for Coordinate<In> {
        fn eq(&self, other: &Self) -> bool {
            self.point.eq(&other.point)
        }
    }

    impl<In> cmp::Eq for Coordinate<In> {}

    impl<In> cmp::PartialOrd for Coordinate<In> {
        fn partial_cmp(&self, other: &Self) -> Option<cmp::Ordering> {
            Some(self.point.x.total_cmp(&other.point.x))
        }
    }

    impl<In> cmp::Ord for Coordinate<In> {
        fn cmp(&self, other: &Self) -> cmp::Ordering {
            self.point.x.total_cmp(&other.point.x)
        }
    }

    #[cfg(any(test, feature = "approx"))]
    impl<In> AbsDiffEq<Self> for Coordinate<In> {
        type Epsilon = <f64 as AbsDiffEq>::Epsilon;

        fn default_epsilon() -> Self::Epsilon {
            <f64 as AbsDiffEq>::default_epsilon()
        }

        fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
            // NOTE: this measures whether the absolute difference in any _one_ coordinate is off
            // by more than epsilon, not whether the magnitude of the vector between the coordinates is
            // below epsilon.
            self.point.abs_diff_eq(&other.point, epsilon)
        }
    }

    #[cfg(any(test, feature = "approx"))]
    impl<In> RelativeEq for Coordinate<In> {
        fn default_max_relative() -> Self::Epsilon {
            Point1::default_max_relative()
        }

        fn relative_eq(
            &self,
            other: &Self,
            epsilon: Self::Epsilon,
            max_relative: Self::Epsilon,
        ) -> bool {
            self.point.relative_eq(&other.point, epsilon, max_relative)
        }
    }

    impl<In> fmt::Debug for Coordinate<In> {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            #[derive(Debug)]
            struct T<'a> {
                #[allow(dead_code)]
                point: &'a Point1,
            }

            let Self { point, system: _ } = &self;
            fmt::Debug::fmt(&T { point }, f)
        }
    }
}

pub mod math {
    use super::{Vector, coordinate::Coordinate};
    use nalgebra::Translation1;
    use std::{
        marker::PhantomData,
        ops::{Mul, Neg},
    };

    pub struct Translation<From, To> {
        pub(crate) inner: Translation1<f64>,
        pub(crate) from: PhantomData<From>,
        pub(crate) to: PhantomData<To>,
    }

    // manual impls of Clone and Copy to avoid requiring In: Copy + Clone
    impl<From, To> Clone for Translation<From, To> {
        fn clone(&self) -> Self {
            *self
        }
    }
    impl<From, To> Copy for Translation<From, To> {}

    impl<From, To> Translation<From, To> {
        /// # Safety
        /// if you construct a transform incorrectly, it allows moving between different
        /// type-enforced coordinate systems without performing the correct conversions, leading to a
        /// defeat of type safety.
        #[must_use]
        pub unsafe fn new(translation: Vector<From>) -> Self {
            Self {
                inner: Translation1::from(translation.inner),
                from: PhantomData::<From>,
                to: PhantomData::<To>,
            }
        }

        /// Asserts that the transform from `From` to `To` is one that returns the original point or
        /// vector when applied.
        ///
        /// # Safety
        ///
        /// This allows you to claim that the "correct" transform between the coordinate systems `From`
        /// and `To` is the identity function. If this is _not_ the correct transform, then this allows
        /// moving values between different coordinate system types without adjusting the values
        /// correctly, leading to a defeat of their type safety.
        #[must_use]
        pub unsafe fn identity() -> Self {
            unsafe { Self::new(Vector::zero()) }
        }

        /// Returns the equal-but-opposite transform to this one.
        ///
        /// That is, a transform _from_ the [`CoordinateSystem`] `To` _into_ the coordinate system
        /// `From`.
        #[must_use]
        pub fn inverse(&self) -> Translation<To, From> {
            Translation::<To, From> {
                inner: self.inner.inverse(),
                from: PhantomData,
                to: PhantomData,
            }
        }
    }

    impl<From, To> Translation<From, To> {
        /// Transforms an element in [`CoordinateSystem`] `From` into `To`.
        ///
        /// <div class="warning">
        ///
        /// Note that this transformation behaves differently for vectors than it does for coordinates.
        /// Following the convention in computer vision, a vector defines a displacement _without an
        /// explicit origin_. Thus, when transformed into a different coordinate system the
        /// displacement points in a different direction _but retains its length_. In other words,
        /// vectors are only subjected to the rotation part of the transform.
        ///
        /// Note further that a bearing is transformed exactly the way it would be if it were a unit
        /// vector in the direction of the bearing.
        ///
        /// </div>
        #[doc(alias = "apply")]
        pub fn transform<T>(&self, in_from: T) -> <T as Mul<Self>>::Output
        where
            T: Mul<Self>,
        {
            in_from * *self
        }

        /// Transforms an element in [`CoordinateSystem`] `To` into `From`.
        ///
        /// This is equivalent to (but more efficient than) first inverting the transform with
        /// [`Translation::inverse`] and then calling [`Translation::transform`].
        ///
        /// <div class="warning">
        ///
        /// Note that this transformation behaves differently for vectors than it does for coordinates.
        /// Following the convention in computer vision, a vector defines a displacement _without an
        /// explicit origin_. Thus, when transformed into a different coordinate system the
        /// displacement points in a different direction _but retains its length_. In other words,
        /// vectors are only subjected to the rotation part of the transform.
        ///
        /// Note further that a bearing is transformed exactly the way it would be if it were a unit
        /// vector in the direction of the bearing.
        ///
        /// </div>
        #[doc(alias = "undo")]
        pub fn inverse_transform<T>(&self, in_to: T) -> <Self as Mul<T>>::Output
        where
            Self: Mul<T>,
        {
            *self * in_to
        }
    }

    impl<From, To> Neg for Translation<From, To> {
        type Output = Translation<To, From>;

        fn neg(self) -> Self::Output {
            self.inverse()
        }
    }

    impl<From, To> Mul<Translation<From, To>> for Coordinate<From> {
        type Output = Coordinate<To>;

        fn mul(self, rhs: Translation<From, To>) -> Self::Output {
            Coordinate::from_nalgebra_point(rhs.inner.inverse_transform_point(&self.point))
        }
    }

    impl<From, To> Mul<Coordinate<To>> for Translation<From, To> {
        type Output = Coordinate<From>;

        fn mul(self, rhs: Coordinate<To>) -> Self::Output {
            Coordinate::from_nalgebra_point(self.inner.transform_point(&rhs.point))
        }
    }

    // Translation<From, Over> * Translation<Over, To> -> Translation<From, To>
    //
    // like for Rotation, a Translation is a matrix multiply. the same ordering of the operands
    // should hold for Translation as did for Rotation to end up with the columns and rows
    // adding up, so we maintain the order used there.
    impl<From, Over, To> Mul<Translation<Over, To>> for Translation<From, Over> {
        type Output = Translation<From, To>;

        fn mul(self, rhs: Translation<Over, To>) -> Self::Output {
            Self::Output {
                inner: self.inner * rhs.inner,
                from: PhantomData::<From>,
                to: PhantomData::<To>,
            }
        }
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::{coordinate_1d as coordinate, vector_1d as vector};

    #[test]
    fn ident() {
        struct F0;
        struct F1;
        let f0_to_f1 = unsafe { Translation::identity() };

        let f0_pt = Coordinate::<F0>::origin();
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(1.; in F1));
    }

    #[test]
    fn simple() {
        struct F0;
        struct F1;

        let f1_origin = vector!(0.; in F0);
        let f0_to_f1 = unsafe { Translation::new(f1_origin) };

        let f0_pt = coordinate!(0.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(1.; in F1));
    }
}
