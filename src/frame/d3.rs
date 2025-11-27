//! # Acknowledgements
//! Inspired heavily by [`sguaba`](https://docs.rs/sguaba/latest/sguaba/index.html).
//! Much of this code is copy-pasted from it.

pub use coordinate::Coordinate;
pub use math::{Orientation, RigidBodyTransform, Rotation};
pub use vector::Vector;

pub(crate) type Point3 = nalgebra::Point3<f64>;
pub(crate) type Vector3 = nalgebra::Vector3<f64>;
type Quaternion = nalgebra::Quaternion<f64>;
type UnitQuaternion = nalgebra::Unit<Quaternion>;
type Isometry3 = nalgebra::Isometry3<f64>;

pub mod vector {
    use crate::frame::d2;

    use super::Vector3;
    use std::marker::PhantomData;

    /// Quickly construct a [`Vector`].
    ///
    /// ```rust
    /// # use bric_afm_surface_modeling::{vector, frame::d3::Vector};
    /// struct MyFrame;
    /// let v1: Vector<MyFrame> = vector!{ 1., 2., 3. };
    /// let v2 = vector!{ 1., 2., 3.; in MyFrame };
    /// ```
    #[macro_export]
    macro_rules! vector_3d {
        ($x:expr, $y:expr, $z:expr $(,)?) => {
            $crate::vector_3d!($x, $y, $z; in _)
        };
        ($x:expr, $y:expr, $z:expr; in $in:ty) => {
            $crate::frame::d3::Vector::<$in>::build($x, $y, $z)
        };
    }

    /// Defines a vector (i.e., direction with magnitude) in the coordinate system specified by `In`.
    pub struct Vector<In> {
        /// x, y, z
        pub(crate) inner: Vector3,
        system: PhantomData<In>,
    }

    impl<In> Vector<In> {
        pub(crate) fn from_nalgebra_vector(value: Vector3) -> Self {
            Self {
                inner: value,
                system: PhantomData::<In>,
            }
        }

        /// Constructs a [`Vector`] at the given (x, y, z) Cartesian point in the [`CoordinateSystem`]
        /// `In`.
        pub fn build(x: f64, y: f64, z: f64) -> Self {
            Self::from_nalgebra_vector(Vector3::new(x, y, z))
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
                inner: Vector3::zeros(),
                system: PhantomData,
            }
        }

        pub fn lift_from(vector: d2::Vector<In>) -> Self {
            Self {
                inner: vector.inner.push(0.),
                system: PhantomData,
            }
        }
    }
}

pub mod coordinate {
    use super::Point3;
    use std::{cmp, fmt, marker::PhantomData};

    #[cfg(any(test, feature = "approx"))]
    use approx::{AbsDiffEq, RelativeEq};

    #[macro_export]
    macro_rules! coordinate_3d {
        ($x:expr, $y:expr, $z:expr $(,)?) => {
            $crate::coordinate_3d!($x, $y, $z; in _)
        };
        ($x:expr, $y:expr, $z:expr; in $in:ty) => {
            $crate::frame::d3::Coordinate::<$in>::build($x, $y, $z)
        };
    }

    /// A point within a reference frame.
    pub struct Coordinate<In> {
        pub(crate) point: Point3,
        system: PhantomData<In>,
    }

    impl<In> Coordinate<In> {
        pub(crate) fn from_nalgebra_point(p: Point3) -> Self {
            Self {
                point: p,
                system: PhantomData,
            }
        }

        /// Constructs a coordinate at the given (x, y, z) Cartesian point in the [`CoordinateSystem`]
        /// `In`.
        #[must_use]
        pub fn build(x: f64, y: f64, z: f64) -> Self {
            Self::from_nalgebra_point(Point3::new(x, y, z))
        }

        /// Constructs a coordinate at the origin of the coordinate system `In`.
        #[must_use]
        pub fn origin() -> Self {
            Self {
                point: Point3::origin(),
                system: PhantomData,
            }
        }
    }

    impl<In> Default for Coordinate<In> {
        fn default() -> Self {
            Self::origin()
        }
    }

    impl<In> cmp::PartialEq<Self> for Coordinate<In> {
        fn eq(&self, other: &Self) -> bool {
            self.point.eq(&other.point)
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
            Point3::default_max_relative()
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
                point: &'a Point3,
            }

            let Self { point, system: _ } = &self;
            fmt::Debug::fmt(&T { point }, f)
        }
    }
}

pub mod math {
    use super::{Isometry3, UnitQuaternion, Vector, coordinate::Coordinate};
    use nalgebra::Translation3;
    use std::{
        fmt,
        marker::PhantomData,
        ops::{Mul, Neg},
    };
    use uom::{
        ConstZero,
        si::{angle::radian, f64::Angle},
    };

    #[cfg(any(test, feature = "approx"))]
    use approx::{AbsDiffEq, RelativeEq};

    pub struct Rotation<From, To> {
        /// This is _actually_ the rotation from `To` into `From`, because that's a much more natural
        /// constructor. This means that what we store here is equivalent to a rotation matrix whose
        /// rows are `From` and columns are `To` (rather than the other way around). If we want convert
        /// a vector `x` from `From` to `To`, we can't do a straight matrix multiplication of the
        /// (equivalent) rotation matrix in `inner` with `x`, because that would yield (From x To) *
        /// (From x 1), which doesn't math. Instead, we need to matrix multiply the _inverse_ (which is
        /// transpose for a rotation matrix) of `inner` with `x`, which does work:
        ///
        /// ```text
        /// (From x To)-1 * (From x 1)
        /// (To x From) * (From x 1)
        /// (To x 1)
        /// ```
        ///
        /// In other words, we have to apply `inverse_transform`, not `transform`, for all conversions
        /// `From` -> `To`. If we want to go the other way (`To` -> `From`), we need to apply
        /// `transform`. You'll see this across the `impl Mul`s further down.
        pub(crate) inner: UnitQuaternion,
        pub(crate) from: PhantomData<From>,
        pub(crate) to: PhantomData<To>,
    }

    impl<From, To> Rotation<From, To> {
        /// # Safety
        ///
        /// Calling this method asserts that the provided rotation represents a correct way to
        /// transform any input from `From` to `To` (and crucially, that no translation is needed). If
        /// this is _not_ the correct transform, then this allows moving values between different
        /// coordinate system types without adjusting the values correctly, leading to a defeat of
        /// their type safety.
        pub unsafe fn from_axis_angle(axis: &Vector<From>, angle: impl Into<Angle>) -> Self {
            let norm = nalgebra::UnitVector3::new_normalize(axis.inner);
            Self {
                inner: UnitQuaternion::from_axis_angle(&norm, angle.into().get::<radian>()),
                from: PhantomData::<From>,
                to: PhantomData::<To>,
            }
        }

        /// Asserts that the rotational transform from `From` to `To` is one that returns the original
        /// point or vector when applied.
        ///
        /// # Safety
        ///
        /// Like [`RigidBodyTransform::identity`], this allows you to claim that the "correct"
        /// rotational transform between the coordinate systems `From` and `To` is the identity
        /// function (and that no translation is needed). If this is _not_ the correct transform, then
        /// this allows moving values between different coordinate system types without adjusting the
        /// values correctly, leading to a defeat of their type safety.
        #[must_use]
        pub unsafe fn identity() -> Self {
            Self {
                inner: UnitQuaternion::identity(),
                from: PhantomData::<From>,
                to: PhantomData::<To>,
            }
        }
    }

    impl<From, To> PartialEq<Self> for Rotation<From, To> {
        fn eq(&self, other: &Self) -> bool {
            self.inner.eq(&other.inner)
        }
    }

    impl<From, To> fmt::Display for Rotation<From, To> {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "Quaternion: {}", self.inner)
        }
    }

    #[cfg(any(test, feature = "approx"))]
    impl<From, To> AbsDiffEq<Self> for Rotation<From, To> {
        type Epsilon = <f64 as AbsDiffEq>::Epsilon;

        fn default_epsilon() -> Self::Epsilon {
            UnitQuaternion::default_epsilon()
        }

        fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
            self.inner.abs_diff_eq(&other.inner, epsilon)
        }
    }

    #[cfg(any(test, feature = "approx"))]
    impl<From, To> RelativeEq for Rotation<From, To> {
        fn default_max_relative() -> Self::Epsilon {
            UnitQuaternion::default_max_relative()
        }

        fn relative_eq(
            &self,
            other: &Self,
            epsilon: Self::Epsilon,
            max_relative: Self::Epsilon,
        ) -> bool {
            self.inner.relative_eq(&other.inner, epsilon, max_relative)
        }
    }

    pub(crate) struct ObjectCoordinateSystem;

    /// Defines the orientation of an object in [`CoordinateSystem`] `In`.
    pub struct Orientation<In> {
        pub(crate) inner: Rotation<In, ObjectCoordinateSystem>,
    }

    impl<In> Orientation<In> {
        pub fn from_axis_angle(axis: &Vector<In>, angle: impl Into<Angle>) -> Self {
            Self {
                // SAFETY: the object coordinate system is implictly defined, and so if we're told this
                // is the orientation of the object/body axes, then so be it.
                inner: unsafe { Rotation::from_axis_angle(axis, angle) },
            }
        }

        /// Constructs a rotation into [`CoordinateSystem`] `To` such that `self` has an orientation of
        /// zero in `To` (ie, [`Orientation::aligned`]).
        ///
        /// Less informally, if this rotation is applied to this `Orientation<In>`, it will yield
        /// [`Orientation::aligned`] as `Orientation<To>`.
        ///
        /// Conversely, if the inverse of this rotation is applied to [`Orientation::aligned`] for
        /// `Orientation<To>`, it will yield this `Orientation<In>`.
        ///
        /// Or, alternatively phrased, this yields a transformation that
        ///
        /// 1. takes a coordinate, vector, or orientation observed by the object with this orientation
        ///    in the coordinate system `In`; and
        /// 2. returns that coordinate or vector as if it were observed in a coordinate system (`To`)
        ///    where this `Orientation<In>` is [`Orientation::aligned`].
        ///
        /// Or, if you prefer a more mathematical description: this defines the pose of the whole
        /// coordinate system `To` _in_ `In`.
        ///
        /// # Safety
        ///
        /// <div class="warning">
        ///
        /// This method allows you to end up with erroneous transforms if you're not careful.
        ///
        /// Specifically in the case of `Orientation`, you are also asserting that _only_ rotation (ie,
        /// no translation) is needed to convert from `In` to `To`.
        ///
        /// </div>
        #[must_use]
        pub unsafe fn map_as_zero_in<To>(self) -> Rotation<In, To> {
            Rotation {
                inner: self.inner.inner,
                from: self.inner.from,
                to: PhantomData::<To>,
            }
        }

        /// Constructs an orientation that is aligned with the axes of the [`CoordinateSystem`] `In`.
        ///
        /// That is equivalent to calling [`Orientation::from_tait_bryan_angles`] with all
        /// zero values.
        #[must_use]
        pub fn aligned() -> Self {
            Self::from_axis_angle(&Vector::build(0., 0., 1.), Angle::ZERO)
        }
    }

    impl<In> Default for Orientation<In> {
        fn default() -> Self {
            Self::aligned()
        }
    }

    pub struct RigidBodyTransform<From, To> {
        pub(crate) inner: Isometry3,
        pub(crate) from: PhantomData<From>,
        pub(crate) to: PhantomData<To>,
    }

    // manual impls of Clone and Copy to avoid requiring From / To: Copy + Clone
    impl<From, To> Clone for RigidBodyTransform<From, To> {
        fn clone(&self) -> Self {
            *self
        }
    }
    impl<From, To> Copy for RigidBodyTransform<From, To> {}

    impl<From, To> RigidBodyTransform<From, To> {
        /// # Safety
        /// if you construct a transform incorrectly, it allows moving between different
        /// type-enforced coordinate systems without performing the correct conversions, leading to a
        /// defeat of type safety.
        #[must_use]
        pub unsafe fn new(translation: Vector<From>, rotation: Rotation<From, To>) -> Self {
            Self {
                inner: Isometry3::from_parts(Translation3::from(translation.inner), rotation.inner),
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
            unsafe { Self::new(Vector::zero(), Rotation::identity()) }
        }

        /// Returns the equal-but-opposite transform to this one.
        ///
        /// That is, a transform _from_ the [`CoordinateSystem`] `To` _into_ the coordinate system
        /// `From`.
        #[must_use]
        pub fn inverse(&self) -> RigidBodyTransform<To, From> {
            RigidBodyTransform::<To, From> {
                inner: self.inner.inverse(),
                from: PhantomData,
                to: PhantomData,
            }
        }
    }

    impl<From, To> RigidBodyTransform<From, To> {
        /// Transforms an element in `From` into `To`.
        ///
        /// <div class="warning">
        ///
        /// Note that this transformation behaves differently for vectors than it does for coordinates.
        /// Following the convention in computer vision, a vector defines a displacement _without an
        /// explicit origin_. Thus, when transformed into a different coordinate system the
        /// displacement points in a different direction _but retains its length_. In other words,
        /// vectors are only subjected to the rotation part of the transform.
        ///
        /// </div>
        #[doc(alias = "apply")]
        pub fn transform<T>(&self, in_from: T) -> <T as Mul<Self>>::Output
        where
            T: Mul<Self>,
        {
            in_from * *self
        }

        /// Transforms an element in `To` into `From`.
        ///
        /// This is equivalent to (but more efficient than) first inverting the transform with
        /// [`RigidBodyTransform::inverse`] and then calling [`RigidBodyTransform::transform`].
        ///
        /// <div class="warning">
        ///
        /// Note that this transformation behaves differently for vectors than it does for coordinates.
        /// Following the convention in computer vision, a vector defines a displacement _without an
        /// explicit origin_. Thus, when transformed into a different coordinate system the
        /// displacement points in a different direction _but retains its length_. In other words,
        /// vectors are only subjected to the rotation part of the transform.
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

    impl<From, To> Neg for RigidBodyTransform<From, To> {
        type Output = RigidBodyTransform<To, From>;

        fn neg(self) -> Self::Output {
            self.inverse()
        }
    }

    // recall from the docs on `Rotation.inner` that conversions of `From` -> `To` use _inverse_
    // transforms, and conversions from `To` -> `From` use regular `transform`.
    //
    // further recall that we want to have eliminated "dimensions" be adjacent in the input to match
    // matrix expectations (ie, (m × n)(n × p) = (m × p)).

    // Coordinate<From> * Rotation<From, To> -> Coordinate<To>
    impl<From, To> Mul<Rotation<From, To>> for Coordinate<From> {
        type Output = Coordinate<To>;

        fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
            Coordinate::from_nalgebra_point(rhs.inner.inverse_transform_point(&self.point))
        }
    }

    // Rotation<From, To> * Coordinate<To> -> Coordinate<From>
    impl<From, To> Mul<Coordinate<To>> for Rotation<From, To> {
        type Output = Coordinate<From>;

        fn mul(self, rhs: Coordinate<To>) -> Self::Output {
            Coordinate::from_nalgebra_point(self.inner.transform_point(&rhs.point))
        }
    }

    impl<From, To> Mul<Rotation<From, To>> for Vector<From> {
        type Output = Vector<To>;

        fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
            Vector::from_nalgebra_vector(rhs.inner.inverse_transform_vector(&self.inner))
        }
    }

    impl<From, To> Mul<Vector<To>> for Rotation<From, To> {
        type Output = Vector<From>;

        fn mul(self, rhs: Vector<To>) -> Self::Output {
            Vector::from_nalgebra_vector(self.inner.transform_vector(&rhs.inner))
        }
    }

    impl<From, To> Mul<RigidBodyTransform<From, To>> for Coordinate<From> {
        type Output = Coordinate<To>;

        fn mul(self, rhs: RigidBodyTransform<From, To>) -> Self::Output {
            Coordinate::from_nalgebra_point(rhs.inner.inverse_transform_point(&self.point))
        }
    }

    impl<From, To> Mul<Coordinate<To>> for RigidBodyTransform<From, To> {
        type Output = Coordinate<From>;

        fn mul(self, rhs: Coordinate<To>) -> Self::Output {
            Coordinate::from_nalgebra_point(self.inner.transform_point(&rhs.point))
        }
    }

    impl<From, To> Mul<RigidBodyTransform<From, To>> for Vector<From> {
        type Output = Vector<To>;

        fn mul(self, rhs: RigidBodyTransform<From, To>) -> Self::Output {
            Vector::from_nalgebra_vector(rhs.inner.inverse_transform_vector(&self.inner))
        }
    }

    impl<From, To> Mul<Vector<To>> for RigidBodyTransform<From, To> {
        type Output = Vector<From>;

        fn mul(self, rhs: Vector<To>) -> Self::Output {
            Vector::from_nalgebra_vector(self.inner.transform_vector(&rhs.inner))
        }
    }

    // RigidBodyTransform<From, Over> * RigidBodyTransform<Over, To> -> RigidBodyTransform<From, To>
    //
    // like for Rotation, a RigidBodyTransform is a matrix multiply. the same ordering of the operands
    // should hold for RigidBodyTransform as did for Rotation to end up with the columns and rows
    // adding up, so we maintain the order used there.
    impl<From, Over, To> Mul<RigidBodyTransform<Over, To>> for RigidBodyTransform<From, Over> {
        type Output = RigidBodyTransform<From, To>;

        fn mul(self, rhs: RigidBodyTransform<Over, To>) -> Self::Output {
            Self::Output {
                inner: self.inner * rhs.inner,
                from: PhantomData::<From>,
                to: PhantomData::<To>,
            }
        }
    }

    // RigidBodyTransform<From, Over> * Rotation<Over, To> -> RigidBodyTransform<From, To>
    //
    // here, too, the same ordering of the operands to the matrix multiply hold
    impl<From, Over, To> Mul<Rotation<Over, To>> for RigidBodyTransform<From, Over> {
        type Output = RigidBodyTransform<From, To>;

        fn mul(self, rhs: Rotation<Over, To>) -> Self::Output {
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
    use crate::{coordinate_3d as coordinate, vector_3d as vector};
    use approx::assert_relative_eq;
    use std::f64::consts::FRAC_PI_2;
    use uom::si::{angle::radian, f64::Angle};

    #[test]
    fn ident() {
        struct F0;
        struct F1;
        let f0_to_f1 = unsafe { RigidBodyTransform::identity() };

        let f0_pt = Coordinate::<F0>::origin();
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1., 0., 0.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(1., 0., 0.; in F1));

        let f0_pt = coordinate!(0., 1., 0.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(0., 1., 0.; in F1));

        let f0_pt = coordinate!(0., 0., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(0., 0., 1.; in F1));

        let f0_pt = coordinate!(1., 1., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(1., 1., 1.; in F1));
    }

    #[test]
    fn translation_only() {
        struct F0;
        struct F1;

        let f1_origin = vector!(0., 0., 1.; in F0);
        let f0_to_f1 = unsafe {
            RigidBodyTransform::new(f1_origin, Orientation::aligned().map_as_zero_in::<F1>())
        };

        let f0_pt = coordinate!(0., 0., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1., 0., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, coordinate!(1., 0., 0.; in F1));
    }

    #[test]
    fn rotation_only() {
        struct F0;
        struct F1;

        let rot_axis = vector!(0., 0., 1.; in F0);
        let rot_angle = Angle::new::<radian>(FRAC_PI_2);
        let f1_orientation = Orientation::<F0>::from_axis_angle(&rot_axis, rot_angle);
        let f0_to_f1 = unsafe {
            RigidBodyTransform::new(Vector::zero(), f1_orientation.map_as_zero_in::<F1>())
        };

        let f1_pt = Coordinate::<F0>::origin() * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1., 0., 0.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_relative_eq!(f1_pt, coordinate!(0., -1., 0.; in F1));
    }

    #[test]
    fn simple() {
        struct F0;
        struct F1;

        let rot_axis = vector!(0., 0., 1.; in F0);
        let rot_angle = Angle::new::<radian>(FRAC_PI_2);
        let f1_orientation = Orientation::<F0>::from_axis_angle(&rot_axis, rot_angle);
        let f1_origin = vector!(0., 0., 1.; in F0);
        let f0_to_f1 =
            unsafe { RigidBodyTransform::new(f1_origin, f1_orientation.map_as_zero_in::<F1>()) };

        let f0_pt = coordinate!(0., 0., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_eq!(f1_pt, Coordinate::<F1>::origin());

        let f0_pt = coordinate!(1., 0., 1.; in F0);
        let f1_pt = f0_pt * f0_to_f1;
        assert_relative_eq!(f1_pt, coordinate!(0., -1., 0.; in F1));
    }
}
