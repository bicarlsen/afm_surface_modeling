//! Model surfaces of AFM measurements.
pub mod frame;
pub mod geometry;
mod spatial;
pub mod stl;

#[cfg(feature = "cli")]
pub mod cli;

#[macro_export]
macro_rules! vector {
    ($x:expr$(,)?) => {
        $crate::vector_1d!($x; in _)
    };
    ($x:expr; in $in:ty) => {
        $crate::vector_1d!($x; in $in)
    };
    ($x:expr, $y:expr $(,)?) => {
        $crate::vector_2d!($x, $y; in _)
    };
    ($x:expr, $y:expr; in $in:ty) => {
        $crate::vector_2d!($x, $y; in $in)
    };
    ($x:expr, $y:expr, $z:expr $(,)?) => {
        $crate::vector_3d!($x, $y, $z; in _)
    };
    ($x:expr, $y:expr, $z:expr; in $in:ty) => {
        $crate::vector_3d!($x, $y, $z; in $in)
    };
}

#[macro_export]
macro_rules! coordinate {
    ($x:expr $(,)?) => {
        $crate::coordinate_1d!($x; in _)
    };
    ($x:expr; in $in:ty) => {
        $crate::coordinate_1d!($xl in $in)
    };
    ($x:expr, $y:expr $(,)?) => {
        $crate::coordinate_2d!($x, $y; in _)
    };
    ($x:expr, $y:expr; in $in:ty) => {
        $crate::coordinate_2d!($x, $y; in $in)
    };
    ($x:expr, $y:expr, $z:expr $(,)?) => {
        $crate::coordinate_3d!($x, $y, $z; in _)
    };
    ($x:expr, $y:expr, $z:expr; in $in:ty) => {
        $crate::coordinate_3d!($x, $y, $z; in $in)
    };
}
