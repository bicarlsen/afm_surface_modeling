use crate::frame::{d1, d2, d3};
use geo::Contains;
use rayon::iter::{IntoParallelRefIterator, ParallelIterator};
use std::{cmp, fmt, marker::PhantomData};

pub type Point1<In> = d1::Coordinate<In>;
pub type Point2<In> = d2::Coordinate<In>;
pub type Point3<In> = d3::Coordinate<In>;

/// Map of x-y coordinates to their z value.
///
/// # Notes
/// + Points are static. They can not be altered after construction.
pub(crate) struct PointMap<In> {
    /// x-y points
    domain: Vec<Point2<In>>,
    /// z points
    range: Vec<Point1<In>>,
    /// coordinate system
    system: PhantomData<In>,
}

impl<In> PointMap<In> {
    fn point_sort(a: &Point2<In>, b: &Point2<In>) -> cmp::Ordering {
        let mut ord = a.point.x.total_cmp(&b.point.x);
        if matches!(ord, cmp::Ordering::Equal) {
            ord = a.point.y.total_cmp(&b.point.y)
        }
        ord
    }

    /// # Returns
    /// `(self, index map)` where each item in the index map indicates
    /// which elemnt should be paced at that location to sort the points.
    /// e.g. `[0, 2, 4, 3, 1]` means the element at index
    /// + 0 is in the correct location
    /// + 2 should be placed at index 1
    /// + 4 should be placed at index 2
    /// + 3 is in the correct location
    /// + 1 should be place at index 4
    fn _new_with_map(points: Vec<(Point2<In>, Point1<In>)>) -> (Self, Vec<usize>) {
        let mut idx_map = (0..points.len()).collect::<Vec<_>>();
        idx_map.sort_by(|a, b| Self::point_sort(&points[*a].0, &points[*b].0));
        let idx_map = idx_map;

        let (domain, range) = idx_map
            .iter()
            .map(|idx| points[*idx])
            .unzip::<_, _, Vec<_>, Vec<_>>();

        let mut pt_map = vec![0; idx_map.len()];
        for (dst, src) in idx_map.into_iter().enumerate() {
            pt_map[src] = dst;
        }

        (
            Self {
                domain,
                range,
                system: PhantomData,
            },
            pt_map,
        )
    }

    /// # Returns
    /// `(PointMap, index map)`
    pub fn from_points_with_map(points: Vec<Point3<In>>) -> (Self, Vec<usize>) {
        let points = points
            .into_iter()
            .map(|point| {
                (
                    Point2::build(point.point.x, point.point.y),
                    Point1::build(point.point.z),
                )
            })
            .collect::<Vec<_>>();

        Self::_new_with_map(points)
    }

    pub fn len(&self) -> usize {
        self.domain.len()
    }

    /// Get the z coordinate of the domain point.
    pub fn get(&self, coord: &Point2<In>) -> Option<&Point1<In>> {
        let start_idx = match self
            .domain
            .binary_search_by(|other| Self::point_sort(coord, other))
        {
            Ok(idx) => idx,
            Err(idx) => idx,
        };

        let idx = self
            .domain
            .iter()
            .take(start_idx)
            .position(|p| p == coord)?;
        self.range.get(idx)
    }

    pub fn iter_domain(&self) -> std::slice::Iter<'_, Point2<In>> {
        self.domain.iter()
    }

    pub fn iter_points<'a>(&'a self) -> PointMapIter<'a, In> {
        PointMapIter::new(&self.domain, &self.range)
    }

    pub fn remove(&mut self, index: usize) -> Point3<In> {
        let xy = self.domain.remove(index);
        let z = self.range.remove(index);
        Point3::build(xy.point.x, xy.point.y, z.point.x)
    }
}

impl<In> PartialEq for PointMap<In> {
    fn eq(&self, other: &Self) -> bool {
        if self.domain.len() != other.domain.len() {
            return false;
        }

        for (idx, xy) in self.domain.iter().enumerate() {
            let Some(idx_o) = other.domain.iter().position(|xy_o| xy_o == xy) else {
                return false;
            };

            if self.range[idx] != other.range[idx_o] {
                return false;
            }
        }

        true
    }
}

impl<In> fmt::Debug for PointMap<In> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self {
            domain,
            range,
            system: _,
        } = &self;

        f.debug_struct("PointMap")
            .field("domain", domain)
            .field("range", range)
            .finish()
    }
}

impl<In> fmt::Display for PointMap<In> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "[\n")?;
        for pt in self.iter_points() {
            write!(f, "\t{pt:?}\n")?;
        }
        write!(f, "\n]")
    }
}

pub struct PointMapIter<'a, In> {
    cursor: usize,
    domain: &'a Vec<Point2<In>>,
    range: &'a Vec<Point1<In>>,
}

impl<'a, In> PointMapIter<'a, In> {
    fn new(domain: &'a Vec<Point2<In>>, range: &'a Vec<Point1<In>>) -> Self {
        Self {
            cursor: 0,
            domain,
            range,
        }
    }
}

impl<'a, In> Iterator for PointMapIter<'a, In> {
    type Item = Point3<In>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.cursor >= self.domain.len() {
            return None;
        }

        let xy = self.domain[self.cursor].point;
        let z = self.range[self.cursor].point.x;
        self.cursor += 1;
        Some(Point3::build(xy.x, xy.y, z))
    }
}

pub struct Builder<In> {
    points: PointMap<In>,
    faces: Vec<FaceIndex>,
}

impl<In> Builder<In> {
    pub fn new(
        points: Vec<Point3<In>>,
        faces: Vec<impl Into<FaceIndex>>,
    ) -> Result<Self, error::Surface> {
        let faces = faces
            .into_iter()
            .map(|face| face.into())
            .collect::<Vec<FaceIndex>>();
        let points_len = points.len();
        let invalid = faces
            .iter()
            .enumerate()
            .filter_map(|(idx, face)| {
                (face.p1 >= points_len || face.p2 >= points_len || face.p3 >= points_len)
                    .then_some(idx)
            })
            .collect::<Vec<_>>();
        if !invalid.is_empty() {
            return Err(error::Surface::InvalidFaceIndex(invalid));
        }

        let mut invalid = vec![false; points_len];
        for face in faces.iter() {
            invalid[face.p1] = true;
            invalid[face.p2] = true;
            invalid[face.p3] = true;
        }
        let invalid = invalid
            .into_iter()
            .enumerate()
            .filter_map(|(idx, value)| (!value).then_some(idx))
            .collect::<Vec<_>>();
        if !invalid.is_empty() {
            return Err(error::Surface::PointIsNotFaceVertex(invalid));
        }
        // TODO: Validate points in a face are not colinear.

        let (points, pt_map) = PointMap::from_points_with_map(points);
        let mut faces = faces
            .into_iter()
            .map(|face| {
                let p1 = pt_map[face.p1];
                let p2 = pt_map[face.p2];
                let p3 = pt_map[face.p3];
                FaceIndex::new(p1, p2, p3)
            })
            .collect::<Vec<_>>();
        faces.sort();

        Ok(Self { points, faces })
    }

    pub fn build(self) -> Result<Surface<In>, error::Surface> {
        let mut duplicates = vec![];
        let mut marker = 0;
        for cursor in 0..(self.points.len() - 1) {
            if self.points.domain[cursor] != self.points.domain[cursor + 1] {
                if cursor != marker {
                    let group = (marker..=cursor).collect::<Vec<_>>();
                    duplicates.push(group);
                    marker = cursor + 1;
                } else {
                    marker += 1;
                }
            }
        }
        if !duplicates.is_empty() {
            for grp in duplicates.iter() {
                for idx in grp {
                    dbg!(&self.points.domain[*idx]);
                }
            }
            // return Err(error::Surface::DuplicatePoints { points: duplicates });
        }

        let face_map = self.face_map();
        let bounding_rect = self.bounding_rect();
        let face_rects = self.face_rects();
        let mut face_x_min = face_rects
            .iter()
            .enumerate()
            .map(|(idx, rect)| (idx, rect.min().x))
            .collect::<Vec<_>>();
        let mut face_x_max = face_rects
            .iter()
            .enumerate()
            .map(|(idx, rect)| (idx, rect.max().x))
            .collect::<Vec<_>>();
        let mut face_y_min = face_rects
            .iter()
            .enumerate()
            .map(|(idx, rect)| (idx, rect.min().y))
            .collect::<Vec<_>>();
        let mut face_y_max = face_rects
            .iter()
            .enumerate()
            .map(|(idx, rect)| (idx, rect.max().y))
            .collect::<Vec<_>>();
        face_x_min.sort_by(|a, b| a.1.total_cmp(&b.1));
        face_x_max.sort_by(|a, b| a.1.total_cmp(&b.1));
        face_y_min.sort_by(|a, b| a.1.total_cmp(&b.1));
        face_y_max.sort_by(|a, b| a.1.total_cmp(&b.1));
        let (face_x_min, coord_x_min) = face_x_min.into_iter().unzip();
        let (face_x_max, coord_x_max) = face_x_max.into_iter().unzip();
        let (face_y_min, coord_y_min) = face_y_min.into_iter().unzip();
        let (face_y_max, coord_y_max) = face_y_max.into_iter().unzip();
        Ok(Surface {
            points: self.points,
            faces: self.faces,
            face_map,
            bounding_rect,
            face_x_min,
            face_x_max,
            face_y_min,
            face_y_max,
            coord_x_min,
            coord_x_max,
            coord_y_min,
            coord_y_max,
            system: PhantomData,
        })
    }

    fn face_map(&self) -> Vec<Vec<usize>> {
        let mut face_map = Vec::with_capacity(self.points.len());
        (0..self.points.len()).for_each(|_| face_map.push(vec![]));
        for (idx, face) in self.faces.iter().enumerate() {
            face_map[face.p1].push(idx);
            face_map[face.p2].push(idx);
            face_map[face.p3].push(idx);
        }
        face_map
    }

    fn bounding_rect(&self) -> geo::Rect {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for pt in self.points.iter_domain().map(|pt| &pt.point) {
            if pt.x < min_x {
                min_x = pt.x;
            } else if pt.x > max_x {
                max_x = pt.x
            }

            if pt.y < min_y {
                min_y = pt.y;
            } else if pt.y > max_y {
                max_y = pt.y;
            }
        }

        let min = geo::coord! {x: min_x, y: min_y};
        let max = geo::coord! {x: max_x, y: max_y};
        geo::Rect::new(min, max)
    }

    fn face_rects(&self) -> Vec<geo::Rect> {
        self.faces
            .iter()
            .map(|face| {
                let p1 = self.points.domain[face.p1];
                let p2 = self.points.domain[face.p2];
                let p3 = self.points.domain[face.p3];
                let x_min = f64::min(f64::min(p1.point.x, p2.point.x), p3.point.x);
                let x_max = f64::max(f64::max(p1.point.x, p2.point.x), p3.point.x);
                let y_min = f64::min(f64::min(p1.point.y, p2.point.y), p3.point.y);
                let y_max = f64::max(f64::max(p1.point.y, p2.point.y), p3.point.y);

                let min = geo::coord! {x: x_min, y: y_min};
                let max = geo::coord! {x: x_max, y: y_max};
                geo::Rect::new(min, max)
            })
            .collect()
    }

    pub fn scale(&mut self, scale: f64) {
        self.points
            .domain
            .iter_mut()
            .for_each(|pt| pt.point *= scale);
        self.points
            .range
            .iter_mut()
            .for_each(|pt| pt.point *= scale);
    }

    pub fn remove_duplicates(&mut self, retain: RetainDuplicate) {
        let mut dups = Vec::new();
        let mut cursor = 0;
        let mut marker = 0;
        while cursor < self.points.len() - 1 {
            if self.points.domain[marker] == self.points.domain[cursor + 1] {
                cursor += 1;
            } else if cursor != marker {
                dups.push(marker..=cursor);
                cursor += 1;
                marker = cursor;
            } else {
                cursor += 1;
                marker = cursor;
            }
        }
        if cursor != marker {
            dups.push(marker..=cursor);
        }
        let idx_remove = dups
            .into_iter()
            .flat_map(|set| {
                let rng = set
                    .clone()
                    .enumerate()
                    .map(|(set_idx, idx)| (set_idx, self.points.range[idx]));
                let set_idx_retain = match retain {
                    RetainDuplicate::Max => rng
                        .max_by_key(|(_, rng)| *rng)
                        .map(|(set_idx, _)| set_idx)
                        .unwrap(),
                    RetainDuplicate::Min => rng
                        .min_by_key(|(_, rng)| *rng)
                        .map(|(set_idx, _)| set_idx)
                        .unwrap(),
                };

                set.enumerate()
                    .filter(|(set_idx, _)| *set_idx != set_idx_retain)
                    .map(|(_, idx)| idx)
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();

        let idx_map = (0..self.points.len())
            .map(|idx| match idx_remove.binary_search(&idx) {
                Ok(_) => None,
                Err(rem_idx) => Some(idx - rem_idx),
            })
            .collect::<Vec<_>>();

        for idx in idx_remove.iter().rev() {
            let _ = self.points.remove(*idx);
        }

        self.faces.retain(|face| {
            !idx_remove.contains(&face.p1)
                && !idx_remove.contains(&face.p2)
                && !idx_remove.contains(&face.p3)
        });

        for face in self.faces.iter_mut() {
            face.p1 = idx_map[face.p1].expect("point to be mapped");
            face.p2 = idx_map[face.p2].expect("point to be mapped");
            face.p3 = idx_map[face.p3].expect("point to be mapped");
        }
    }
}

/// A 2D surface.
/// The surface represents a function from $R^2$ to $R^1$ with no holes in the domain.
pub struct Surface<In> {
    points: PointMap<In>,
    faces: Vec<FaceIndex>,
    /// Map of points to faces that contain it.
    face_map: Vec<Vec<usize>>,
    /// Axis-aligned bounding rectangle of entire surface.
    bounding_rect: geo::Rect,
    // List of face indices sorted by min x coordinate.
    face_x_min: Vec<usize>,
    // List of face indices sorted by max x coordinate.
    face_x_max: Vec<usize>,
    // List of face indices sorted by min y coordinate.
    face_y_min: Vec<usize>,
    // List of face indices sorted by max y coordinate.
    face_y_max: Vec<usize>,
    // List of coordinates sorted by min x coordinate.
    coord_x_min: Vec<f64>,
    // List of coordinates sorted by max x coordinate.
    coord_x_max: Vec<f64>,
    // List of coordinates sorted by min y coordinate.
    coord_y_min: Vec<f64>,
    // List of coordinates sorted by max y coordinate.
    coord_y_max: Vec<f64>,
    system: PhantomData<In>,
}

impl<In> Surface<In> {
    pub fn builder(
        points: Vec<Point3<In>>,
        faces: Vec<impl Into<FaceIndex>>,
    ) -> Result<Builder<In>, error::Surface> {
        Builder::new(points, faces)
    }

    pub(crate) fn points(&self) -> &PointMap<In> {
        &self.points
    }

    pub fn faces(&self) -> &Vec<FaceIndex> {
        &self.faces
    }
}

pub enum RetainDuplicate {
    /// Retain duplicate point with maximum range (z).
    Max,
    /// Retain duplicate point with minimum range (z).
    Min,
}

impl<In> Surface<In>
where
    In: Send + Sync,
{
    /// # Returns
    /// If the given point may be on the bounding edge of the surface.
    fn coordinate_on_rect_boundary(&self, coordinate: d2::Coordinate<In>) -> bool {
        ((coordinate.point.x == self.bounding_rect.min().x
            || coordinate.point.x == self.bounding_rect.max().x)
            && (coordinate.point.y >= self.bounding_rect.min().y
                && coordinate.point.y <= self.bounding_rect.max().y))
            || ((coordinate.point.y == self.bounding_rect.min().y
                || coordinate.point.y == self.bounding_rect.max().y)
                && (coordinate.point.x >= self.bounding_rect.min().x
                    && coordinate.point.x <= self.bounding_rect.max().x))
    }

    /// # Returns
    /// Index of the matching face.
    ///
    /// # Notes
    /// + If a point belongs to multiple faces (i.e. is a vertex or on an edge)
    /// a random one is returned.
    fn face_by_coordinate(&self, coordinate: d2::Coordinate<In>) -> Option<usize> {
        type Matrix2 = nalgebra::Matrix2<f64>;

        // NB: vertex check must go before bouning rect check.
        // bounding rect returns false for points on an edge or vertex.
        if let Ok(idx) = self
            .points
            .domain
            .binary_search_by(|pt| PointMap::point_sort(pt, &coordinate))
        {
            return Some(self.face_map[idx][0]);
        }

        let p0 = coordinate;
        let coordinate_geo = geo::Coord {
            x: p0.point.x,
            y: p0.point.y,
        };
        if !self.bounding_rect.contains(&coordinate_geo)
            && !self.coordinate_on_rect_boundary(coordinate)
        {
            return None;
        }

        let mut idx_x_min = match self
            .coord_x_min
            .binary_search_by(|a| a.total_cmp(&p0.point.x))
        {
            Ok(idx) => idx,
            Err(idx) => idx,
        };
        let mut idx_x_max = match self
            .coord_x_max
            .binary_search_by(|a| a.total_cmp(&p0.point.x))
        {
            Ok(idx) => idx,
            Err(idx) => idx,
        };
        let mut idx_y_min = match self
            .coord_y_min
            .binary_search_by(|a| a.total_cmp(&p0.point.y))
        {
            Ok(idx) => idx,
            Err(idx) => idx,
        };
        let mut idx_y_max = match self
            .coord_y_max
            .binary_search_by(|a| a.total_cmp(&p0.point.y))
        {
            Ok(idx) => idx,
            Err(idx) => idx,
        };

        while idx_x_min < self.coord_x_min.len() - 1
            && self.coord_x_min[idx_x_min + 1] == p0.point.x
        {
            idx_x_min += 1;
        }
        while idx_x_max > 0 && self.coord_x_max[idx_x_max - 1] == p0.point.x {
            idx_x_max -= 1;
        }
        while idx_y_min < self.coord_y_min.len() - 1
            && self.coord_y_min[idx_y_min - 1] == p0.point.y
        {
            idx_y_min += 1;
        }
        while idx_y_max > 0 && self.coord_y_max[idx_y_max - 1] == p0.point.y {
            idx_y_max -= 1;
        }

        let mut faces = vec![false; self.faces.len()];
        self.face_x_min
            .iter()
            .take(idx_x_min)
            .for_each(|idx| faces[*idx] = true);
        self.face_x_max
            .iter()
            .take(idx_x_max)
            .for_each(|idx| faces[*idx] = false);
        self.face_y_min
            .iter()
            .skip(idx_y_min)
            .for_each(|idx| faces[*idx] = false);
        self.face_y_max
            .iter()
            .take(idx_y_max)
            .for_each(|idx| faces[*idx] = false);
        let mut faces = faces
            .into_iter()
            .enumerate()
            .filter_map(|(idx, valid)| valid.then_some(idx));

        faces.find(|idx| {
            let face = &self.faces[*idx];
            let p1 = &self.points.domain[face.p1].point;
            let p2 = &self.points.domain[face.p2].point;
            let p3 = &self.points.domain[face.p3].point;

            let v1 = p1 - p0.point;
            let v2 = p2 - p0.point;
            let m = Matrix2::from_row_iterator(vec![v1.x, v1.y, v2.x, v2.y].into_iter());
            if m.determinant() == 0. && v1.dot(&v2) < 0. {
                return true;
            }
            let v1 = p2 - p0.point;
            let v2 = p3 - p0.point;
            let m = Matrix2::from_row_iterator(vec![v1.x, v1.y, v2.x, v2.y].into_iter());
            if m.determinant() == 0. && v1.dot(&v2) < 0. {
                return true;
            }
            let v1 = p3 - p0.point;
            let v2 = p1 - p0.point;
            let m = Matrix2::from_row_iterator(vec![v1.x, v1.y, v2.x, v2.y].into_iter());
            if m.determinant() == 0. && v1.dot(&v2) < 0. {
                return true;
            }

            let p1 = geo::Coord { x: p1.x, y: p1.y };
            let p2 = geo::Coord { x: p2.x, y: p2.y };
            let p3 = geo::Coord { x: p3.x, y: p3.y };
            let tri = geo::Triangle(p1, p2, p3);
            tri.contains(&coordinate_geo)
        })
    }

    /// Calculate the height of a point on the surface.
    ///
    /// # Returns
    /// `None` if the point is not within the bounds of the surface.
    pub fn height(&self, coordinate: d2::Coordinate<In>) -> Option<f64> {
        let face = self.face_by_coordinate(coordinate)?;
        let (p1, p2, p3) = self.coordinates_of_face(face);
        let v1: d3::Vector3 = p1.point - p2.point;
        let v2: d3::Vector3 = p1.point - p3.point;
        let n: d3::Vector3 = v1.cross(&v2);
        let d = -n.dot(&p1.point.coords);

        let z = -(n.x * coordinate.point.x + n.y * coordinate.point.y + d) / n.z;
        Some(z)
    }

    /// Calculates the surface created by probing one surface over another.
    /// Points are clipped if the probe does not fully intersect the surface.
    ///
    /// # Args
    /// + `probe`: Probe surface.intersect with the surface to generate a new surface.
    /// e.g. If the prob is so large that it does not fully intersect with the surface
    /// at more than two points, a surface can not be constructed.
    /// + `points`: Points to probe on the surface.
    ///
    /// # Returns
    /// `Err` if the probe does not sufficiently intersect with the surface.
    fn height_probe_points<P>(
        &self,
        probe: &Surface<P>,
        points: &[d2::Coordinate<In>],
    ) -> Result<Surface<In>, InsufficientIntersection<In>>
    where
        P: Send + Sync,
    {
        let sample_pts = points
            .into_iter()
            .enumerate()
            .map(|(idx, ref_pt)| (idx, ref_pt, &probe.points.domain))
            .collect::<Vec<_>>();

        let (idx, points) = sample_pts
            .into_iter()
            .filter_map(|(idx, ref_pt, probe_pts)| {
                let probe_origin = d2::Vector::<In>::build(ref_pt.point.x, ref_pt.point.y);
                let ref_to_probe = unsafe { d2::Translation::new(probe_origin) };

                let height = probe_pts
                    .par_iter()
                    .map(|probe_pt| {
                        let ref_pt = ref_to_probe * *probe_pt;
                        let ref_h = self.height(ref_pt)?;
                        let probe_h = probe.height(*probe_pt)?;
                        Some(ref_h - probe_h)
                    })
                    .collect::<Option<Vec<_>>>()?;

                let height = height
                    .into_iter()
                    .max_by(|h1, h2| h1.total_cmp(h2))
                    .unwrap();

                let coord = d3::Coordinate::<In>::build(ref_pt.point.x, ref_pt.point.y, height);
                Some((idx, coord))
            })
            .collect::<(Vec<_>, Vec<_>)>();
        if points.len() < 3 {
            return Err(InsufficientIntersection {
                coordinates: points,
            });
        }

        let mut pt_map = vec![None; self.points.len()];
        for (dst, src) in idx.into_iter().enumerate() {
            let _ = pt_map[src].insert(dst);
        }

        let mut faces = self
            .faces
            // .par_iter()
            .iter()
            .filter(|face| {
                pt_map[face.p1].is_some() && pt_map[face.p2].is_some() && pt_map[face.p3].is_some()
            })
            .cloned()
            .collect::<Vec<_>>();

        for face in faces.iter_mut() {
            face.p1 = pt_map[face.p1].unwrap();
            face.p2 = pt_map[face.p2].unwrap();
            face.p3 = pt_map[face.p3].unwrap();
        }

        let mut islands = vec![true; points.len()];
        for face in faces.iter() {
            islands[face.p1] = false;
            islands[face.p2] = false;
            islands[face.p3] = false;
        }
        let pt_map = (0..points.len())
            .scan(0, |cursor, idx| {
                if islands[idx] {
                    Some(None)
                } else {
                    let dst = Some(*cursor);
                    *cursor += 1;
                    Some(dst)
                }
            })
            .collect::<Vec<_>>();

        let points = points
            .into_iter()
            .zip(islands)
            .filter_map(|(pt, island)| (!island).then_some(pt))
            .collect();
        for face in faces.iter_mut() {
            face.p1 = pt_map[face.p1].unwrap();
            face.p2 = pt_map[face.p2].unwrap();
            face.p3 = pt_map[face.p3].unwrap();
        }

        let surface = Builder::new(points, faces).unwrap();
        Ok(surface.build().unwrap())
    }

    /// Calculates the surface created by tracing one surface over another.
    /// Samples are taken at each vertex.
    /// Points are clipped if the probe does not fully intersect the surface.
    ///
    /// # Args
    /// + `probe`: Probe surface.intersect with the surface to generate a new surface.
    /// e.g. If the prob is so large that it does not fully intersect with the surface
    /// at more than two points, a surface can not be constructed.
    ///
    /// # Returns
    /// `Err` if the probe does not sufficiently intersect with the surface.
    pub fn height_probe<P>(
        &self,
        probe: &Surface<P>,
    ) -> Result<Surface<In>, InsufficientIntersection<In>>
    where
        P: Send + Sync,
    {
        self.height_probe_points(probe, &self.points.domain)
    }

    /// Calculates the surface created by probing one surface over another.
    /// This surface `grid` division lines evenly distributed along the
    /// x and y directions. A measurement is taken at each grid line intersection.
    /// Points are clipped if the probe does not fully intersect the surface.
    ///
    /// # Args
    /// + `probe`: Probe surface.intersect with the surface to generate a new surface.
    /// e.g. If the prob is so large that it does not fully intersect with the surface
    /// at more than two points, a surface can not be constructed.
    /// + `grid_x`: Number of grid divisions in both the x direction.
    /// + `grid_y`: Number of grid divisions in both the y direction.
    ///
    /// # Returns
    /// `Err` if the probe does not sufficiently intersect with the surface.
    pub fn height_probe_on_grid<P>(
        &self,
        probe: &Surface<P>,
        grid_x: usize,
        grid_y: usize,
    ) -> Result<Surface<In>, InsufficientIntersection<In>>
    where
        P: Send + Sync,
    {
        let mut points = Vec::<d2::coordinate::Coordinate<In>>::with_capacity(grid_x * grid_y);
        let step_x = self.bounding_rect.width() / grid_x as f64;
        let step_y = self.bounding_rect.height() / grid_y as f64;
        for idx_y in 0..grid_y {
            let pt_y = self.bounding_rect.min().y + step_y * (idx_y as f64 + 0.5);
            for idx_x in 0..grid_x {
                let pt_x = self.bounding_rect.min().x + step_x * (idx_x as f64 + 0.5);
                points.push(d2::coordinate::Coordinate::build(pt_x, pt_y));
            }
        }

        self.height_probe_points(probe, &points)
    }
}

pub struct InsufficientIntersection<In> {
    /// Valid coordinates that were obtained
    pub coordinates: Vec<Point3<In>>,
}

impl<In> fmt::Debug for InsufficientIntersection<In> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InsufficientIntersection")
            .field("coordinates", &self.coordinates)
            .finish()
    }
}

impl<In> Surface<In> {
    /// Domain coordinates (xy) associated with the given face.
    fn domain_coordinates_of_face(&self, face: usize) -> (&Point2<In>, &Point2<In>, &Point2<In>) {
        let face = &self.faces[face];
        (
            &self.points.domain[face.p1],
            &self.points.domain[face.p2],
            &self.points.domain[face.p3],
        )
    }

    /// Range coordinates (z) associated with the given face.
    fn range_coordinates_of_face(&self, face: usize) -> (&Point1<In>, &Point1<In>, &Point1<In>) {
        let face = &self.faces[face];
        (
            &self.points.range[face.p1],
            &self.points.range[face.p2],
            &self.points.range[face.p3],
        )
    }

    /// Range coordinates (z) associated with the given face.
    fn coordinates_of_face(&self, face: usize) -> (Point3<In>, Point3<In>, Point3<In>) {
        let (p1, p2, p3) = self.domain_coordinates_of_face(face);
        let (z1, z2, z3) = self.range_coordinates_of_face(face);
        let p1 = Point3::build(p1.point.x, p1.point.y, z1.point.x);
        let p2 = Point3::build(p2.point.x, p2.point.y, z2.point.x);
        let p3 = Point3::build(p3.point.x, p3.point.y, z3.point.x);
        (p1, p2, p3)
    }

    pub fn point_grid(&self, x_divs: usize, y_divs: usize) -> Vec<Point2<In>> {
        point_grid(&self.bounding_rect, x_divs, y_divs)
            .into_iter()
            .map(|(x, y)| Point2::<In>::build(x, y))
            .collect()
        // TODO: Filter points that aren't actually in the surface.
    }
}

impl<In> PartialEq for Surface<In> {
    fn eq(&self, other: &Self) -> bool {
        self.points == other.points && self.faces == other.faces

        // if self.faces.len() != other.faces.len() {
        //     return false;
        // }
        // if self.points != other.points {
        //     return false;
        // }

        // for face in 0..self.faces.len() {
        //     let (c1, c2, c3) = self.domain_coordinates_of_face(face);
        //     if (0..other.faces.len())
        //         .find(|face_o| {
        //             let (oc1, oc2, oc3) = other.domain_coordinates_of_face(*face_o);
        //             (c1 == oc1 && c2 == oc2 && c3 == oc3)
        //                 || (c1 == oc1 && c2 == oc3 && c3 == oc2)
        //                 || (c1 == oc2 && c2 == oc1 && c3 == oc3)
        //                 || (c1 == oc2 && c2 == oc3 && c3 == oc1)
        //                 || (c1 == oc3 && c2 == oc1 && c3 == oc2)
        //                 || (c1 == oc3 && c2 == oc2 && c3 == oc1)
        //         })
        //         .is_none()
        //     {
        //         return false;
        //     }
        // }

        // true
    }
}

impl<In> fmt::Debug for Surface<In> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self {
            points,
            faces,
            face_map: _,
            bounding_rect: _,
            face_x_min: _,
            face_x_max: _,
            face_y_min: _,
            face_y_max: _,
            coord_x_min: _,
            coord_x_max: _,
            coord_y_min: _,
            coord_y_max: _,
            system: _,
        } = &self;

        f.debug_struct("PointMap")
            .field("points", points)
            .field("faces", faces)
            .finish()
    }
}

// /// Calculates the surface created by tracing one surface over another.
// /// Samples are taken along a grid.
// ///
// /// # Args
// /// + `reference`: Reference surface.
// /// + `probe`: Probe surface.
// /// + `ref_divs`: Number of divisions of reference surface in the `(x, y)` direction.
// /// + `probe_divs`:  Number of divisions of probe surface in the `(x, y)` direction.
// ///
// /// # Divisons
// /// If `(0, 0)` the surface is only probed at the corners.
// /// +---+
// /// |   |
// /// +---+
// ///
// /// If `(2, 0)` the surface is probed at the edges and 2 interior points along the x direction.
// /// +---+---+---+
// /// |   |   |   |
// /// +---+---+---+
// ///
// /// /// If `(1, 1)` the surface is probed at the edges along both the x and y direction and 1 interior points.
// /// +---+---+
// /// |   |   |
// /// +---+---+
// /// |   |   |
// /// +---+---+
// pub fn calculate_height_trace<R, P>(
//     reference: &Surface<R>,
//     probe: &Surface<P>,
//     ref_divs: (usize, usize),
//     probe_divs: (usize, usize),
// ) -> Surface<R>
// where
//     R: Send + Sync,
//     P: Send + Sync,
// {
//     let ref_pts = reference.point_grid(ref_divs.0, ref_divs.1);
//     let probe_pts = probe.point_grid(probe_divs.0, probe_divs.1);
//     let sample_pts = {
//         let mut pts = Vec::with_capacity(ref_pts.len());
//         for rpt in ref_pts {
//             pts.push((rpt, probe_pts.clone()))
//         }
//         pts
//     };

//     let heights = sample_pts
//         .into_par_iter()
//         .map(|(ref_pt, probe_pts)| {
//             let probe_origin = d2::Vector::<R>::build(ref_pt.point.x, ref_pt.point.y);
//             let ref_to_probe = unsafe { d2::Translation::new(probe_origin) };
//             let probe_pts = probe_pts
//                 .into_par_iter()
//                 .map(|probe_pt| (ref_to_probe * probe_pt.clone(), probe_pt))
//                 .collect::<Vec<_>>();
//             (ref_pt, probe_pts)
//         })
//         .map(|(ref_pt, probe_pts)| {
//             let height = probe_pts
//                 .into_par_iter()
//                 .map(|(ref_pt, probe_pt)| {
//                     let ref_h = reference.height(ref_pt).unwrap();
//                     let probe_h = probe.height(probe_pt).unwrap();
//                     ref_h - probe_h
//                 })
//                 .max_by(|h1, h2| h1.total_cmp(h2))
//                 .unwrap();
//             (ref_pt, height)
//         })
//         .collect::<Vec<_>>();

//     Surface::new(heights);
// }

/// Create a point grid.
///
/// # Args
/// + `rect`: Bounding rectangle.
/// + `x_divs`: Number of divisions along the x axis.
/// + `y_divs`: Number of divisions along the y axis.
fn point_grid(rect: &geo::Rect, x_divs: usize, y_divs: usize) -> Vec<(f64, f64)> {
    let b_min = rect.min();
    let b_max = rect.max();
    let dx = (b_max.x - b_min.x) / (x_divs + 1) as f64;
    let dy = (b_max.y - b_min.y) / (y_divs + 1) as f64;

    let mut pts = Vec::with_capacity((x_divs + 2) * (y_divs + 2));
    let mut x = b_min.x;
    while x < b_max.x + dx {
        let mut y = b_min.y;
        while y < b_max.y + dy {
            pts.push((x, y));
            y += dy;
        }
        x += dx;
    }

    pts
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
/// Indices of points constituting the face.
pub struct FaceIndex {
    pub(crate) p1: usize,
    pub(crate) p2: usize,
    pub(crate) p3: usize,
}

impl FaceIndex {
    pub fn new(p1: usize, p2: usize, p3: usize) -> Self {
        let mut v = vec![p1, p2, p3];
        v.sort();
        Self {
            p1: v[0],
            p2: v[1],
            p3: v[2],
        }
    }

    pub fn as_slice(&self) -> [usize; 3] {
        [self.p1, self.p2, self.p3]
    }
}

impl From<(usize, usize, usize)> for FaceIndex {
    fn from(value: (usize, usize, usize)) -> Self {
        Self::new(value.0, value.1, value.2)
    }
}

pub mod error {
    /// Error creating a [`Surface`](super::Surface).
    #[derive(Debug)]
    pub enum Surface {
        /// [`FaceIndex`](super::FaceIndex)s invalid point index.
        /// Data are the indices of the invalid faces.
        InvalidFaceIndex(Vec<usize>),
        /// A point is not part of at least one face.
        /// Data are the indices of the invalid points.
        PointIsNotFaceVertex(Vec<usize>),
        /// Groups of duplicate points.
        DuplicatePoints { points: Vec<Vec<usize>> },
    }
}

#[cfg(test)]
mod test {
    use std::assert_matches;

    use super::*;
    use crate::coordinate;

    #[test]
    fn face_by_coordinate() {
        struct S;
        let points = vec![
            coordinate!(0., 0., 0.), // 0
            coordinate!(0., 1., 0.), // 1
            coordinate!(0., 2., 0.), // 2
            coordinate!(1., 0., 0.), // 3
            coordinate!(1., 1., 0.), // 4
            coordinate!(1., 2., 0.), // 5
            coordinate!(2., 0., 0.), // 6
            coordinate!(2., 1., 0.), // 7
            coordinate!(2., 2., 0.), // 8
        ];
        let faces = vec![
            (0, 1, 3), // 0
            (1, 3, 4), // 1
            (3, 4, 6), // 2
            (4, 6, 7), // 3
            (1, 2, 4), // 4
            (2, 4, 5), // 5
            (4, 5, 8), // 6
            (4, 7, 8), // 7
        ];
        let surface = Surface::<S>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        assert_matches!(surface.face_by_coordinate(coordinate!(-1.0, -1.0)), None);
        assert_matches!(surface.face_by_coordinate(coordinate!(1.0, -1.0)), None);
        assert_matches!(surface.face_by_coordinate(coordinate!(-1.0, 1.0)), None);
        assert_matches!(surface.face_by_coordinate(coordinate!(3.0, 3.0)), None);

        let idx_face_0 = surface
            .faces()
            .iter()
            .position(|face| face.p1 == 0 && face.p2 == 1 && face.p3 == 3)
            .expect("face should exist");
        let idx_face_1 = surface
            .faces()
            .iter()
            .position(|face| face.p1 == 1 && face.p2 == 3 && face.p3 == 4)
            .expect("face should exist");
        let idx_face_6 = surface
            .faces()
            .iter()
            .position(|face| face.p1 == 4 && face.p2 == 5 && face.p3 == 8)
            .expect("face should exist");

        assert_eq!(
            surface.face_by_coordinate(coordinate!(0., 0.)),
            Some(idx_face_0)
        );
        assert_eq!(
            surface.face_by_coordinate(coordinate!(0.5, 0.)),
            Some(idx_face_0)
        );
        assert_eq!(
            surface.face_by_coordinate(coordinate!(0., 0.5)),
            Some(idx_face_0)
        );
        assert_eq!(
            surface.face_by_coordinate(coordinate!(0.25, 0.25)),
            Some(idx_face_0)
        );
        assert_eq!(
            surface.face_by_coordinate(coordinate!(0.75, 0.75)),
            Some(idx_face_1)
        );
        assert_eq!(
            surface.face_by_coordinate(coordinate!(1.5, 1.75)),
            Some(idx_face_6)
        );
    }

    #[test]
    fn surface_height_probe() {
        struct Ref;
        struct Probe;

        // flat surface / flat probe
        let ref_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let ref_faces = vec![(0, 1, 2), (1, 2, 3)];
        let ref_surface = Surface::<Ref>::builder(ref_points, ref_faces)
            .unwrap()
            .build()
            .unwrap();

        let probe_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let probe_faces = vec![(0, 1, 2), (1, 2, 3)];
        let probe_surface = Surface::<Probe>::builder(probe_points, probe_faces)
            .unwrap()
            .build()
            .unwrap();

        let profile = ref_surface.height_probe(&probe_surface);
        assert!(profile.is_err());
        let Err(InsufficientIntersection { coordinates }) = profile else {
            unreachable!();
        };
        assert_eq!(coordinates, vec![Point3::build(0., 0., 0.)]);

        // peak surface / flat probe
        let ref_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 1.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
        ];
        let ref_faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
        ];
        let ref_surface = Surface::<Ref>::builder(ref_points, ref_faces)
            .unwrap()
            .build()
            .unwrap();

        let probe_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let probe_faces = vec![(0, 1, 2), (1, 2, 3)];
        let probe_surface = Surface::<Probe>::builder(probe_points, probe_faces)
            .unwrap()
            .build()
            .unwrap();

        let profile = ref_surface.height_probe(&probe_surface).unwrap();
        let points = vec![
            coordinate!(0., 0., 1.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 0., 1.),
            coordinate!(1., 1., 1.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::builder(points, faces).unwrap().build().unwrap();
        assert_eq!(profile, surface);

        // flat surface / peak probe
        let ref_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
        ];
        let ref_faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
        ];
        let ref_surface = Surface::<Ref>::builder(ref_points, ref_faces)
            .unwrap()
            .build()
            .unwrap();

        let probe_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let probe_faces = vec![(0, 1, 2), (1, 2, 3)];
        let probe_surface = Surface::<Probe>::builder(probe_points, probe_faces)
            .unwrap()
            .build()
            .unwrap();

        let profile = ref_surface.height_probe(&probe_surface).unwrap();
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::builder(points, faces).unwrap().build().unwrap();
        assert_eq!(profile, surface);

        // peak surface / valley probe
        let ref_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 1.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
            coordinate!(0., 3., 0.),
            coordinate!(1., 3., 0.),
            coordinate!(2., 3., 0.),
            coordinate!(3., 3., 0.),
            coordinate!(3., 0., 0.),
            coordinate!(3., 1., 0.),
            coordinate!(3., 2., 0.),
        ];
        let ref_faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
            (6, 7, 13),
            (7, 13, 14),
            (7, 14, 15),
            (5, 7, 15),
            (5, 6, 9),
            (5, 9, 10),
            (5, 10, 11),
            (5, 8, 11),
            (8, 11, 15),
            (11, 12, 15),
        ];
        let ref_surface = Surface::<Ref>::builder(ref_points, ref_faces)
            .unwrap()
            .build()
            .unwrap();

        let probe_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 1.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
        ];
        let probe_faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
        ];
        let probe_surface = Surface::<Probe>::builder(probe_points, probe_faces)
            .unwrap()
            .build()
            .unwrap();

        let profile = ref_surface.height_probe(&probe_surface).unwrap();
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 0., 1.),
            coordinate!(1., 1., 1.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::builder(points, faces).unwrap().build().unwrap();
        assert_eq!(profile, surface);
    }

    #[test]
    fn surface_height() {
        struct F0;

        // flat
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::builder(points, faces).unwrap().build().unwrap();

        let height = surface.height(coordinate!(0., 0.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0., 1.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(1., 0.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(1., 1.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0.25, 0.25; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0.75, 0.75; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0.5, 0.5; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(-0.5, 0.5; in F0));
        assert!(height.is_none());
        let height = surface.height(coordinate!(2.5, 0.5; in F0));
        assert!(height.is_none());

        // plane
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 0., 1.),
            coordinate!(1., 1., 2.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::builder(points, faces).unwrap().build().unwrap();

        let height = surface.height(coordinate!(0., 0.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0., 1.; in F0)).unwrap();
        assert_eq!(height, 1.);
        let height = surface.height(coordinate!(1., 0.; in F0)).unwrap();
        assert_eq!(height, 1.);
        let height = surface.height(coordinate!(1., 1.; in F0)).unwrap();
        assert_eq!(height, 2.);
        let height = surface.height(coordinate!(0.25, 0.25; in F0)).unwrap();
        assert_eq!(height, 0.5);
        let height = surface.height(coordinate!(0.5, 0.5; in F0)).unwrap();
        assert_eq!(height, 1.);
        let height = surface.height(coordinate!(0.75, 0.75; in F0)).unwrap();
        assert_eq!(height, 1.5);

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 1.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
        ];
        let faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
        ];
        let surface = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        let height = surface.height(coordinate!(0., 0.; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0.5, 0.5; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(0.75, 0.75; in F0)).unwrap();
        assert_eq!(height, 0.5);
        let height = surface.height(coordinate!(1., 1.; in F0)).unwrap();
        assert_eq!(height, 1.);
        let height = surface.height(coordinate!(1.25, 1.25; in F0)).unwrap();
        assert_eq!(height, 0.5);
        let height = surface.height(coordinate!(1.5, 1.5; in F0)).unwrap();
        assert_eq!(height, 0.);
        let height = surface.height(coordinate!(2., 2.; in F0)).unwrap();
        assert_eq!(height, 0.);
    }

    #[test]
    fn surface_remove_duplicates() {
        struct F0;

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
            // duplicates
            coordinate!(0., 0., 1.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 0., 1.),
            coordinate!(1., 1., 1.),
        ];
        let faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
            // duplicates
            (9, 10, 11),
            (10, 11, 12),
            (0, 1, 9),
            (1, 9, 10),
        ];
        let mut surface = Surface::<F0>::builder(points, faces).unwrap();
        surface.remove_duplicates(RetainDuplicate::Min);
        assert_eq!(surface.points.len(), 9);
        assert_eq!(surface.faces.len(), 8);
        assert_eq!(
            surface
                .points
                .range
                .iter()
                .max()
                .map(|pt| pt.point.x)
                .unwrap(),
            0.
        );

        surface.remove_duplicates(RetainDuplicate::Min);
        assert_eq!(surface.points.len(), 9);
        assert_eq!(surface.faces.len(), 8);
    }

    #[test]
    fn surface_face_by_coordinate() {
        struct F0;

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        let face = surface.face_by_coordinate(coordinate!(0., 0.)).unwrap();
        assert_eq!(face, 0);
        let face = surface.face_by_coordinate(coordinate!(0., 1.));
        assert!(face.is_some());
        let face = surface.face_by_coordinate(coordinate!(1., 0.));
        assert!(face.is_some());
        let face = surface.face_by_coordinate(coordinate!(1., 1.)).unwrap();
        assert_eq!(face, 1);
        let face = surface.face_by_coordinate(coordinate!(0.25, 0.25)).unwrap();
        assert_eq!(face, 0);
        let face = surface.face_by_coordinate(coordinate!(0.75, 0.75)).unwrap();
        assert_eq!(face, 1);
        let face = surface.face_by_coordinate(coordinate!(0.5, 0.5));
        assert!(face.is_some());

        let face = surface.face_by_coordinate(coordinate!(-0.5, 0.5));
        assert!(face.is_none());
        let face = surface.face_by_coordinate(coordinate!(1.5, 0.5));
        assert!(face.is_none());

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
            coordinate!(1., 2., 0.),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.),
            coordinate!(2., 2., 0.),
        ];
        let faces = vec![
            (0, 1, 3),
            (1, 2, 5),
            (1, 3, 4),
            (1, 4, 5),
            (3, 4, 7),
            (3, 6, 7),
            (4, 5, 7),
            (5, 7, 8),
        ];
        let surface = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        let face = surface.face_by_coordinate(coordinate!(0., 0.)).unwrap();
        assert_eq!(face, 0);
        let face = surface.face_by_coordinate(coordinate!(0.5, 0.5)).unwrap();
        assert!(
            face == 0 || face == 2,
            "expected face in [0, 2] found {face}"
        );
        let face = surface.face_by_coordinate(coordinate!(0.75, 0.75)).unwrap();
        assert_eq!(face, 2);
        let face = surface.face_by_coordinate(coordinate!(1., 1.)).unwrap();
        assert!(
            face == 2 || face == 3 || face == 4 || face == 6,
            "expected  face in [2, 3, 4, 6] found {face}"
        );
        let face = surface.face_by_coordinate(coordinate!(1.75, 1.75)).unwrap();
        assert_eq!(face, 7);
        let face = surface.face_by_coordinate(coordinate!(1.5, 1.5)).unwrap();
        assert!(
            face == 6 || face == 7,
            "expected face in [6, 7] found {face}"
        );
        let face = surface.face_by_coordinate(coordinate!(2., 2.)).unwrap();
        assert_eq!(face, 7);
    }

    #[test]
    fn surface() {
        struct F0;

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();
        let face = surface
            .face_by_coordinate(coordinate!(0.25, 0.25))
            .expect("point to be in a face");
        assert_eq!(face, 0);
        let face = surface
            .face_by_coordinate(coordinate!(0.75, 0.75))
            .expect("point to be in a face");
        assert_eq!(face, 1);
        assert!(surface.face_by_coordinate(coordinate!(-1., -1.)).is_none());

        assert_eq!(
            surface.bounding_rect,
            geo::Rect::new(geo::coord! {x: 0., y: 0.}, geo::coord! {x: 1., y: 1.})
        );

        let points = vec![
            coordinate!(1., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(0., 0., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface2 = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(surface, surface2);

        let ref_points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 1.),
            coordinate!(0., 2., 2.),
            coordinate!(0., 3., 3.),
            coordinate!(1., 0., 4.),
            coordinate!(1., 1., 5.),
            coordinate!(1., 2., 6.),
            coordinate!(1., 3., 7.),
            coordinate!(2., 0., 8.),
            coordinate!(2., 1., 9.),
            coordinate!(2., 2., 10.),
            coordinate!(2., 3., 11.),
            coordinate!(3., 0., 12.),
            coordinate!(3., 1., 13.),
            coordinate!(3., 2., 14.),
            coordinate!(3., 3., 15.),
        ];
        let ref_faces = vec![
            (0, 1, 4),
            (1, 4, 5),
            (1, 5, 6),
            (1, 2, 6),
            (2, 3, 6),
            (3, 6, 7),
            (6, 7, 11),
            (6, 10, 11),
            (6, 9, 10),
            (5, 6, 9),
            (4, 5, 9),
            (4, 8, 9),
            (8, 9, 12),
            (9, 12, 13),
            (9, 13, 14),
            (9, 10, 14),
            (10, 11, 14),
            (11, 14, 15),
        ];
        let ref_surface = Surface::<F0>::builder(ref_points, ref_faces)
            .unwrap()
            .build()
            .unwrap();

        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 1.),
            coordinate!(0., 2., 2.),
            coordinate!(1., 0., 4.),
            coordinate!(1., 1., 5.),
            coordinate!(1., 2., 6.),
            coordinate!(2., 0., 8.),
            coordinate!(2., 1., 9.),
            coordinate!(2., 2., 10.),
            coordinate!(0., 3., 3.),
            coordinate!(1., 3., 7.),
            coordinate!(2., 3., 11.),
            coordinate!(3., 3., 15.),
            coordinate!(3., 0., 12.),
            coordinate!(3., 1., 13.),
            coordinate!(3., 2., 14.),
        ];
        let faces = vec![
            (0, 1, 3),
            (1, 3, 4),
            (3, 6, 7),
            (3, 4, 7),
            (5, 7, 8),
            (4, 5, 7),
            (1, 2, 5),
            (1, 4, 5),
            (6, 7, 13),
            (7, 13, 14),
            (7, 14, 15),
            (7, 8, 15),
            (2, 5, 9),
            (5, 9, 10),
            (5, 10, 11),
            (5, 8, 11),
            (8, 11, 15),
            (11, 12, 15),
        ];
        let surface = Surface::<F0>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(surface, ref_surface);
    }

    #[test]
    fn point_grid_test() {
        let rect = geo::Rect::new(geo::coord! {x: 0., y: 0.}, geo::coord! {x: 2., y:3.});
        let pts = point_grid(&rect, 0, 0);
        let expected = vec![(0., 0.), (0., 3.), (2., 0.), (2., 3.)];
        assert_eq!(pts.len(), expected.len());
        for pt in pts {
            let found = expected.iter().find(|e| **e == pt).is_some();
            assert!(found);
        }

        let pts = point_grid(&rect, 1, 2);
        let expected = vec![
            (0., 0.),
            (0., 1.),
            (0., 2.),
            (0., 3.),
            (1., 0.),
            (1., 1.),
            (1., 2.),
            (1., 3.),
            (2., 0.),
            (2., 1.),
            (2., 2.),
            (2., 3.),
        ];
        assert_eq!(pts.len(), expected.len());
        for pt in pts {
            let found = expected.iter().find(|e| **e == pt).is_some();
            assert!(found);
        }
    }

    #[test]
    fn point_map() {
        struct F0;

        let points_1 = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 0., 2.),
            coordinate!(1., 1., 3.),
        ];

        let points_2 = vec![
            coordinate!(1., 1., 3.),
            coordinate!(1., 0., 2.),
            coordinate!(0., 1., 1.),
            coordinate!(0., 0., 0.),
        ];

        let points_3 = vec![
            coordinate!(0., 0., 0.),
            coordinate!(1., 0., 2.),
            coordinate!(0., 1., 1.),
            coordinate!(1., 1., 3.),
        ];

        let (m1, idx1) = PointMap::<F0>::from_points_with_map(points_1);
        let (m2, idx2) = PointMap::<F0>::from_points_with_map(points_2);
        let (m3, idx3) = PointMap::<F0>::from_points_with_map(points_3);
        assert_eq!(m1, m2);
        assert_eq!(m1, m3);
        assert_eq!(m1.domain, m2.domain);
        assert_eq!(m1.domain, m3.domain);
        assert_eq!(m1.range, m2.range);
        assert_eq!(m1.range, m3.range);
        assert_eq!(idx1, vec![0, 1, 2, 3]);
        assert_eq!(idx2, vec![3, 2, 1, 0]);
        assert_eq!(idx3, vec![0, 2, 1, 3])
    }
}
