use crate::{
    frame::{d1, d2, d3},
    spatial,
};
use rayon::iter::{IntoParallelRefIterator, ParallelIterator};
use std::{cmp, fmt, fs, io, marker::PhantomData, path::Path};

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

impl<In> From<Surface<In>> for Builder<In> {
    /// Convert a surface back into a builder, e.g. to modify it.
    fn from(surface: Surface<In>) -> Self {
        Self {
            points: surface.points,
            faces: surface.faces,
        }
    }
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
        // Points may share an (x, y) position (e.g. top and bottom of a wall),
        // but must not be identical.
        let mut duplicates = vec![];
        let mut start = 0;
        while start < self.points.len() {
            let mut end = start + 1;
            while end < self.points.len() && self.points.domain[end] == self.points.domain[start] {
                end += 1;
            }

            let mut group = (start..end).collect::<Vec<_>>();
            group.sort_by(|a, b| {
                self.points.range[*a]
                    .point
                    .x
                    .total_cmp(&self.points.range[*b].point.x)
            });
            for same in group.chunk_by(|a, b| self.points.range[*a] == self.points.range[*b]) {
                if same.len() > 1 {
                    let mut same = same.to_vec();
                    same.sort();
                    duplicates.push(same);
                }
            }

            start = end;
        }
        if !duplicates.is_empty() {
            return Err(error::Surface::DuplicatePoints { points: duplicates });
        }

        let xy = |idx: usize| {
            let pt = &self.points.domain[idx].point;
            [pt.x, pt.y]
        };

        let [min, max] = spatial::bbox(self.points.iter_domain().map(|pt| [pt.point.x, pt.point.y]));
        let bounding_rect = geo::Rect::new(
            geo::coord! {x: min[0], y: min[1]},
            geo::coord! {x: max[0], y: max[1]},
        );

        let face_bboxes = self
            .faces
            .iter()
            .map(|face| spatial::bbox(face.as_slice().map(xy)))
            .collect::<Vec<_>>();
        let face_grid = spatial::Grid::new([min, max], &face_bboxes);

        let point_bboxes = (0..self.points.len())
            .map(|idx| [xy(idx), xy(idx)])
            .collect::<Vec<_>>();
        let point_grid = spatial::Grid::new([min, max], &point_bboxes);

        let mut edges = self
            .faces
            .iter()
            .flat_map(|face| [[face.p1, face.p2], [face.p2, face.p3], [face.p1, face.p3]])
            .collect::<Vec<_>>();
        edges.sort();
        edges.dedup();
        let edge_bboxes = edges
            .iter()
            .map(|edge| spatial::bbox(edge.map(xy)))
            .collect::<Vec<_>>();
        let edge_grid = spatial::Grid::new([min, max], &edge_bboxes);

        let planes = self
            .faces
            .iter()
            .map(|face| {
                let [p1, p2, p3] = face.as_slice().map(|idx| {
                    let xy = &self.points.domain[idx].point;
                    d3::Point3::new(xy.x, xy.y, self.points.range[idx].point.x)
                });
                let v1: d3::Vector3 = p1 - p2;
                let v2: d3::Vector3 = p1 - p3;
                let n: d3::Vector3 = v1.cross(&v2);
                let d = -n.dot(&p1.coords);
                [n.x, n.y, n.z, d]
            })
            .collect();

        Ok(Surface {
            points: self.points,
            faces: self.faces,
            edges,
            planes,
            bounding_rect,
            face_grid,
            point_grid,
            edge_grid,
            system: PhantomData,
        })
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
    /// Unique edges of the faces, as point indices.
    edges: Vec<[usize; 2]>,
    /// Plane of each face as `[nx, ny, nz, d]`, where `n` is the face normal.
    /// Points on the plane satisfy `n . p + d = 0`.
    planes: Vec<[f64; 4]>,
    /// Axis-aligned bounding rectangle of entire surface.
    bounding_rect: geo::Rect,
    /// Spatial index of faces.
    face_grid: spatial::Grid,
    /// Spatial index of points.
    point_grid: spatial::Grid,
    /// Spatial index of edges.
    edge_grid: spatial::Grid,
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
    /// Index of the matching face.
    ///
    /// # Notes
    /// + If a point belongs to multiple faces (i.e. is a vertex or on an edge)
    /// the one with the lowest index is returned.
    /// + Vertical faces contain no points.
    #[cfg(test)]
    fn face_by_coordinate(&self, coordinate: d2::Coordinate<In>) -> Option<usize> {
        let p = [coordinate.point.x, coordinate.point.y];
        if !self.in_bounds(p) {
            return None;
        }

        self.face_grid.at(p).iter().copied().find(|face| {
            let [a, b, c] = self.face_domain(*face);
            spatial::triangle_contains(a, b, c, p)
        })
    }

    /// Calculate the height of a point on the surface.
    /// Where faces meet at different heights (e.g. the top and bottom of a vertical wall)
    /// the highest is used.
    ///
    /// # Returns
    /// `None` if the point is not within the bounds of the surface.
    pub fn height(&self, coordinate: d2::Coordinate<In>) -> Option<f64> {
        self.height_at([coordinate.point.x, coordinate.point.y])
    }

    /// Probe the surface with the probe's anchor placed over each sample point.
    ///
    /// The probe is lowered onto the surface until it makes contact.
    /// Parts of the probe not over the surface make no contact.
    /// The resulting point is the position of the probe's anchor.
    ///
    /// # Args
    /// + `probe`: Probe surface.
    /// + `anchor`: Point on the probe placed over each sample point.
    /// + `samples`: Domain points to probe. Points not on the surface are not probed.
    /// + `faces`: Faces of the resulting surface, as indices of `samples`.
    /// Faces with a sample that is not probed are dropped.
    fn probe_samples<P>(
        &self,
        probe: &Surface<P>,
        anchor: &Point2<P>,
        samples: &[[f64; 2]],
        faces: Vec<FaceIndex>,
    ) -> Result<Surface<In>, ProbeError<In>>
    where
        P: Send + Sync,
    {
        let anchor = [anchor.point.x, anchor.point.y];
        let anchor_z = probe
            .height_at(anchor)
            .ok_or(ProbeError::AnchorNotOnProbe)?;

        let heights = samples
            .par_iter()
            .map(|sample| {
                self.height_at(*sample)?;
                let origin = [sample[0] - anchor[0], sample[1] - anchor[1]];
                let height = self.contact_height(probe, origin)?;
                Some(height + anchor_z)
            })
            .collect::<Vec<_>>();

        let faces = faces
            .into_iter()
            .filter(|face| face.as_slice().iter().all(|pt| heights[*pt].is_some()))
            .collect::<Vec<_>>();
        if faces.is_empty() {
            let coordinates = samples
                .iter()
                .zip(heights)
                .filter_map(|(sample, height)| {
                    height.map(|height| Point3::build(sample[0], sample[1], height))
                })
                .collect();
            return Err(ProbeError::InsufficientIntersection(
                InsufficientIntersection { coordinates },
            ));
        }

        // keep only samples that are part of a face
        let mut pt_map = vec![None; samples.len()];
        let mut points = vec![];
        for face in faces.iter() {
            for pt in face.as_slice() {
                if pt_map[pt].is_none() {
                    pt_map[pt] = Some(points.len());
                    points.push(Point3::build(
                        samples[pt][0],
                        samples[pt][1],
                        heights[pt].unwrap(),
                    ));
                }
            }
        }
        let faces = faces
            .into_iter()
            .map(|face| face.as_slice().map(|pt| pt_map[pt].unwrap()))
            .map(|[p1, p2, p3]| FaceIndex::new(p1, p2, p3))
            .collect::<Vec<_>>();

        let surface = Builder::new(points, faces).expect("faces only reference probed points");
        Ok(surface.build().expect("samples are unique"))
    }

    /// Calculates the surface created by probing one surface with another.
    /// The probe's anchor is placed over each vertex of the surface.
    /// Vertices sharing a domain position (e.g. the top and bottom of a wall)
    /// are probed once.
    ///
    /// # Args
    /// + `probe`: Probe surface.
    /// + `anchor`: Point on the probe placed over each vertex,
    /// e.g. [`Surface::center`] of the probe.
    ///
    /// # Returns
    /// `Err` if the anchor is not on the probe, or if no faces could be probed.
    pub fn height_probe<P>(
        &self,
        probe: &Surface<P>,
        anchor: &Point2<P>,
    ) -> Result<Surface<In>, ProbeError<In>>
    where
        P: Send + Sync,
    {
        // Domain is sorted, so points sharing a position are adjacent.
        let mut samples: Vec<[f64; 2]> = Vec::with_capacity(self.points.len());
        let mut sample_of = Vec::with_capacity(self.points.len());
        for point in 0..self.points.len() {
            let xy = self.xy(point);
            if samples.last() != Some(&xy) {
                samples.push(xy);
            }
            sample_of.push(samples.len() - 1);
        }

        let mut faces = self
            .faces
            .iter()
            .map(|face| face.as_slice().map(|pt| sample_of[pt]))
            .filter(|[p1, p2, p3]| p1 != p2 && p2 != p3 && p1 != p3)
            .map(|[p1, p2, p3]| FaceIndex::new(p1, p2, p3))
            .collect::<Vec<_>>();
        faces.sort();
        faces.dedup();

        self.probe_samples(probe, anchor, &samples, faces)
    }

    /// Calculates the surface created by probing one surface with another.
    /// The bounding rectangle of the surface is divided into `grid_x` by `grid_y` cells,
    /// and the probe's anchor is placed over the center of each cell that is on the surface.
    ///
    /// # Args
    /// + `probe`: Probe surface.
    /// + `anchor`: Point on the probe placed over each grid point,
    /// e.g. [`Surface::center`] of the probe.
    /// + `grid_x`: Number of grid divisions in the x direction.
    /// + `grid_y`: Number of grid divisions in the y direction.
    ///
    /// # Returns
    /// `Err` if the anchor is not on the probe, or if no faces could be probed.
    pub fn height_probe_on_grid<P>(
        &self,
        probe: &Surface<P>,
        anchor: &Point2<P>,
        grid_x: usize,
        grid_y: usize,
    ) -> Result<Surface<In>, ProbeError<In>>
    where
        P: Send + Sync,
    {
        let mut samples = Vec::with_capacity(grid_x * grid_y);
        let step_x = self.bounding_rect.width() / grid_x as f64;
        let step_y = self.bounding_rect.height() / grid_y as f64;
        for idx_y in 0..grid_y {
            let pt_y = self.bounding_rect.min().y + step_y * (idx_y as f64 + 0.5);
            for idx_x in 0..grid_x {
                let pt_x = self.bounding_rect.min().x + step_x * (idx_x as f64 + 0.5);
                samples.push([pt_x, pt_y]);
            }
        }

        let idx = |x: usize, y: usize| y * grid_x + x;
        let mut faces = Vec::with_capacity(2 * grid_x * grid_y);
        for y in 0..grid_y.saturating_sub(1) {
            for x in 0..grid_x.saturating_sub(1) {
                faces.push(FaceIndex::new(idx(x, y), idx(x + 1, y), idx(x + 1, y + 1)));
                faces.push(FaceIndex::new(idx(x, y), idx(x + 1, y + 1), idx(x, y + 1)));
            }
        }

        self.probe_samples(probe, anchor, &samples, faces)
    }
}

/// Error probing a surface.
pub enum ProbeError<In> {
    /// The probe's anchor is not on the probe.
    AnchorNotOnProbe,
    /// The probe does not sufficiently intersect with the surface to create a surface.
    InsufficientIntersection(InsufficientIntersection<In>),
}

impl<In> fmt::Debug for ProbeError<In> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AnchorNotOnProbe => write!(f, "AnchorNotOnProbe"),
            Self::InsufficientIntersection(err) => {
                f.debug_tuple("InsufficientIntersection").field(err).finish()
            }
        }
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
    /// Center of the surface's bounding rectangle.
    pub fn center(&self) -> Point2<In> {
        let center = self.bounding_rect.center();
        Point2::build(center.x, center.y)
    }

    /// Domain coordinate `[x, y]` of a point.
    #[inline]
    fn xy(&self, point: usize) -> [f64; 2] {
        let pt = &self.points.domain[point].point;
        [pt.x, pt.y]
    }

    /// Range coordinate (z) of a point.
    #[inline]
    fn z(&self, point: usize) -> f64 {
        self.points.range[point].point.x
    }

    /// Domain coordinates of the given face's points.
    #[inline]
    fn face_domain(&self, face: usize) -> [[f64; 2]; 3] {
        self.faces[face].as_slice().map(|point| self.xy(point))
    }

    /// If the domain point is within the closed bounding rectangle of the surface.
    #[inline]
    fn in_bounds(&self, point: [f64; 2]) -> bool {
        let min = self.bounding_rect.min();
        let max = self.bounding_rect.max();
        point[0] >= min.x && point[0] <= max.x && point[1] >= min.y && point[1] <= max.y
    }

    /// Height of the surface at a domain point.
    /// Where faces meet at different heights (e.g. the top and bottom of a vertical wall)
    /// the highest is used.
    ///
    /// # Returns
    /// `None` if the point is not on the surface.
    fn height_at(&self, point: [f64; 2]) -> Option<f64> {
        if !self.in_bounds(point) {
            return None;
        }

        let mut height: Option<f64> = None;
        for face in self.face_grid.at(point) {
            let [a, b, c] = self.face_domain(*face);
            if !spatial::triangle_contains(a, b, c, point) {
                continue;
            }
            let [nx, ny, nz, d] = self.planes[*face];
            let z = -(nx * point[0] + ny * point[1] + d) / nz;
            height = Some(height.map_or(z, |h| h.max(z)));
        }
        height
    }

    /// Height of the probe's origin when it is placed at `origin` and lowered onto the surface,
    /// i.e. the lowest height at which the probe does not pass through the surface.
    /// Parts of the probe not over the surface make no contact.
    ///
    /// Both surfaces are piecewise linear, so the contact occurs at one of
    /// + a probe vertex over a surface face,
    /// + a surface vertex under a probe face, or
    /// + a crossing of a probe edge and a surface edge (in the domain).
    /// All three are checked, so the result is exact.
    /// The surface's boundary edges are included in the edges,
    /// so this also holds where the probe extends past the surface.
    ///
    /// # Returns
    /// `None` if the probe is not over the surface.
    fn contact_height<P>(&self, probe: &Surface<P>, origin: [f64; 2]) -> Option<f64> {
        let translate = |[x, y]: [f64; 2]| [x + origin[0], y + origin[1]];
        let mut height = f64::NEG_INFINITY;

        // probe vertex over surface face
        for point in 0..probe.points.len() {
            if let Some(z_surface) = self.height_at(translate(probe.xy(point))) {
                height = height.max(z_surface - probe.z(point));
            }
        }

        // surface vertex under probe face
        let probe_min = probe.bounding_rect.min();
        let probe_max = probe.bounding_rect.max();
        let footprint = [
            translate([probe_min.x, probe_min.y]),
            translate([probe_max.x, probe_max.y]),
        ];
        self.point_grid.for_each_in(footprint, |point| {
            let [x, y] = self.xy(point);
            if let Some(z_probe) = probe.height_at([x - origin[0], y - origin[1]]) {
                height = height.max(self.z(point) - z_probe);
            }
        });

        // probe edge crossing surface edge
        for [p0, p1] in probe.edges.iter().copied() {
            let a0 = translate(probe.xy(p0));
            let a1 = translate(probe.xy(p1));
            let (za0, za1) = (probe.z(p0), probe.z(p1));
            self.edge_grid.for_each_in(spatial::bbox([a0, a1]), |edge| {
                let [q0, q1] = self.edges[edge];
                if let Some((t, s)) =
                    spatial::segment_intersection(a0, a1, self.xy(q0), self.xy(q1))
                {
                    let z_surface = self.z(q0) + s * (self.z(q1) - self.z(q0));
                    let z_probe = za0 + t * (za1 - za0);
                    height = height.max(z_surface - z_probe);
                }
            });
        }

        (height > f64::NEG_INFINITY).then_some(height)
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

/// Version of the serialized [`Surface`] format.
const SURFACE_FORMAT_VERSION: u32 = 1;

/// Canonical extension for a surface file (i.e. `surface`).
/// Does not include a dot (`.`) prefix.
pub const SURFACE_FILE_EXT: &str = "surface";

/// Serialized form of a [`Surface`].
///
/// Only the points and faces are stored.
/// All derived data (face map, bounding rect, sorted face indices)
/// is rebuilt on deserialization.
#[derive(serde::Serialize, serde::Deserialize)]
struct SurfaceRepr {
    version: u32,
    /// `[x, y, z]` of each point.
    points: Vec<[f64; 3]>,
    /// Point indices of each face.
    faces: Vec<[usize; 3]>,
}

impl<In> From<&Surface<In>> for SurfaceRepr {
    fn from(surface: &Surface<In>) -> Self {
        Self {
            version: SURFACE_FORMAT_VERSION,
            points: surface
                .points
                .iter_points()
                .map(|pt| [pt.point.x, pt.point.y, pt.point.z])
                .collect(),
            faces: surface.faces.iter().map(|face| face.as_slice()).collect(),
        }
    }
}

impl<In> TryFrom<SurfaceRepr> for Surface<In> {
    type Error = error::Deserialize;
    fn try_from(repr: SurfaceRepr) -> Result<Self, Self::Error> {
        if repr.version != SURFACE_FORMAT_VERSION {
            return Err(error::Deserialize::UnsupportedVersion(repr.version));
        }

        let points = repr
            .points
            .into_iter()
            .map(|[x, y, z]| Point3::build(x, y, z))
            .collect();
        let faces = repr
            .faces
            .into_iter()
            .map(|[p1, p2, p3]| FaceIndex::new(p1, p2, p3))
            .collect::<Vec<_>>();
        Ok(Builder::new(points, faces)?.build()?)
    }
}

impl<In> serde::Serialize for Surface<In> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        SurfaceRepr::from(self).serialize(serializer)
    }
}

impl<'de, In> serde::Deserialize<'de> for Surface<In> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let repr = SurfaceRepr::deserialize(deserializer)?;
        Self::try_from(repr).map_err(|err| serde::de::Error::custom(format!("{err:?}")))
    }
}

impl<In> Surface<In> {
    /// Save the surface to a file in a compact binary format.
    /// Load it again with [`Surface::load`].
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), error::Io> {
        let file = fs::File::create(path)?;
        let mut writer = io::BufWriter::new(file);
        bincode::serde::encode_into_std_write(
            SurfaceRepr::from(self),
            &mut writer,
            bincode::config::standard(),
        )?;
        io::Write::flush(&mut writer)?;
        Ok(())
    }

    /// Load a surface saved with [`Surface::save`].
    pub fn load(path: impl AsRef<Path>) -> Result<Self, error::Io> {
        let file = fs::File::open(path)?;
        let mut reader = io::BufReader::new(file);
        let repr: SurfaceRepr =
            bincode::serde::decode_from_std_read(&mut reader, bincode::config::standard())?;
        Ok(Self::try_from(repr)?)
    }
}

impl<In> fmt::Debug for Surface<In> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self {
            points,
            faces,
            edges: _,
            planes: _,
            bounding_rect: _,
            face_grid: _,
            point_grid: _,
            edge_grid: _,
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
        /// Groups of identical points, i.e. with the same (x, y, z).
        DuplicatePoints { points: Vec<Vec<usize>> },
    }

    /// Error converting serialized data into a [`Surface`](super::Surface).
    #[derive(Debug, derive_more::From)]
    pub enum Deserialize {
        /// The data was written with an unsupported format version.
        UnsupportedVersion(u32),
        /// The stored points and faces do not form a valid surface.
        Surface(Surface),
    }

    /// Error saving or loading a [`Surface`](super::Surface).
    #[derive(Debug, derive_more::From)]
    pub enum Io {
        Io(std::io::Error),
        Encode(bincode::error::EncodeError),
        Decode(bincode::error::DecodeError),
        Deserialize(Deserialize),
    }

    impl From<Surface> for Io {
        fn from(value: Surface) -> Self {
            Self::Deserialize(Deserialize::Surface(value))
        }
    }
}

#[cfg(test)]
mod test {
    use std::assert_matches;

    use super::*;
    use crate::coordinate;

    /// Points on an edge where the face's min coordinate equals the point's coordinate.
    #[test]
    fn face_by_coordinate_on_min_edge() {
        struct S;
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(0., 1., 0.),
        ];
        let faces = vec![(0, 1, 2)];
        let surface = Surface::<S>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        // x = xmin of the face
        assert_eq!(surface.face_by_coordinate(coordinate!(0., 0.5)), Some(0));
        // y = ymin of the face
        assert_eq!(surface.face_by_coordinate(coordinate!(0.5, 0.)), Some(0));
    }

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

    /// Asserts the surfaces have the same faces and points, within `tol`.
    fn assert_surface_approx<S, T>(a: &Surface<S>, b: &Surface<T>, offset: [f64; 3], tol: f64) {
        assert_eq!(a.faces, b.faces, "faces differ");
        assert_eq!(a.points.len(), b.points.len(), "number of points differ");
        for (pa, pb) in a.points.iter_points().zip(b.points.iter_points()) {
            let (pa, pb) = (pa.point, pb.point);
            let diff = [pa.x + offset[0] - pb.x, pa.y + offset[1] - pb.y, pa.z + offset[2] - pb.z];
            assert!(
                diff.iter().all(|d| d.abs() <= tol),
                "points differ: {pa:?} + {offset:?} != {pb:?}"
            );
        }
    }

    #[test]
    fn surface_height_probe() {
        struct Ref;
        struct Probe;

        let flat_probe = grid_surface::<Probe>([0., 0.], 1., &vec![vec![0.; 2]; 2]);

        // flat surface / flat probe
        // The probe is centered on each point, so extends past the surface's edges.
        let ref_surface = grid_surface::<Ref>([0., 0.], 1., &vec![vec![0.; 2]; 2]);
        let profile = ref_surface
            .height_probe(&flat_probe, &flat_probe.center())
            .unwrap();
        assert_surface_approx(&profile, &ref_surface, [0.; 3], 0.);

        // flat surface / flat probe larger than the surface
        let large_probe = grid_surface::<Probe>([-7., 3.], 5., &vec![vec![0.; 2]; 2]);
        let profile = ref_surface
            .height_probe(&large_probe, &large_probe.center())
            .unwrap();
        assert_surface_approx(&profile, &ref_surface, [0.; 3], 0.);

        // peak surface / flat probe
        // peak: z = max(0, 1 - |x - 1| - |y - 1|)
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
        let ref_surface = Surface::<Ref>::builder(ref_points, ref_faces.clone())
            .unwrap()
            .build()
            .unwrap();

        // The probe covers +/- 0.5 around each point.
        // Next to the peak it makes contact half way up the peak's side,
        // where its edge crosses the ridge (an edge-edge contact).
        let profile = ref_surface
            .height_probe(&flat_probe, &flat_probe.center())
            .unwrap();
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.5),
            coordinate!(0., 2., 0.),
            coordinate!(1., 0., 0.5),
            coordinate!(1., 1., 1.),
            coordinate!(1., 2., 0.5),
            coordinate!(2., 0., 0.),
            coordinate!(2., 1., 0.5),
            coordinate!(2., 2., 0.),
        ];
        let surface = Surface::<Ref>::builder(points, ref_faces.clone())
            .unwrap()
            .build()
            .unwrap();
        assert_surface_approx(&profile, &surface, [0.; 3], 1e-12);

        // flat surface / flat probe
        let ref_surface = grid_surface::<Ref>([0., 0.], 1., &vec![vec![0.; 3]; 3]);
        let profile = ref_surface
            .height_probe(&flat_probe, &flat_probe.center())
            .unwrap();
        assert_surface_approx(&profile, &ref_surface, [0.; 3], 0.);
    }

    /// Translating either surface only translates the result by the reference's translation.
    #[test]
    fn height_probe_translation_invariant() {
        struct R;
        struct P;

        // deterministic pseudo-random numbers in [0, 1)
        let mut seed = 0x9e3779b97f4a7c15_u64;
        let mut rand = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let ref_heights = (0..7)
            .map(|_| (0..7).map(|_| rand() * 2.).collect::<Vec<_>>())
            .collect::<Vec<_>>();
        let probe_heights = (0..4)
            .map(|_| (0..4).map(|_| rand()).collect::<Vec<_>>())
            .collect::<Vec<_>>();
        let shift = |heights: &Vec<Vec<f64>>, dz: f64| {
            heights
                .iter()
                .map(|col| col.iter().map(|z| z + dz).collect())
                .collect::<Vec<_>>()
        };

        let reference = grid_surface::<R>([0., 0.], 1., &ref_heights);
        let probe = grid_surface::<P>([0., 0.], 0.7, &probe_heights);
        let profile = reference.height_probe(&probe, &probe.center()).unwrap();
        assert_eq!(profile.points.len(), reference.points.len());

        // translated probe
        let probe_moved = grid_surface::<P>([13.7, -4.2], 0.7, &shift(&probe_heights, 3.3));
        let profile_moved = reference
            .height_probe(&probe_moved, &probe_moved.center())
            .unwrap();
        assert_surface_approx(&profile, &profile_moved, [0.; 3], 1e-9);

        // translated reference
        let reference_moved = grid_surface::<R>([5., -2.], 1., &shift(&ref_heights, 2.));
        let profile_moved = reference_moved
            .height_probe(&probe, &probe.center())
            .unwrap();
        assert_surface_approx(&profile, &profile_moved, [5., -2., 2.], 1e-9);
    }

    /// Points sharing a domain position are probed once, and walls are removed.
    #[test]
    fn height_probe_merges_walls() {
        struct R;
        struct P;
        let points = vec![
            coordinate!(0., 0., 2.), // 0
            coordinate!(1., 0., 2.), // 1
            coordinate!(0., 1., 2.), // 2
            coordinate!(1., 1., 2.), // 3
            coordinate!(1., 0., 1.), // 4
            coordinate!(2., 0., 1.), // 5
            coordinate!(1., 1., 1.), // 6
            coordinate!(2., 1., 1.), // 7
        ];
        let faces = vec![
            (0, 1, 2),
            (1, 2, 3),
            (4, 5, 6),
            (5, 6, 7),
            // wall
            (1, 3, 4),
            (3, 4, 6),
        ];
        let reference = Surface::<R>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();
        let probe = grid_surface::<P>([0., 0.], 0.2, &vec![vec![0.; 2]; 2]);

        let profile = reference.height_probe(&probe, &probe.center()).unwrap();
        assert_eq!(profile.points.len(), 6);
        assert_eq!(profile.faces.len(), 4);
        for pt in profile.points.iter_points() {
            let expected = if pt.point.x <= 1. { 2. } else { 1. };
            assert_eq!(pt.point.z, expected, "at {pt:?}");
        }
    }

    #[test]
    fn height_probe_on_grid_test() {
        struct R;
        struct P;
        let probe = grid_surface::<P>([0., 0.], 0.1, &vec![vec![0.; 2]; 2]);

        // rectangle: every grid point is probed
        let reference = grid_surface::<R>([0., 0.], 1., &vec![vec![0.; 3]; 3]);
        let profile = reference
            .height_probe_on_grid(&probe, &probe.center(), 4, 3)
            .unwrap();
        assert_eq!(profile.points.len(), 12);
        assert_eq!(profile.faces.len(), 2 * 3 * 2);
        assert!(profile.points.iter_points().all(|pt| pt.point.z == 0.));

        // triangle: only grid points on the surface are probed,
        // and only those in a complete face are kept.
        let reference = Surface::<R>::builder(
            vec![
                coordinate!(0., 0., 0.),
                coordinate!(2., 0., 0.),
                coordinate!(0., 2., 0.),
            ],
            vec![(0, 1, 2)],
        )
        .unwrap()
        .build()
        .unwrap();
        let profile = reference
            .height_probe_on_grid(&probe, &probe.center(), 4, 4)
            .unwrap();
        assert_eq!(profile.points.len(), 8);
        assert_eq!(profile.faces.len(), 6);
        assert!(
            profile
                .points
                .iter_points()
                .all(|pt| pt.point.x + pt.point.y <= 2.)
        );

        // single grid point: no faces
        let profile = reference.height_probe_on_grid(&probe, &probe.center(), 1, 1);
        assert_matches!(
            profile,
            Err(ProbeError::InsufficientIntersection(InsufficientIntersection { coordinates }))
                if coordinates.len() == 1
        );
    }

    #[test]
    fn height_probe_anchor_not_on_probe() {
        struct R;
        struct P;
        let reference = grid_surface::<R>([0., 0.], 1., &vec![vec![0.; 3]; 3]);
        let probe = grid_surface::<P>([0., 0.], 1., &vec![vec![0.; 2]; 2]);
        assert_matches!(
            reference.height_probe(&probe, &coordinate!(5., 5.)),
            Err(ProbeError::AnchorNotOnProbe)
        );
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

    #[test]
    fn save_load_roundtrip() {
        struct S;
        let points = vec![
            coordinate!(0., 0., 0.5),
            coordinate!(0., 1., 1.0),
            coordinate!(1., 0., -2.0),
            coordinate!(1., 1., 3.25),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3)];
        let surface = Surface::<S>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        let path =
            std::env::temp_dir().join(format!("afm_surface_roundtrip_{}.bin", std::process::id()));
        surface.save(&path).unwrap();
        let loaded = Surface::<S>::load(&path).unwrap();
        let _ = fs::remove_file(&path);

        assert_eq!(surface, loaded);
        assert_eq!(surface.bounding_rect, loaded.bounding_rect);
        assert_eq!(surface.edges, loaded.edges);
        assert_eq!(surface.planes, loaded.planes);
    }

    /// Height of a step's top is used at its edge.
    #[test]
    fn height_at_wall_is_top() {
        struct S;
        let points = vec![
            coordinate!(0., 0., 2.), // 0
            coordinate!(1., 0., 2.), // 1
            coordinate!(0., 1., 2.), // 2
            coordinate!(1., 1., 2.), // 3
            coordinate!(1., 0., 1.), // 4
            coordinate!(2., 0., 1.), // 5
            coordinate!(1., 1., 1.), // 6
            coordinate!(2., 1., 1.), // 7
        ];
        let faces = vec![
            (0, 1, 2),
            (1, 2, 3),
            (4, 5, 6),
            (5, 6, 7),
            // wall
            (1, 3, 4),
            (3, 4, 6),
        ];
        let surface = Surface::<S>::builder(points, faces)
            .unwrap()
            .build()
            .unwrap();

        assert_eq!(surface.height(coordinate!(1., 0.)), Some(2.));
        assert_eq!(surface.height(coordinate!(1., 0.5)), Some(2.));
        assert_eq!(surface.height(coordinate!(1., 1.)), Some(2.));
        assert_eq!(surface.height(coordinate!(1.5, 0.5)), Some(1.));
    }

    /// Surface on a regular grid with the given heights, indexed `[x][y]`.
    fn grid_surface<S>(origin: [f64; 2], spacing: f64, heights: &[Vec<f64>]) -> Surface<S> {
        let nx = heights.len();
        let ny = heights[0].len();
        let points = (0..nx)
            .flat_map(|ix| (0..ny).map(move |iy| (ix, iy)))
            .map(|(ix, iy)| {
                Point3::build(
                    origin[0] + ix as f64 * spacing,
                    origin[1] + iy as f64 * spacing,
                    heights[ix][iy],
                )
            })
            .collect::<Vec<_>>();
        let idx = |ix: usize, iy: usize| ix * ny + iy;
        let mut faces = vec![];
        for ix in 0..nx - 1 {
            for iy in 0..ny - 1 {
                // alternate diagonals
                if (ix + iy) % 2 == 0 {
                    faces.push((idx(ix, iy), idx(ix + 1, iy), idx(ix + 1, iy + 1)));
                    faces.push((idx(ix, iy), idx(ix + 1, iy + 1), idx(ix, iy + 1)));
                } else {
                    faces.push((idx(ix, iy), idx(ix + 1, iy), idx(ix, iy + 1)));
                    faces.push((idx(ix + 1, iy), idx(ix + 1, iy + 1), idx(ix, iy + 1)));
                }
            }
        }
        Surface::builder(points, faces).unwrap().build().unwrap()
    }

    /// Height from only checking probe vertices.
    fn contact_height_probe_vertices<R, P>(
        reference: &Surface<R>,
        probe: &Surface<P>,
        origin: [f64; 2],
    ) -> f64 {
        (0..probe.points.len())
            .map(|pt| {
                let [x, y] = probe.xy(pt);
                reference.height_at([x + origin[0], y + origin[1]]).unwrap() - probe.z(pt)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// A spike in the reference between probe vertices.
    #[test]
    fn contact_height_reference_vertex_under_probe_face() {
        struct R;
        struct P;
        let mut heights = vec![vec![0.; 5]; 5];
        heights[2][2] = 5.;
        let reference = grid_surface::<R>([0., 0.], 1., &heights);
        // flat square probe with vertices only at its corners
        let probe = grid_surface::<P>([0., 0.], 2., &vec![vec![0.; 2]; 2]);

        let origin = [1., 1.];
        assert_eq!(contact_height_probe_vertices(&reference, &probe, origin), 0.);
        assert_eq!(reference.contact_height(&probe, origin), Some(5.));
    }

    /// A ridge in the reference crossing a crease in the probe,
    /// with no vertex of either at the crossing.
    #[test]
    fn contact_height_edge_crossing() {
        struct R;
        struct P;
        // ridge along y = 1
        let reference = Surface::<R>::builder(
            vec![
                coordinate!(0., 0., 0.),
                coordinate!(4., 0., 0.),
                coordinate!(0., 1., 1.),
                coordinate!(4., 1., 1.),
                coordinate!(0., 2., 0.),
                coordinate!(4., 2., 0.),
            ],
            vec![(0, 1, 3), (0, 2, 3), (2, 3, 5), (2, 4, 5)],
        )
        .unwrap()
        .build()
        .unwrap();
        // valley along x = 1
        let probe = Surface::<P>::builder(
            vec![
                coordinate!(0., 0., 1.),
                coordinate!(1., 0., 0.),
                coordinate!(2., 0., 1.),
                coordinate!(0., 2., 1.),
                coordinate!(1., 2., 0.),
                coordinate!(2., 2., 1.),
            ],
            vec![(0, 1, 4), (0, 3, 4), (1, 2, 5), (1, 4, 5)],
        )
        .unwrap()
        .build()
        .unwrap();

        let origin = [1., 0.];
        assert_eq!(contact_height_probe_vertices(&reference, &probe, origin), 0.);
        assert_eq!(reference.contact_height(&probe, origin), Some(1.));
    }

    /// Contact height matches a brute force search over a fine grid of probe positions,
    /// for random surfaces whose grids do not align.
    #[test]
    fn contact_height_matches_brute_force() {
        struct R;
        struct P;

        // deterministic pseudo-random numbers in [0, 1)
        let mut seed = 0x2545f4914f6cdd1d_u64;
        let mut rand = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };

        let ref_heights = (0..7)
            .map(|_| (0..7).map(|_| rand() * 2.).collect())
            .collect::<Vec<_>>();
        let reference = grid_surface::<R>([0., 0.], 1., &ref_heights);
        let probe_heights = (0..4)
            .map(|_| (0..4).map(|_| rand()).collect())
            .collect::<Vec<_>>();
        let probe_spacing = 0.7;
        let probe_size = 3. * probe_spacing;
        let probe = grid_surface::<P>([0., 0.], probe_spacing, &probe_heights);

        let steps = 300;
        let step = probe_size / steps as f64;
        for _ in 0..20 {
            let origin = [
                rand() * (6. - probe_size),
                rand() * (6. - probe_size),
            ];
            let exact = reference.contact_height(&probe, origin).unwrap();

            let mut brute = f64::NEG_INFINITY;
            for ix in 0..=steps {
                for iy in 0..=steps {
                    let u = [ix as f64 * step, iy as f64 * step];
                    let z_ref = reference
                        .height_at([u[0] + origin[0], u[1] + origin[1]])
                        .unwrap();
                    let z_probe = probe.height_at(u).unwrap();
                    brute = brute.max(z_ref - z_probe);
                }
            }

            // exact is the true maximum, so is never below a sample,
            // and is close to the max of a fine sampling.
            assert!(exact >= brute - 1e-9, "exact {exact} < brute {brute}");
            assert!(exact - brute < 0.05, "exact {exact} >> brute {brute}");
        }
    }

    #[test]
    fn build_rejects_identical_points() {
        struct S;
        // (1, 1, 0) is duplicated and sorts last.
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
            coordinate!(1., 1., 0.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3), (1, 2, 4)];
        let result = Surface::<S>::builder(points, faces).unwrap().build();
        assert_matches!(
            result,
            Err(error::Surface::DuplicatePoints { points }) if points == vec![vec![3, 4]]
        );
    }

    #[test]
    fn build_allows_shared_domain_points() {
        struct S;
        // (1, 1) has two heights.
        let points = vec![
            coordinate!(0., 0., 0.),
            coordinate!(0., 1., 0.),
            coordinate!(1., 0., 0.),
            coordinate!(1., 1., 0.),
            coordinate!(1., 1., 1.),
        ];
        let faces = vec![(0, 1, 2), (1, 2, 3), (1, 3, 4)];
        let surface = Surface::<S>::builder(points, faces).unwrap().build();
        assert!(surface.is_ok());
    }

    #[test]
    fn deserialize_rejects_invalid_faces() {
        struct S;
        let repr = SurfaceRepr {
            version: SURFACE_FORMAT_VERSION,
            points: vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.]],
            faces: vec![[0, 1, 5]],
        };
        assert_matches!(
            Surface::<S>::try_from(repr),
            Err(error::Deserialize::Surface(
                error::Surface::InvalidFaceIndex(_)
            ))
        );
    }
}
