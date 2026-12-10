//! Spatial indexing in the x-y plane.

/// Axis-aligned bounding box `[min, max]` of `[x, y]` coordinates.
pub(crate) type BBox = [[f64; 2]; 2];

/// Uniform grid of buckets over a rectangle.
///
/// Each item is stored in every cell its bounding box overlaps,
/// so a query only needs to inspect the cells overlapping the query region.
/// Within a cell, items are stored in ascending index order.
/// Queries outside the grid's bounds are clamped to the edge cells.
#[derive(Clone)]
pub(crate) struct Grid {
    min: [f64; 2],
    /// Inverse cell size. `0` if the grid has no extent in that dimension.
    inv_cell: [f64; 2],
    /// Number of cells in each dimension.
    cells: [usize; 2],
    /// Items of cell `i` are `items[offsets[i]..offsets[i + 1]]`.
    offsets: Vec<usize>,
    items: Vec<usize>,
}

impl Grid {
    /// Create a grid over `bounds` containing items with the given bounding boxes.
    /// The grid has approximately one cell per item.
    pub fn new(bounds: BBox, items: &[BBox]) -> Self {
        let [min, max] = bounds;
        let size = [max[0] - min[0], max[1] - min[1]];
        let target = items.len().max(1) as f64;
        let cells = if size[0] > 0. && size[1] > 0. {
            let cell = (size[0] * size[1] / target).sqrt();
            [
                ((size[0] / cell).ceil() as usize).max(1),
                ((size[1] / cell).ceil() as usize).max(1),
            ]
        } else if size[0] > 0. {
            [target as usize, 1]
        } else if size[1] > 0. {
            [1, target as usize]
        } else {
            [1, 1]
        };
        let inv_cell = [0, 1].map(|dim| {
            if size[dim] > 0. {
                cells[dim] as f64 / size[dim]
            } else {
                0.
            }
        });

        // count items per cell, then fill
        let mut offsets = vec![0; cells[0] * cells[1] + 1];
        for bbox in items {
            Self::cells_in(min, inv_cell, cells, *bbox, |cell| offsets[cell + 1] += 1);
        }
        for cell in 0..offsets.len() - 1 {
            offsets[cell + 1] += offsets[cell];
        }
        let mut cursor = offsets.clone();
        let mut cell_items = vec![0; *offsets.last().unwrap()];
        for (idx, bbox) in items.iter().enumerate() {
            Self::cells_in(min, inv_cell, cells, *bbox, |cell| {
                cell_items[cursor[cell]] = idx;
                cursor[cell] += 1;
            });
        }

        Self {
            min,
            inv_cell,
            cells,
            offsets,
            items: cell_items,
        }
    }

    fn cell_coord(min: f64, inv_cell: f64, cells: usize, value: f64) -> usize {
        let cell = ((value - min) * inv_cell).floor();
        if cell <= 0. {
            0
        } else {
            (cell as usize).min(cells - 1)
        }
    }

    fn cells_in(
        min: [f64; 2],
        inv_cell: [f64; 2],
        cells: [usize; 2],
        bbox: BBox,
        mut f: impl FnMut(usize),
    ) {
        let [lo, hi] = bbox;
        let x0 = Self::cell_coord(min[0], inv_cell[0], cells[0], lo[0]);
        let x1 = Self::cell_coord(min[0], inv_cell[0], cells[0], hi[0]);
        let y0 = Self::cell_coord(min[1], inv_cell[1], cells[1], lo[1]);
        let y1 = Self::cell_coord(min[1], inv_cell[1], cells[1], hi[1]);
        for y in y0..=y1 {
            for x in x0..=x1 {
                f(y * cells[0] + x);
            }
        }
    }

    fn for_each_cell(&self, bbox: BBox, f: impl FnMut(usize)) {
        Self::cells_in(self.min, self.inv_cell, self.cells, bbox, f)
    }

    /// Items in the cell containing `point`, in ascending order.
    pub fn at(&self, point: [f64; 2]) -> &[usize] {
        let x = Self::cell_coord(self.min[0], self.inv_cell[0], self.cells[0], point[0]);
        let y = Self::cell_coord(self.min[1], self.inv_cell[1], self.cells[1], point[1]);
        let cell = y * self.cells[0] + x;
        &self.items[self.offsets[cell]..self.offsets[cell + 1]]
    }

    /// Call `f` for each item in a cell overlapping `bbox`.
    ///
    /// # Notes
    /// + An item overlapping several cells is visited once per cell.
    pub fn for_each_in(&self, bbox: BBox, mut f: impl FnMut(usize)) {
        self.for_each_cell(bbox, |cell| {
            for item in &self.items[self.offsets[cell]..self.offsets[cell + 1]] {
                f(*item);
            }
        })
    }
}

/// Bounding box of a set of points.
pub(crate) fn bbox(points: impl IntoIterator<Item = [f64; 2]>) -> BBox {
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for pt in points {
        for dim in 0..2 {
            min[dim] = min[dim].min(pt[dim]);
            max[dim] = max[dim].max(pt[dim]);
        }
    }
    [min, max]
}

/// Twice the signed area of triangle `(a, b, c)`.
/// Positive if counter-clockwise.
#[inline]
pub(crate) fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// If `p` is in the closed triangle `(a, b, c)`.
/// Degenerate (zero area) triangles contain no points.
#[inline]
pub(crate) fn triangle_contains(a: [f64; 2], b: [f64; 2], c: [f64; 2], p: [f64; 2]) -> bool {
    if orient(a, b, c) == 0. {
        return false;
    }
    let d1 = orient(a, b, p);
    let d2 = orient(b, c, p);
    let d3 = orient(c, a, p);
    (d1 >= 0. && d2 >= 0. && d3 >= 0.) || (d1 <= 0. && d2 <= 0. && d3 <= 0.)
}

/// Intersection of segments `a0-a1` and `b0-b1`.
///
/// # Returns
/// `(t, s)` such that the intersection is at `a0 + t (a1 - a0) = b0 + s (b1 - b0)`,
/// or `None` if the segments do not intersect or are parallel.
#[inline]
pub(crate) fn segment_intersection(
    a0: [f64; 2],
    a1: [f64; 2],
    b0: [f64; 2],
    b1: [f64; 2],
) -> Option<(f64, f64)> {
    let da = [a1[0] - a0[0], a1[1] - a0[1]];
    let db = [b1[0] - b0[0], b1[1] - b0[1]];
    let denom = da[0] * db[1] - da[1] * db[0];
    if denom == 0. {
        return None;
    }
    let ab = [b0[0] - a0[0], b0[1] - a0[1]];
    let t = (ab[0] * db[1] - ab[1] * db[0]) / denom;
    let s = (ab[0] * da[1] - ab[1] * da[0]) / denom;
    ((0. ..=1.).contains(&t) && (0. ..=1.).contains(&s)).then_some((t, s))
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn grid_finds_overlapping_items() {
        let items = [
            [[0., 0.], [1., 1.]],
            [[1., 1.], [2., 2.]],
            [[0., 1.5], [0.5, 2.]],
        ];
        let grid = Grid::new([[0., 0.], [2., 2.]], &items);

        assert!(grid.at([0.5, 0.5]).contains(&0));
        assert!(grid.at([1.5, 1.5]).contains(&1));
        assert!(grid.at([0.25, 1.75]).contains(&2));
        // shared corner
        assert!(grid.at([1., 1.]).contains(&0) || grid.at([1., 1.]).contains(&1));
        // outside is clamped
        assert!(grid.at([-5., -5.]).contains(&0));

        let mut found = vec![];
        grid.for_each_in([[0., 0.], [2., 2.]], |idx| found.push(idx));
        found.sort();
        found.dedup();
        assert_eq!(found, vec![0, 1, 2]);
    }

    #[test]
    fn grid_items_on_cell_boundary() {
        // every item must be found at every point of its bbox
        let items = (0..10)
            .flat_map(|x| (0..10).map(move |y| (x as f64, y as f64)))
            .map(|(x, y)| [[x, y], [x + 1., y + 1.]])
            .collect::<Vec<_>>();
        let grid = Grid::new([[0., 0.], [10., 10.]], &items);
        for (idx, [lo, hi]) in items.iter().enumerate() {
            for p in [*lo, *hi, [lo[0], hi[1]], [hi[0], lo[1]]] {
                assert!(grid.at(p).contains(&idx), "item {idx} not found at {p:?}");
            }
        }
    }

    #[test]
    fn degenerate_grid() {
        let items = [[[0., 0.], [0., 1.]], [[0., 1.], [0., 2.]]];
        let grid = Grid::new([[0., 0.], [0., 2.]], &items);
        assert!(grid.at([0., 0.5]).contains(&0));
        assert!(grid.at([0., 1.5]).contains(&1));
    }

    #[test]
    fn triangle_contains_test() {
        let (a, b, c) = ([0., 0.], [1., 0.], [0., 1.]);
        assert!(triangle_contains(a, b, c, [0.25, 0.25]));
        assert!(triangle_contains(a, b, c, [0., 0.]));
        assert!(triangle_contains(a, b, c, [0.5, 0.]));
        assert!(triangle_contains(a, b, c, [0.5, 0.5]));
        assert!(!triangle_contains(a, b, c, [0.75, 0.75]));
        assert!(!triangle_contains(a, b, c, [-0.1, 0.5]));
        // clockwise
        assert!(triangle_contains(a, c, b, [0.25, 0.25]));
        // degenerate
        assert!(!triangle_contains(a, b, [2., 0.], [0.5, 0.]));
    }

    #[test]
    fn segment_intersection_test() {
        let (t, s) = segment_intersection([0., 0.], [2., 2.], [0., 2.], [2., 0.]).unwrap();
        assert_eq!((t, s), (0.5, 0.5));
        assert!(segment_intersection([0., 0.], [1., 1.], [0., 2.], [0.9, 1.1]).is_none());
        assert!(segment_intersection([0., 0.], [1., 0.], [0., 1.], [1., 1.]).is_none());
        // touching at an endpoint
        assert!(segment_intersection([0., 0.], [1., 0.], [1., 0.], [1., 1.]).is_some());
    }
}
