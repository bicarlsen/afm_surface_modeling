//! Load files into surfaces

use truck_polymesh::InnerSpace;

use crate::{geometry, spatial};
use rayon::iter::{IndexedParallelIterator, IntoParallelRefIterator, ParallelIterator};
use std::{
    cmp,
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Read,
    path::Path,
};

/// Load an STL file into a [`Surface`](crate::geometry::Surface).
pub fn load_stl<R, In>(file: R) -> Result<geometry::Builder<In>, LoadError>
where
    R: Read,
{
    let mesh = truck_polymesh::stl::read(file, truck_polymesh::stl::StlType::Automatic)?;
    mesh_to_surface(mesh).map_err(LoadError::Surface)
}

pub fn save_stl<In>(
    surface: &geometry::Surface<In>,
    path: impl AsRef<Path>,
) -> Result<(), truck_polymesh::errors::Error> {
    let mesh = surface_to_mesh(surface);
    let mut file = fs::File::create(path).map_err(truck_polymesh::errors::Error::FromIO)?;
    truck_polymesh::stl::write(&mesh, &mut file, truck_polymesh::stl::StlType::Binary)
}

fn idx_to_vertex(idx: usize) -> truck_polymesh::StandardVertex {
    truck_polymesh::StandardVertex {
        pos: idx,
        uv: None,
        nor: None,
    }
}

/// Convert a mesh to a surface.
///
/// Faces that are shadowed, i.e. completely covered by faces above them, are removed.
/// Vertical faces (e.g. walls) have no area in the domain and so can not be covered.
/// They are retained only if all of their points are on a visible non-vertical face,
/// so walls joining visible faces (e.g. a step) are kept while walls leading to shadowed
/// points (e.g. the sides of a solid) are removed.
/// Points may therefore share an (x, y) position.
fn mesh_to_surface<In>(
    mesh: truck_polymesh::PolygonMesh,
) -> Result<geometry::Builder<In>, geometry::error::Surface> {
    use i_overlay::{
        core::{fill_rule::FillRule, overlay_rule::OverlayRule},
        float::single::SingleFloatOverlay as _,
    };

    #[derive(derive_more::Deref)]
    struct Point3Ordered<'a>(&'a truck_polymesh::Point3);
    impl<'a> PartialEq for Point3Ordered<'a> {
        fn eq(&self, other: &Self) -> bool {
            if !matches!(self.0.z.total_cmp(&other.0.z), cmp::Ordering::Equal) {
                return false;
            }
            if !matches!(self.0.y.total_cmp(&other.0.y), cmp::Ordering::Equal) {
                return false;
            }
            return matches!(self.0.x.total_cmp(&other.0.x), cmp::Ordering::Equal);
        }
    }
    impl<'a> Eq for Point3Ordered<'a> {}
    impl<'a> PartialOrd for Point3Ordered<'a> {
        fn partial_cmp(&self, other: &Self) -> Option<cmp::Ordering> {
            match self.0.z.partial_cmp(&other.0.z) {
                Some(cmp::Ordering::Equal) => {}
                res => return res,
            }
            match self.0.y.partial_cmp(&other.0.y) {
                Some(cmp::Ordering::Equal) => {}
                res => return res,
            }
            return self.0.x.partial_cmp(&other.0.x);
        }
    }
    impl<'a> Ord for Point3Ordered<'a> {
        fn cmp(&self, other: &Self) -> cmp::Ordering {
            match self.partial_cmp(other) {
                Some(res) => res,
                None => panic!("could not compare points"),
            }
        }
    }

    let positions = mesh.positions();
    let triangles = mesh.tri_faces();
    let triangle_boundaries = triangles
        .iter()
        .map(|triangle| triangle_bounding_box(triangle, positions))
        .collect::<Vec<_>>();
    let triangle_bboxes = triangle_boundaries
        .iter()
        .map(|bbox| [[bbox.xmin, bbox.ymin], [bbox.xmax, bbox.ymax]])
        .collect::<Vec<_>>();
    let triangle_grid = spatial::Grid::new(
        spatial::bbox(positions.iter().map(|pos| [pos.x, pos.y])),
        &triangle_bboxes,
    );

    let vertical = triangles
        .iter()
        .map(|triangle| is_vertical(triangle, positions))
        .collect::<Vec<_>>();

    let surface_triangles = triangles
        .par_iter()
        .enumerate()
        .filter(|(idx, triangle)| {
            if vertical[*idx] {
                // Visibility of vertical faces is decided once all other faces are known.
                return true;
            }

            // Triangles that may cover this one:
            // their domains overlap with non-zero area and they are not entirely below.
            let bounding_box = &triangle_boundaries[*idx];
            let mut above = Vec::new();
            triangle_grid.for_each_in(triangle_bboxes[*idx], |other| {
                let other_box = &triangle_boundaries[other];
                if other != *idx
                    && other_box.xmin < bounding_box.xmax
                    && other_box.xmax > bounding_box.xmin
                    && other_box.ymin < bounding_box.ymax
                    && other_box.ymax > bounding_box.ymin
                    && other_box.zmax > bounding_box.zmin
                {
                    above.push(other);
                }
            });
            above.sort();
            above.dedup();

            let target = triangle
                .iter()
                .map(|pt| positions[pt.pos])
                .map(|pos| [pos.x, pos.y])
                .collect::<Vec<[f64; 2]>>();

            let cover = above
                .iter()
                .filter(|idx| !vertical[**idx])
                .filter_map(|idx| {
                    let ctri = &triangles[*idx];
                    let cover_triangle = ctri
                        .iter()
                        .map(|pt| positions[pt.pos])
                        .map(|pos| [pos.x, pos.y])
                        .collect::<Vec<[f64; 2]>>();
                    let common = target.overlay_as::<i64>(
                        &cover_triangle,
                        OverlayRule::Intersect,
                        FillRule::EvenOdd,
                    );
                    if common.is_empty() {
                        return None;
                    }

                    let contour = &common[0][0];
                    let (x, y) = contour
                        .iter()
                        .fold((0.0, 0.0), |(x, y), point| (x + point[0], y + point[1]));
                    let point = truck_polymesh::Point2::new(
                        x / contour.len() as f64,
                        y / contour.len() as f64,
                    );
                    let z_tri = height(point, triangle, positions);
                    let z_cover = height(point, ctri, positions);
                    (z_cover > z_tri).then_some(cover_triangle)
                })
                .collect::<Vec<_>>();

            if cover.is_empty() {
                return true;
            }

            let mut uncovered =
                target.overlay_as::<i64>(&cover[0], OverlayRule::Difference, FillRule::EvenOdd);
            for triangle in cover.iter().skip(1) {
                uncovered = uncovered.overlay_as::<i64>(
                    &triangle,
                    OverlayRule::Difference,
                    FillRule::EvenOdd,
                );
            }

            shapes_have_area(&uncovered, area_tolerance(&target))
        })
        .map(|(idx, _)| idx)
        .collect::<Vec<_>>();

    // Remove vertical faces with a shadowed point,
    // i.e. a point not on any visible non-vertical face.
    let visible_points = surface_triangles
        .iter()
        .filter(|idx| !vertical[**idx])
        .flat_map(|idx| triangles[*idx].iter())
        .map(|point| Point3Ordered(&positions[point.pos]))
        .collect::<BTreeSet<_>>();
    let surface_triangles = surface_triangles
        .into_iter()
        .filter(|idx| {
            !vertical[*idx]
                || triangles[*idx]
                    .iter()
                    .all(|point| visible_points.contains(&Point3Ordered(&positions[point.pos])))
        })
        .collect::<Vec<_>>();

    let mut points = Vec::with_capacity(surface_triangles.len() + 2);
    let mut faces = Vec::with_capacity(surface_triangles.len());
    let mut points_map = BTreeMap::new();
    for idx in surface_triangles {
        let mut face = [0; 3];
        for (pos_idx, point) in triangles[idx].iter().enumerate() {
            let pos = &positions[point.pos];
            let pos_key = Point3Ordered(pos);
            let idx = match points_map.get(&pos_key) {
                Some(idx) => *idx,
                None => {
                    let idx = points.len();
                    points.push(pos);
                    points_map.insert(pos_key, idx);
                    idx
                }
            };

            face[pos_idx] = idx;
        }
        faces.push((face[0], face[1], face[2]));
    }

    let points = points
        .into_iter()
        .map(|pt| geometry::Point3::build(pt.x, pt.y, pt.z))
        .collect();

    geometry::Surface::builder(points, faces)
}

/// Minimum area for a shape derived from the projection of `triangle` onto the
/// domain to be considered non-empty.
fn area_tolerance(triangle: &[[f64; 2]]) -> f64 {
    let coordinate_scale = triangle
        .iter()
        .flat_map(|point| point.iter())
        .map(|coordinate| coordinate.abs())
        .fold(1.0, f64::max);
    let perimeter = triangle
        .iter()
        .zip(triangle.iter().cycle().skip(1))
        .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
        .sum::<f64>();
    f64::EPSILON * coordinate_scale * perimeter * 4.0
}

/// If the triangle is vertical, i.e. its projection onto the domain has no area.
fn is_vertical(
    triangle: &[truck_polymesh::StandardVertex; 3],
    positions: &[truck_polymesh::Point3],
) -> bool {
    let projection = triangle
        .iter()
        .map(|pt| positions[pt.pos])
        .map(|pos| [pos.x, pos.y])
        .collect::<Vec<[f64; 2]>>();
    shape_area(std::slice::from_ref(&projection)).abs() <= area_tolerance(&projection)
}

fn shapes_have_area(shapes: &[Vec<Vec<[f64; 2]>>], min_area: f64) -> bool {
    shapes.iter().any(|shape| shape_area(shape) > min_area)
}

fn shape_area(shape: &[Vec<[f64; 2]>]) -> f64 {
    shape
        .iter()
        .map(|contour| {
            contour
                .iter()
                .zip(contour.iter().cycle().skip(1))
                .take(contour.len())
                .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
                .sum::<f64>()
                * 0.5
        })
        .sum()
}

/// Find the z coordinate of an xy point on the plane defined by face.
pub fn height(
    point: truck_polymesh::Point2,
    face: &[truck_polymesh::StandardVertex; 3],
    positions: &Vec<truck_polymesh::Point3>,
) -> f64 {
    let p1 = positions[face[0].pos];
    let p2 = positions[face[1].pos];
    let p3 = positions[face[2].pos];
    let v0 = truck_polymesh::Vector3::new(p1.x, p1.y, p1.z);
    let v1 = p1 - p2;
    let v2 = p1 - p3;
    let n = v1.cross(v2);
    let d = -n.dot(v0);

    -(n.x * point.x + n.y * point.y + d) / n.z
}

struct BoundingBox {
    xmin: f64,
    xmax: f64,
    ymin: f64,
    ymax: f64,
    zmin: f64,
    zmax: f64,
}
#[inline]
fn triangle_bounding_box(
    triangle: &[truck_polymesh::StandardVertex; 3],
    positions: &Vec<truck_polymesh::Point3>,
) -> BoundingBox {
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    for vertex in triangle {
        let pt = positions[vertex.pos];
        if pt.x < xmin {
            xmin = pt.x
        }
        if pt.x > xmax {
            xmax = pt.x
        }
        if pt.y < ymin {
            ymin = pt.y
        }
        if pt.y > ymax {
            ymax = pt.y
        }
        if pt.z < zmin {
            zmin = pt.z
        }
        if pt.z > zmax {
            zmax = pt.z
        }
    }

    BoundingBox {
        xmin,
        xmax,
        ymin,
        ymax,
        zmin,
        zmax,
    }
}

fn surface_to_mesh<In>(surface: &geometry::Surface<In>) -> truck_polymesh::PolygonMesh {
    let mesh_positions = surface
        .points()
        .iter_points()
        .map(|coord| {
            let pt = coord.point;
            truck_polymesh::cgmath::Point3::new(pt.x, pt.y, pt.z)
        })
        .collect();
    let attributes = truck_polymesh::StandardAttributes {
        positions: mesh_positions,
        uv_coords: vec![],
        normals: vec![],
    };

    let faces = surface
        .faces()
        .iter()
        .map(|face| {
            [
                idx_to_vertex(face.p1),
                idx_to_vertex(face.p2),
                idx_to_vertex(face.p3),
            ]
        })
        .collect();
    let faces = truck_polymesh::Faces::from_tri_and_quad_faces(faces, Vec::new());
    truck_polymesh::PolygonMesh::new(attributes, faces)
}

#[derive(Debug, derive_more::From)]
pub enum LoadError {
    Stl(truck_polymesh::errors::Error),
    Surface(geometry::error::Surface),
}

#[cfg(test)]
mod test {
    use std::fs;

    use super::idx_to_vertex;
    use super::{load_stl, mesh_to_surface, surface_to_mesh};
    use crate::{frame::d3, geometry};

    const SURFACE_LG_POINTS: [(f64, f64, f64); 16] = [
        (0., 0., 0.),
        (0., 1., 1.),
        (0., 2., 2.),
        (0., 3., 3.),
        (1., 0., 4.),
        (1., 1., 5.),
        (1., 2., 6.),
        (1., 3., 7.),
        (2., 0., 8.),
        (2., 1., 9.),
        (2., 2., 10.),
        (2., 3., 11.),
        (3., 0., 12.),
        (3., 1., 13.),
        (3., 2., 14.),
        (3., 3., 15.),
    ];
    const SURFACE_LG_FACES: [(usize, usize, usize); 18] = [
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

    #[test]
    fn mesh_to_surface_test() {
        struct F0;

        let mesh = std_to_mesh(&SURFACE_LG_POINTS, &SURFACE_LG_FACES);
        let mesh = mesh_to_surface::<F0>(mesh).unwrap().build().unwrap();
        let points = SURFACE_LG_POINTS
            .iter()
            .map(|(x, y, z)| d3::Coordinate::build(*x, *y, *z))
            .collect();

        let surface = geometry::Surface::<F0>::builder(points, Vec::from(SURFACE_LG_FACES))
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(mesh, surface);
    }

    #[test]
    fn mesh_to_surface_hides_face_when_cover_meets_at_a_vertex() {
        struct F0;

        let points = [
            (0., 0., 0.),
            (2., 0., 0.),
            (0., 2., 0.),
            (2., 0., 2.),
            (0., 2., 2.),
        ];
        let faces = [(0, 1, 2), (0, 3, 4)];
        let mesh = std_to_mesh(&points, &faces);

        let surface = mesh_to_surface::<F0>(mesh).unwrap().build().unwrap();

        assert_eq!(surface.faces().len(), 1);
    }

    /// Solid block with a step: upper plateau (z = 2) and lower plateau (z = 1)
    /// joined by a step wall, on a base (z = 0) with side walls.
    /// The step wall joins visible faces and must be kept.
    /// The base and side walls are shadowed and must be removed.
    #[test]
    fn mesh_to_surface_keeps_step_wall_removes_shadowed_walls() {
        struct F0;

        let points = [
            // upper plateau
            (0., 0., 2.), // 0
            (1., 0., 2.), // 1
            (0., 1., 2.), // 2
            (1., 1., 2.), // 3
            // lower plateau
            (1., 0., 1.), // 4
            (2., 0., 1.), // 5
            (1., 1., 1.), // 6
            (2., 1., 1.), // 7
            // base
            (0., 0., 0.), // 8
            (2., 0., 0.), // 9
            (0., 1., 0.), // 10
            (2., 1., 0.), // 11
        ];
        let faces = [
            // plateaus
            (0, 1, 2),
            (1, 2, 3),
            (4, 5, 6),
            (5, 6, 7),
            // step wall
            (1, 3, 4),
            (3, 4, 6),
            // base
            (8, 9, 10),
            (9, 10, 11),
            // side walls
            (0, 2, 8),
            (2, 8, 10),
            (5, 7, 9),
            (7, 9, 11),
        ];
        let mesh = std_to_mesh(&points, &faces);

        let surface = mesh_to_surface::<F0>(mesh).unwrap().build().unwrap();

        assert_eq!(surface.faces().len(), 6);
        let points = surface.points().iter_points().collect::<Vec<_>>();
        assert_eq!(points.len(), 8);
        assert!(points.iter().all(|pt| pt.point.z > 0.));
    }

    #[test]
    fn mesh_to_surface_keeps_only_hemisphere_cap() {
        struct F0;

        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests")
            .join("data")
            .join("probe-hemisphere-inverted-sm.stl");
        let mut file = fs::File::open(path).unwrap();
        let surface = load_stl::<_, F0>(&mut file).unwrap().build().unwrap();

        assert_eq!(surface.faces().len(), 36);
    }

    #[test]
    fn surface_to_mesh_test() {
        struct F0;

        let points = SURFACE_LG_POINTS
            .iter()
            .map(|(x, y, z)| d3::Coordinate::build(*x, *y, *z))
            .collect();
        let surface = geometry::Surface::<F0>::builder(points, Vec::from(SURFACE_LG_FACES))
            .unwrap()
            .build()
            .unwrap();
        let surface = surface_to_mesh(&surface);

        let mesh = std_to_mesh(&SURFACE_LG_POINTS, &SURFACE_LG_FACES);
        assert_eq!(surface.attributes(), mesh.attributes());
        // must manually check faces in case out of order
        assert_eq!(surface.faces().len(), mesh.faces().len());
        for face in surface.tri_faces().iter() {
            assert!(mesh.tri_faces().contains(face))
        }
    }

    fn std_to_mesh(
        positions: &[(f64, f64, f64)],
        faces: &[(usize, usize, usize)],
    ) -> truck_polymesh::PolygonMesh {
        let mesh_positions = positions
            .iter()
            .map(|(x, y, z)| truck_polymesh::cgmath::Point3::new(*x, *y, *z))
            .collect();
        let attributes = truck_polymesh::StandardAttributes {
            positions: mesh_positions,
            uv_coords: vec![],
            normals: vec![],
        };

        let faces = faces
            .iter()
            .map(|(p1, p2, p3)| [idx_to_vertex(*p1), idx_to_vertex(*p2), idx_to_vertex(*p3)])
            .collect();
        let faces = truck_polymesh::Faces::from_tri_and_quad_faces(faces, Vec::new());
        truck_polymesh::PolygonMesh::new(attributes, faces)
    }
}
