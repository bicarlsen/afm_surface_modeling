//! Load files into surfaces

use truck_polymesh::InnerSpace;

use crate::{frame, geometry};
use std::{cmp, collections::BTreeMap, fs, path::Path};

/// Load an STL file into a [`Surface`](crate::geometry::Surface).
pub fn load_stl<In>(path: impl AsRef<Path>) -> Result<geometry::Builder<In>, LoadError> {
    let mut file = fs::File::open(path).map_err(truck_polymesh::errors::Error::FromIO)?;
    let mesh = truck_polymesh::stl::read(&mut file, truck_polymesh::stl::StlType::Automatic)?;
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

/// Convert a mesh to a surface. The first point encountered is retained.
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
    let mut triangle_xmin = Vec::with_capacity(triangles.len());
    let mut triangle_xmax = Vec::with_capacity(triangles.len());
    let mut triangle_ymin = Vec::with_capacity(triangles.len());
    let mut triangle_ymax = Vec::with_capacity(triangles.len());
    let mut triangle_zmax = Vec::with_capacity(triangles.len());
    let mut triangle_boundaries = Vec::with_capacity(triangles.len());
    triangles.iter().enumerate().for_each(|(idx, triangle)| {
        let boundary = triangle_bounding_box(triangle, mesh.positions());
        triangle_xmin.push((idx, boundary.xmin));
        triangle_xmax.push((idx, boundary.xmax));
        triangle_ymin.push((idx, boundary.ymin));
        triangle_ymax.push((idx, boundary.ymax));
        triangle_zmax.push((idx, boundary.zmax));
        triangle_boundaries.push(boundary);
    });
    triangle_xmin.sort_by(|(_, a), (_, b)| a.total_cmp(b));
    triangle_xmax.sort_by(|(_, a), (_, b)| a.total_cmp(b));
    triangle_ymin.sort_by(|(_, a), (_, b)| a.total_cmp(b));
    triangle_ymax.sort_by(|(_, a), (_, b)| a.total_cmp(b));
    triangle_zmax.sort_by(|(_, a), (_, b)| a.total_cmp(b));
    let (xmin_idx, xmin_val): (Vec<_>, Vec<_>) = triangle_xmin.into_iter().unzip();
    let (xmax_idx, xmax_val): (Vec<_>, Vec<_>) = triangle_xmax.into_iter().unzip();
    let (ymin_idx, ymin_val): (Vec<_>, Vec<_>) = triangle_ymin.into_iter().unzip();
    let (ymax_idx, ymax_val): (Vec<_>, Vec<_>) = triangle_ymax.into_iter().unzip();
    let (zmax_idx, zmax_val): (Vec<_>, Vec<_>) = triangle_zmax.into_iter().unzip();

    let surface_triangles = triangles
        .iter()
        .enumerate()
        .filter(|(idx, triangle)| {
            let bounding_box = &triangle_boundaries[*idx];
            let mut idx_x_min = match xmax_val.binary_search_by(|a| a.total_cmp(&bounding_box.xmin))
            {
                Ok(idx) => idx,
                Err(idx) => idx,
            };
            let mut idx_x_max = match xmin_val.binary_search_by(|a| a.total_cmp(&bounding_box.xmax))
            {
                Ok(idx) => idx,
                Err(idx) => idx,
            };
            let mut idx_y_min = match ymax_val.binary_search_by(|a| a.total_cmp(&bounding_box.ymin))
            {
                Ok(idx) => idx,
                Err(idx) => idx,
            };
            let mut idx_y_max = match ymin_val.binary_search_by(|a| a.total_cmp(&bounding_box.ymax))
            {
                Ok(idx) => idx,
                Err(idx) => idx,
            };
            let mut idx_z_min = match zmax_val.binary_search_by(|a| a.total_cmp(&bounding_box.zmin))
            {
                Ok(idx) => idx,
                Err(idx) => idx,
            };
            while idx_x_min < xmax_val.len() - 1 && bounding_box.xmin == xmax_val[idx_x_min + 1] {
                idx_x_min += 1;
            }
            while idx_x_max > 0 && bounding_box.xmax == xmin_val[idx_x_max - 1] {
                idx_x_max -= 1;
            }
            while idx_y_min < ymax_val.len() - 1 && bounding_box.ymin == ymax_val[idx_y_min + 1] {
                idx_y_min += 1;
            }
            while idx_y_max > 0 && bounding_box.ymax == ymin_val[idx_y_max - 1] {
                idx_y_max -= 1;
            }
            while idx_z_min < zmax_val.len() - 1 && bounding_box.zmin == zmax_val[idx_z_min + 1] {
                idx_z_min += 1;
            }

            let mut above = vec![true; triangles.len()];
            above[*idx] = false;
            xmin_idx.iter().skip(idx_x_max).for_each(|idx| {
                above[*idx] = false;
            });
            xmax_idx.iter().take(idx_x_min).for_each(|idx| {
                above[*idx] = false;
            });
            ymin_idx.iter().skip(idx_y_max).for_each(|idx| {
                above[*idx] = false;
            });
            ymax_idx.iter().take(idx_y_min).for_each(|idx| {
                above[*idx] = false;
            });
            zmax_idx.iter().take(idx_z_min).for_each(|idx| {
                above[*idx] = false;
            });
            let above = above
                .into_iter()
                .enumerate()
                .filter_map(|(idx, above)| above.then_some(idx))
                .collect::<Vec<_>>();

            let target = triangle
                .iter()
                .map(|pt| positions[pt.pos])
                .map(|pos| [pos.x, pos.y])
                .collect::<Vec<[f64; 2]>>();

            let cover = above
                .iter()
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

            let coordinate_scale = target
                .iter()
                .flat_map(|point| point.iter())
                .map(|coordinate| coordinate.abs())
                .fold(1.0, f64::max);
            let perimeter = target
                .iter()
                .zip(target.iter().cycle().skip(1))
                .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
                .sum::<f64>();
            let area_tolerance = f64::EPSILON * coordinate_scale * perimeter * 4.0;
            shapes_have_area(&uncovered, area_tolerance)
        })
        .map(|(idx, _)| idx)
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

    #[test]
    fn mesh_to_surface_keeps_only_hemisphere_cap() {
        struct F0;

        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests")
            .join("data")
            .join("probe-hemisphere.stl");
        let surface = load_stl::<F0>(path).unwrap().build().unwrap();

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
