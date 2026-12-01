//! Load files into surfaces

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

// fn mesh_to_surface<In>(
//     mesh: truck_polymesh::PolygonMesh,
// ) -> Result<geometry::Builder<In>, geometry::error::Surface> {
//     #[derive(derive_more::Deref)]
//     struct Point3Ordered<'a>(&'a truck_polymesh::Point3);
//     impl<'a> PartialEq for Point3Ordered<'a> {
//         fn eq(&self, other: &Self) -> bool {
//             if !matches!(self.0.x.total_cmp(&other.0.x), cmp::Ordering::Equal) {
//                 return false;
//             }
//             if !matches!(self.0.y.total_cmp(&other.0.y), cmp::Ordering::Equal) {
//                 return false;
//             }
//             return matches!(self.0.x.total_cmp(&other.0.z), cmp::Ordering::Equal);
//         }
//     }
//     impl<'a> Eq for Point3Ordered<'a> {}
//     impl<'a> PartialOrd for Point3Ordered<'a> {
//         fn partial_cmp(&self, other: &Self) -> Option<cmp::Ordering> {
//             match self.0.x.partial_cmp(&other.0.x) {
//                 Some(cmp::Ordering::Equal) => {}
//                 res => return res,
//             }
//             match self.0.y.partial_cmp(&other.0.y) {
//                 Some(cmp::Ordering::Equal) => {}
//                 res => return res,
//             }
//             return self.0.z.partial_cmp(&other.0.z);
//         }
//     }
//     impl<'a> Ord for Point3Ordered<'a> {
//         fn cmp(&self, other: &Self) -> cmp::Ordering {
//             match self.partial_cmp(other) {
//                 Some(res) => res,
//                 None => panic!("could not compare points"),
//             }
//         }
//     }

//     let triangles = mesh.tri_faces();
//     let positions = mesh.positions();
//     let mut points = Vec::with_capacity(triangles.len());
//     let mut faces = Vec::with_capacity(triangles.len());
//     let mut points_idx = BTreeMap::new();
//     for triangle in triangles {
//         let mut face = [0; 3];
//         for (pos_idx, point) in triangle.iter().enumerate() {
//             let pos = &positions[point.pos];
//             let pos_key = Point3Ordered(pos);
//             let idx = match points_idx.get(&pos_key) {
//                 Some(idx) => *idx,
//                 None => {
//                     let idx = points.len();
//                     points.push(pos);
//                     points_idx.insert(pos_key, idx);
//                     idx
//                 }
//             };

//             face[pos_idx] = idx;
//         }
//         faces.push((face[0], face[1], face[2]));
//     }

//     let points = points
//         .into_iter()
//         .map(|pt| geometry::Point3::build(pt.x, pt.y, pt.z))
//         .collect();

//     geometry::Surface::builder(points, faces)
// }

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
            while idx_x_max > 0 && bounding_box.xmin == xmax_val[idx_x_max - 1] {
                idx_x_max -= 1;
            }
            while idx_y_min < ymax_val.len() - 1 && bounding_box.ymin == ymax_val[idx_y_min + 1] {
                idx_y_min += 1;
            }
            while idx_y_max > 0 && bounding_box.ymin == ymax_val[idx_y_max - 1] {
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

            if above.is_empty() {
                return true;
            }

            let above_z_min = above
                .iter()
                .flat_map(|idx| triangles[*idx])
                .map(|pt| positions[pt.pos])
                .fold(
                    f64::INFINITY,
                    |min, pos| if pos.z < min { pos.z } else { min },
                );

            if above_z_min >= bounding_box.zmax {
                return false;
            }

            let target = triangle
                .iter()
                .map(|pt| positions[pt.pos])
                .map(|pos| [pos.x, pos.y])
                .collect::<Vec<[f64; 2]>>();

            let cover = above
                .iter()
                .map(|idx| triangles[*idx])
                .map(|triangle| {
                    triangle
                        .iter()
                        .map(|pt| positions[pt.pos])
                        .map(|pos| [pos.x, pos.y])
                        .collect::<Vec<[f64; 2]>>()
                })
                .collect::<Vec<_>>();

            let mut uncovered =
                target.overlay(&cover[0], OverlayRule::Difference, FillRule::Positive);
            for triangle in cover.iter().skip(1) {
                uncovered =
                    uncovered.overlay(&triangle, OverlayRule::Difference, FillRule::EvenOdd);
            }

            !uncovered.is_empty()
        })
        .map(|(idx, _)| idx)
        .collect::<Vec<_>>();
    dbg!(surface_triangles.len());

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
