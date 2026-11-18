//! Load files into surfaces

use crate::geometry;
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

fn mesh_to_surface<In>(
    mesh: truck_polymesh::PolygonMesh,
) -> Result<geometry::Builder<In>, geometry::error::Surface> {
    #[derive(derive_more::Deref)]
    struct Point3Ordered<'a>(&'a truck_polymesh::Point3);
    impl<'a> PartialEq for Point3Ordered<'a> {
        fn eq(&self, other: &Self) -> bool {
            if !matches!(self.0.x.total_cmp(&other.0.x), cmp::Ordering::Equal) {
                return false;
            }
            if !matches!(self.0.y.total_cmp(&other.0.y), cmp::Ordering::Equal) {
                return false;
            }
            return matches!(self.0.x.total_cmp(&other.0.z), cmp::Ordering::Equal);
        }
    }
    impl<'a> Eq for Point3Ordered<'a> {}
    impl<'a> PartialOrd for Point3Ordered<'a> {
        fn partial_cmp(&self, other: &Self) -> Option<cmp::Ordering> {
            match self.0.x.partial_cmp(&other.0.x) {
                Some(cmp::Ordering::Equal) => {}
                res => return res,
            }
            match self.0.y.partial_cmp(&other.0.y) {
                Some(cmp::Ordering::Equal) => {}
                res => return res,
            }
            return self.0.z.partial_cmp(&other.0.z);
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

    let triangles = mesh.tri_faces();
    let positions = mesh.positions();
    let mut points = Vec::with_capacity(triangles.len());
    let mut faces = Vec::with_capacity(triangles.len());
    let mut points_idx = BTreeMap::new();
    for triangle in triangles {
        let mut face = [0; 3];
        for (pos_idx, point) in triangle.iter().enumerate() {
            let pos = &positions[point.pos];
            let pos_key = Point3Ordered(pos);
            let idx = match points_idx.get(&pos_key) {
                Some(idx) => *idx,
                None => {
                    let idx = points.len();
                    points.push(pos);
                    points_idx.insert(pos_key, idx);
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
    use crate::{
        frame::d3,
        geometry,
        stl::{mesh_to_surface, surface_to_mesh},
    };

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
