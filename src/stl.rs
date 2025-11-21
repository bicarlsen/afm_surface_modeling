//! Load files into surfaces

use crate::geometry;
use std::{fs, io, path::Path};

/// Load an STL file into a [`Surface`](crate::geometry::Surface).
pub fn load_stl<In>(path: impl AsRef<Path>) -> Result<geometry::Surface<In>, Error> {
    let mut file = fs::File::open(path)?;
    let mesh = truck_polymesh::stl::read(&mut file, truck_polymesh::stl::StlType::Automatic)?;
    mesh_to_surface(mesh)
}

fn mesh_to_surface<In>(mesh: truck_polymesh::PolygonMesh) -> Result<geometry::Surface<In>, Error> {
    let triangles = mesh.tri_faces();
    let positions = mesh.positions();
    let mut points = Vec::with_capacity(triangles.len());
    let mut faces = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        let mut face = [0; 3];
        for (pos_idx, point) in triangle.iter().enumerate() {
            let pos = &positions[point.pos];
            let idx = points.iter().position(|pt| *pt == pos);
            if let Some(idx) = idx {
                face[pos_idx] = idx;
            } else {
                face[pos_idx] = points.len();
                points.push(pos);
            }
        }
        faces.push((face[0], face[1], face[2]));
    }

    let points = points
        .into_iter()
        .map(|pt| geometry::Point3::build(pt.x, pt.y, pt.z))
        .collect();

    let surface = geometry::Surface::new(points, faces)?;
    Ok(surface)
}

#[derive(Debug, derive_more::From)]
pub enum Error {
    Io(io::Error),
    Stl(truck_polymesh::errors::Error),
    Surface(geometry::error::Surface),
}

#[cfg(test)]
mod test {
    use crate::{frame::d3, geometry, stl::mesh_to_surface};

    #[test]
    fn mesh_to_surface_test() {
        struct F0;

        let points = vec![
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
        let faces = vec![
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

        let mesh = std_to_mesh(&points, &faces);
        let mesh = mesh_to_surface::<F0>(mesh).unwrap();

        let points = points
            .into_iter()
            .map(|(x, y, z)| d3::Coordinate::build(x, y, z))
            .collect();
        let surface = geometry::Surface::<F0>::new(points, faces).unwrap();

        assert_eq!(mesh, surface);
    }

    fn std_to_mesh(
        positions: &Vec<(f64, f64, f64)>,
        faces: &Vec<(usize, usize, usize)>,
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

    fn idx_to_vertex(idx: usize) -> truck_polymesh::StandardVertex {
        truck_polymesh::StandardVertex {
            pos: idx,
            uv: None,
            nor: None,
        }
    }
}
