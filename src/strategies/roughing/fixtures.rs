//! Geometrias deterministas de referencia. Solo se compila con cfg(test).
//! Coordenadas en mm, sin depender de contactos, trayectorias ni simulacion CAM.
use std::{
    fs, io,
    path::{Path, PathBuf},
};

pub(super) const STOCK_MIN: [f64; 3] = [0.0; 3];
pub(super) const STOCK_MAX: [f64; 3] = [24.0, 24.0, 12.0];
type Point = [i32; 3];
type Triangle = [Point; 3];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Fixture {
    Flat,
    Step,
    Ramp,
    Island,
    Pocket,
    Channel,
}

impl Fixture {
    pub(super) const ALL: [Self; 6] = [
        Self::Flat,
        Self::Step,
        Self::Ramp,
        Self::Island,
        Self::Pocket,
        Self::Channel,
    ];

    /// Envolvente superior del solido cerrado; en un escalon vale la cara mas alta.
    /// None fuera del dominio XY. No es una altura de contacto de herramienta.
    pub(super) fn height_at(self, x: f64, y: f64) -> Option<f64> {
        if !(0.0..=24.0).contains(&x) || !(0.0..=24.0).contains(&y) {
            return None;
        }
        let island = (8.0..=16.0).contains(&x) && (8.0..=16.0).contains(&y);
        let pocket = x > 8.0 && x < 16.0 && y > 8.0 && y < 16.0;
        Some(match self {
            Self::Flat => 8.0,
            Self::Step => {
                if x < 12.0 {
                    4.0
                } else {
                    12.0
                }
            }
            Self::Ramp => 4.0 + x / 3.0,
            Self::Island => {
                if island {
                    12.0
                } else {
                    4.0
                }
            }
            Self::Pocket => {
                if pocket {
                    4.0
                } else {
                    12.0
                }
            }
            Self::Channel => {
                if x > 8.0 && x < 12.0 {
                    4.0
                } else {
                    12.0
                }
            }
        })
    }

    /// Volumen analitico del objetivo, no del material restante tras mecanizar.
    pub(super) fn volume(self) -> f64 {
        match self {
            Self::Flat | Self::Step | Self::Ramp => 4608.0,
            Self::Island => 2816.0,
            Self::Pocket => 6400.0,
            Self::Channel => 6144.0,
        }
    }

    // Generador independiente de height_at: celdas solidas de 4 mm.
    fn occupied(self, x: i32, y: i32, z: i32) -> bool {
        if !(0..6).contains(&x) || !(0..6).contains(&y) || !(0..3).contains(&z) {
            return false;
        }
        let layers = match self {
            Self::Flat => 2,
            Self::Step => {
                if x < 3 {
                    1
                } else {
                    3
                }
            }
            Self::Island => {
                if (2..4).contains(&x) && (2..4).contains(&y) {
                    3
                } else {
                    1
                }
            }
            Self::Pocket => {
                if (2..4).contains(&x) && (2..4).contains(&y) {
                    1
                } else {
                    3
                }
            }
            Self::Channel => {
                if x == 2 {
                    1
                } else {
                    3
                }
            }
            Self::Ramp => unreachable!("La rampa se construye como un prisma"),
        };
        z < layers
    }

    fn triangles(self) -> Vec<Triangle> {
        let mut mesh = Vec::new();
        if self == Self::Ramp {
            let vertices = [
                [0, 0, 0],
                [24, 0, 0],
                [24, 24, 0],
                [0, 24, 0],
                [0, 0, 4],
                [24, 0, 12],
                [24, 24, 12],
                [0, 24, 4],
            ];
            for (_, face) in FACES {
                quad(&mut mesh, face.map(|i| vertices[i]));
            }
        } else {
            // Solo caras expuestas: no quedan caras internas ni juntas en T.
            for z in 0..3 {
                for y in 0..6 {
                    for x in 0..6 {
                        if !self.occupied(x, y, z) {
                            continue;
                        }
                        let vertices =
                            CORNERS.map(|[a, b, c]| [4 * (x + a), 4 * (y + b), 4 * (z + c)]);
                        for ([dx, dy, dz], face) in FACES {
                            if !self.occupied(x + dx, y + dy, z + dz) {
                                quad(&mut mesh, face.map(|i| vertices[i]));
                            }
                        }
                    }
                }
            }
        }
        mesh
    }

    pub(super) fn stl_bytes(self) -> Vec<u8> {
        let triangles = self.triangles();
        let mut bytes = vec![0; 80];
        bytes.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
        for [a, b, c] in triangles {
            let n = cross(sub(b, a), sub(c, a));
            let len = n.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>().sqrt();
            for v in n {
                bytes.extend_from_slice(&((f64::from(v) / len) as f32).to_le_bytes());
            }
            for p in [a, b, c] {
                for v in p {
                    bytes.extend_from_slice(&(v as f32).to_le_bytes());
                }
            }
            bytes.extend_from_slice(&0u16.to_le_bytes());
        }
        bytes
    }

    pub(super) fn write_stl(self) -> io::Result<TempStl> {
        let path = std::env::temp_dir().join(format!(
            "lagucam-fixture-{:?}-{}.stl",
            self,
            uuid::Uuid::new_v4()
        ));
        let file = TempStl(path);
        fs::write(file.path(), self.stl_bytes())?;
        Ok(file)
    }
}

pub(super) struct TempStl(PathBuf);
impl TempStl {
    pub(super) fn path(&self) -> &Path {
        &self.0
    }
}
impl Drop for TempStl {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

const CORNERS: [Point; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [1, 1, 1],
    [0, 1, 1],
];
// Orden antihorario visto desde fuera; cada cara tiene una normal exterior.
const FACES: [(Point, [usize; 4]); 6] = [
    ([0, 0, -1], [0, 3, 2, 1]),
    ([0, 0, 1], [4, 5, 6, 7]),
    ([-1, 0, 0], [0, 4, 7, 3]),
    ([1, 0, 0], [1, 2, 6, 5]),
    ([0, -1, 0], [0, 1, 5, 4]),
    ([0, 1, 0], [3, 7, 6, 2]),
];
fn quad(mesh: &mut Vec<Triangle>, [a, b, c, d]: [Point; 4]) {
    mesh.extend([[a, b, c], [a, c, d]]);
}
fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dot(a: Point, b: Point) -> i64 {
    (0..3).map(|i| i64::from(a[i]) * i64::from(b[i])).sum()
}

#[test]
fn synthetic_meshes_are_closed_oriented_and_match_analytic_volume() {
    use std::collections::BTreeMap;
    for fixture in Fixture::ALL {
        let mesh = fixture.triangles();
        let mut edges = BTreeMap::<(Point, Point), (u32, i32)>::new();
        let mut volume6 = 0i64;
        let mut min = [i32::MAX; 3];
        let mut max = [i32::MIN; 3];
        for [a, b, c] in mesh {
            assert_ne!(cross(sub(b, a), sub(c, a)), [0; 3], "{fixture:?}");
            volume6 += dot(a, cross(b, c));
            for p in [a, b, c] {
                for i in 0..3 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
            }
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let (key, sign) = if p < q { ((p, q), 1) } else { ((q, p), -1) };
                let entry = edges.entry(key).or_default();
                entry.0 += 1;
                entry.1 += sign;
            }
        }
        assert!(
            edges.values().all(|&(n, s)| n == 2 && s == 0),
            "{fixture:?}"
        );
        assert_eq!(min.map(f64::from), STOCK_MIN);
        assert_eq!(
            max.map(f64::from),
            [
                STOCK_MAX[0],
                STOCK_MAX[1],
                if fixture == Fixture::Flat {
                    8.0
                } else {
                    STOCK_MAX[2]
                }
            ]
        );
        assert_eq!(volume6 as f64 / 6.0, fixture.volume(), "{fixture:?}");
    }
}

// Interseccion de rayo vertical independiente del motor CAM. Ignora caras
// verticales; sus aristas superiores pertenecen a las caras de techo.
fn mesh_height(mesh: &[Triangle], x: f64, y: f64) -> Option<f64> {
    let mut height: Option<f64> = None;
    for &[a, b, c] in mesh {
        let [ax, ay, az] = a.map(f64::from);
        let [bx, by, bz] = b.map(f64::from);
        let [cx, cy, cz] = c.map(f64::from);
        let det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
        if det <= 0.0 {
            continue;
        }
        let u = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / det;
        let v = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / det;
        if u >= -1e-12 && v >= -1e-12 && u + v <= 1.0 + 1e-12 {
            let z = az + u * (bz - az) + v * (cz - az);
            height = Some(height.map_or(z, |h| h.max(z)));
        }
    }
    height
}

#[test]
fn synthetic_meshes_match_analytic_heights_including_boundaries() {
    for fixture in Fixture::ALL {
        let mesh = fixture.triangles();
        for y in -1..=49 {
            for x in -1..=49 {
                let (x, y) = (f64::from(x) / 2.0, f64::from(y) / 2.0);
                match (mesh_height(&mesh, x, y), fixture.height_at(x, y)) {
                    (Some(a), Some(b)) => {
                        assert!((a - b).abs() < 1e-10, "{fixture:?} ({x},{y}) {a} != {b}")
                    }
                    (None, None) => {}
                    values => panic!("{fixture:?} ({x},{y}): {values:?}"),
                }
            }
        }
    }
}

#[test]
fn synthetic_binary_stl_is_reproducible_and_temporary() {
    for fixture in Fixture::ALL {
        let bytes = fixture.stl_bytes();
        assert_eq!(bytes, fixture.stl_bytes());
        let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        assert_eq!(n, fixture.triangles().len());
        assert_eq!(bytes.len(), 84 + 50 * n);
        for (record, triangle) in bytes[84..].chunks_exact(50).zip(fixture.triangles()) {
            for (i, v) in triangle.into_iter().flatten().enumerate() {
                let start = 12 + 4 * i;
                assert_eq!(
                    f32::from_le_bytes(record[start..start + 4].try_into().unwrap()),
                    v as f32
                );
            }
            assert_eq!(&record[48..50], &[0, 0]);
        }
        let file = fixture.write_stl().unwrap();
        let path = file.path().to_owned();
        assert_eq!(fs::read(&path).unwrap(), bytes);
        drop(file);
        assert!(!path.exists());
    }
}
