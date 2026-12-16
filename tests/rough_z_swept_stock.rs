#[path = "../src/strategies/rough_z/swept_stock.rs"]
mod swept_stock;
use std::{
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    sync::atomic::AtomicBool,
    time::Instant,
};
use swept_stock::{Coverage, Sweep, SweptStock};
fn sweep(a: [f64; 2], b: [f64; 2], r: f64, z: f64) -> Sweep {
    Sweep {
        a,
        b,
        radius: r,
        low: z,
        high: z,
        step: 1.0,
        guard: 1e-6,
    }
}
fn stock() -> SweptStock {
    SweptStock::new([-10., -10.], [10., 10.], 2., 100).unwrap()
}
#[test]
fn rough_z_swept_stock_identical_boundary() {
    let c = AtomicBool::new(false);
    let mut h = stock();
    let a = sweep([-3., 0.], [3., 0.], 1., 1.);
    assert_eq!(h.apply(a, &c).unwrap(), Coverage::Initial);
    let q = sweep(a.b, a.a, 1., 0.);
    assert_eq!(h.apply(q, &c).unwrap(), Coverage::Identical);
    assert_eq!(h.count(), 2);
}
#[test]
fn rough_z_swept_stock_pending_strip_is_atomic() {
    let c = AtomicBool::new(false);
    let mut h = stock();
    h.apply(sweep([-3., 0.], [3., 0.], 1., 1.), &c).unwrap();
    let before = h.count();
    assert_eq!(
        h.apply(sweep([-3., 3.], [3., 3.], 1., 0.), &c).unwrap(),
        Coverage::Uncovered
    );
    assert_eq!(h.count(), before);
}
#[test]
fn rough_z_swept_stock_union_and_transfer() {
    let c = AtomicBool::new(false);
    let mut h = stock();
    let q = sweep([-1., 0.], [1., 0.], 0.6, 0.);
    h.apply(sweep([-3., -0.6], [3., -0.6], 1., 1.), &c).unwrap();
    assert!(!h.audit(q, 1., &c).unwrap().covered());
    h.apply(sweep([-3., 0.6], [3., 0.6], 1., 1.), &c).unwrap();
    assert_eq!(h.audit(q, 1., &c).unwrap(), Coverage::Union);
    assert!(!h.audit(q, 0., &c).unwrap().covered());
    assert_eq!(h.apply(q, &c).unwrap(), Coverage::Union);
    assert!(h.audit(q, 0., &c).unwrap().covered());
}
#[test]
fn rough_z_swept_stock_inclined_upper_bound() {
    let c = AtomicBool::new(false);
    let mut h = stock();
    let mut ramp = sweep([-3., 0.], [3., 0.], 1., 1.);
    ramp.high = 1.5;
    h.apply(ramp, &c).unwrap();
    let q = sweep(ramp.a, ramp.b, 1., 0.);
    assert!(!h.audit(q, 1., &c).unwrap().covered());
    assert_eq!(h.audit(q, 1.5, &c).unwrap(), Coverage::Identical);
}
#[test]
fn rough_z_swept_stock_invalid_cancel_and_limit() {
    let c = AtomicBool::new(false);
    let mut h = SweptStock::new([-10., -10.], [10., 10.], 2., 1).unwrap();
    let a = sweep([-3., 0.], [3., 0.], 1., 1.);
    let mut bad = a;
    bad.radius = f64::NAN;
    assert!(h.apply(bad, &c).is_err());
    assert!(h.apply(a, &AtomicBool::new(true)).is_err());
    assert_eq!(h.count(), 0);
    h.apply(a, &c).unwrap();
    assert!(h.apply(a, &c).is_err());
    assert_eq!(h.count(), 1);
}
#[test]
fn rough_z_swept_stock_outside_and_threshold() {
    let c = AtomicBool::new(false);
    let h = stock();
    assert_eq!(
        h.audit(sweep([20., 20.], [30., 20.], 1., 0.), 1., &c)
            .unwrap(),
        Coverage::Union
    );
    assert_eq!(
        h.audit(sweep([0., 0.], [0., 0.], 1., 0.), 1., &c).unwrap(),
        Coverage::Uncovered
    );
    assert_eq!(
        h.audit(sweep([0., 0.], [0., 0.], 1., 0.), 2., &c).unwrap(),
        Coverage::Initial
    );
}
fn desktop() -> PathBuf {
    PathBuf::from(
        std::env::var_os("USERPROFILE")
            .or_else(|| std::env::var_os("HOME"))
            .expect("USERPROFILE/HOME"),
    )
    .join("Desktop")
}
fn parse_sweep(fields: &[&str]) -> Result<Sweep, String> {
    if fields.len() < 10 {
        return Err("fila de barrido incompleta".into());
    }
    let v: Vec<f64> = fields[1..10]
        .iter()
        .map(|x| x.parse::<f64>().map_err(|e| e.to_string()))
        .collect::<Result<_, _>>()?;
    Ok(Sweep {
        a: [v[0], v[1]],
        b: [v[2], v[3]],
        radius: v[4],
        low: v[5],
        high: v[6],
        step: v[7],
        guard: v[8],
    })
}
// CSV from LAB AXIAL 03 for terrain_demo, original stock [-100,100]^2.
// This replay is opt-in. The report is written even when the input is missing.
fn replay(report: &mut std::fs::File) -> Result<(), String> {
    let input = desktop().join("axial_capture.csv");
    writeln!(
        report,
        "version={} input={} stock_xy=[-100,-100,100,100]",
        env!("CARGO_PKG_VERSION"),
        input.display()
    )
    .map_err(|e| e.to_string())?;
    let file = std::fs::File::open(&input).map_err(|e| format!("{}: {e}", input.display()))?;
    let mut lines = BufReader::new(file).lines();
    let meta = lines
        .next()
        .ok_or("CSV vacio")?
        .map_err(|e| e.to_string())?;
    let m: Vec<_> = meta.trim_start_matches('\u{feff}').split(',').collect();
    if m.len() != 4 || m[..3] != ["META", "1", "true"] {
        return Err("Captura no corresponde a bruto original META v1".into());
    }
    let top = m[3].parse::<f64>().map_err(|e| e.to_string())?;
    if top != 57.0 {
        return Err(format!("Captura distinta de terrain_demo: stock_top={top}"));
    }
    let mut records = Vec::new();
    let mut cells = 0;
    let mut block = None;
    for (i, line) in lines.enumerate() {
        let line = line.map_err(|e| e.to_string())?;
        let f: Vec<_> = line.split(',').collect();
        if block.is_some() {
            return Err("Filas posteriores al bloqueo".into());
        }
        match f.first().copied() {
            Some("OK") if f.len() == 10 && cells == 0 => records.push(parse_sweep(&f)?),
            Some("CELL") if f.len() == 8 => cells += 1,
            Some("BLOCK") if f.len() == 11 => {
                if f[10].parse::<usize>().map_err(|e| e.to_string())? != cells {
                    return Err("Captura incompleta".into());
                }
                block = Some(parse_sweep(&f)?);
            }
            _ => return Err(format!("Fila inesperada {}", i + 2)),
        }
        if records.len() > 100_000 {
            return Err("Captura demasiado grande".into());
        }
    }
    let block = block.ok_or("Falta BLOCK")?;
    if records.len() != 12_203
        || cells != 82
        || block.low != 17.
        || block.high != 17.
        || block.step != 7.
    {
        return Err(format!(
            "Captura no corresponde al caso de referencia: barridos={} celdas={cells} z={}",
            records.len(),
            block.low
        ));
    }
    let c = AtomicBool::new(false);
    let mut h = SweptStock::new([-100., -100.], [100., 100.], top, 100_000)?;
    let started = Instant::now();
    let mut counts = [0usize; 5];
    let mut failures = 0usize;
    for (i, s) in records
        .iter()
        .copied()
        .chain(std::iter::once(block))
        .enumerate()
    {
        let t = Instant::now();
        match h.apply(s, &c) {
            Ok(v) => {
                let ix = match v {
                    Coverage::Initial => 0,
                    Coverage::Identical => 1,
                    Coverage::Union => 2,
                    Coverage::Uncovered => 3,
                    Coverage::Indeterminate => 4,
                };
                counts[ix] += 1;
                if !v.covered() {
                    failures += 1;
                    writeln!(
                        report,
                        "FIRST_NOT_CERTIFIED i={} z={} result={v:?} a={:?} b={:?} elapsed_ms={:.3}",
                        i + 1,
                        s.low,
                        s.a,
                        s.b,
                        t.elapsed().as_secs_f64() * 1000.
                    )
                    .map_err(|e| e.to_string())?;
                    break;
                }
                if i == records.len() {
                    writeln!(
                        report,
                        "FORMER_BLOCK result={v:?} z={} limit={} a={:?} b={:?}",
                        s.low,
                        s.low + s.step,
                        s.a,
                        s.b
                    )
                    .map_err(|e| e.to_string())?;
                }
            }
            Err(e) => {
                failures += 1;
                writeln!(
                    report,
                    "FIRST_ERROR i={} z={} error={e} a={:?} b={:?}",
                    i + 1,
                    s.low,
                    s.a,
                    s.b
                )
                .map_err(|e| e.to_string())?;
                break;
            }
        }
    }
    writeln!(report,"initial={} identical={} union={} uncovered={} indeterminate={} failures={} retained={} allocated_bytes={} elapsed_ms={:.3}",counts[0],counts[1],counts[2],counts[3],counts[4],failures,h.count(),h.allocated_bytes(),started.elapsed().as_secs_f64()*1000.).map_err(|e|e.to_string())?;
    if failures != 0 {
        return Err(
            "Reproduccion estricta incompleta: conservar bloqueo y revisar geometria".into(),
        );
    }
    Ok(())
}
#[test]
#[ignore = "requiere axial_capture.csv en el escritorio; ensayo de desarrollo"]
fn rough_z_swept_stock_replay_capture() {
    let path = desktop().join("LaguCAM_0.1.300_axial_test.txt");
    let mut report = std::fs::File::create(&path).expect("crear informe en escritorio");
    let result = replay(&mut report);
    writeln!(report, "RESULT {result:?}").unwrap();
    report.sync_all().unwrap();
    println!("Informe: {}", path.display());
    assert!(result.is_ok(), "{result:?}");
}

#[test]
fn rough_z_swept_stock_axis_subset_and_rollback() {
    let c = AtomicBool::new(false);
    let mut h = stock();
    h.apply(sweep([-3., 0.], [3., 0.], 1., 1.), &c).unwrap();
    let n = h.count();
    assert!(
        h.apply(sweep([-2., 0.], [2., 0.], 1., 0.), &c)
            .unwrap()
            .covered()
    );
    h.truncate(n);
    assert_eq!(h.count(), n);
    assert!(
        !h.audit(sweep([-2., 0.], [2., 0.], 1., 0.), 0., &c)
            .unwrap()
            .covered()
    );
}
