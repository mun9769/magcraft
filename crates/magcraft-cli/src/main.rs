//! magcraft-cli: run MagCraft projects without the window.
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Instant;

use magcraft_core::util::timestamp_compact;
use magcraft_core::{
    analyze_drive, build_mesh, check_geometry, example_ipm, example_spm, run_sweep, simulate, FluxModel, MachineModel, Project,
    Supply, SweepResult, Workspace, PI, VERSION,
};

fn usage() -> ExitCode {
    println!(
        "MagCraft {VERSION} - parametric sweep of permanent-magnet machines

usage:
  magcraft-cli run <project.magcraft.json> [--out DIR] [--threads N]   run the parametric sweep
  magcraft-cli mesh <project.magcraft.json>                             build the mesh, print its size
  magcraft-cli point <project.magcraft.json> <Id> <Iq> [position]       solve one point
  magcraft-cli check <project.magcraft.json>                            check the geometry
  magcraft-cli example <ipm|spm> <file.magcraft.json>                   write an example project
  magcraft-cli drive <results folder>                                   torque-speed envelope of a run
  magcraft-cli simulate <results folder> [key=value ...] [--csv FILE]   drive simulation in time on the flux maps
      supply=current|hysteresis|pwm  ipk=A  advance=deg  stop=s  step=s  vdc=V  band=A  carrier=Hz  bandwidth=Hz
      speed=rpm (constant speed)  |  from=rpm J=kgm2 damping= load=Nm k=Nms/rad k2=  loadat=s  (run-up against a load)
      ref=rpm kp= ki=  (PI speed controller; ipk is then its limit)   design=N   mtpa (advance angle of the highest torque)"
    );
    ExitCode::from(2)
}

fn num(s: &str) -> Result<f64, String> {
    s.trim().parse::<f64>().map_err(|_| format!("not a number: {s}"))
}

fn run(args: &[String]) -> Result<Option<ExitCode>, String> {
    let cmd = args[1].as_str();
    match cmd {
        "example" => {
            let Some(file) = args.get(3) else { return Ok(Some(usage())) };
            let p = if args[2] == "spm" { example_spm() } else { example_ipm() };
            p.save(&PathBuf::from(file)).map_err(|e| e.0)?;
            println!("wrote {file}");
            return Ok(None);
        }
        "drive" => {
            let r = SweepResult::load(&PathBuf::from(&args[2])).map_err(|e| e.0)?;
            for (v, var) in r.variants.iter().enumerate() {
                let d = analyze_drive(&r, v, &r.project.drive);
                println!(
                    "{}: R = {:.4} ohm, max torque {:.2} N m, base speed {:.0} rpm",
                    var.label, d.resistance, d.max_torque, d.base_speed
                );
                if !d.note.is_empty() {
                    println!("  note: {}", d.note);
                }
                for o in d.envelope.iter().step_by(10) {
                    println!(
                        "  {:7.0} rpm  {:8.2} N m  {:8.2} kW  id {:7.1}  iq {:7.1}  V {:6.1}",
                        o.speed,
                        o.torque,
                        o.power / 1000.0,
                        o.id,
                        o.iq,
                        o.voltage
                    );
                }
            }
            return Ok(None);
        }
        "simulate" => {
            let r = SweepResult::load(&PathBuf::from(&args[2])).map_err(|e| e.0)?;
            let mut s = r.project.sim.clone();
            let (mut vi, mut csv, mut mtpa) = (0usize, None, false);
            let mut i = 3;
            while i < args.len() {
                let a = args[i].as_str();
                if a == "--csv" {
                    csv = args.get(i + 1).cloned();
                    i += 2;
                    continue;
                }
                if a == "mtpa" {
                    mtpa = true;
                    i += 1;
                    continue;
                }
                let Some((k, v)) = a.split_once('=') else { return Err(format!("expected key=value, got {a}")) };
                match k {
                    "supply" => {
                        s.supply = match v {
                            "current" => Supply::CurrentSources,
                            "hysteresis" => Supply::Hysteresis,
                            "pwm" => Supply::Pwm,
                            _ => return Err(format!("supply is current, hysteresis or pwm, not {v}")),
                        }
                    }
                    "ipk" => s.current_peak = num(v)?,
                    "advance" => s.advance_deg = num(v)?,
                    "stop" => s.stop_time = num(v)?,
                    "step" => s.time_step = num(v)?,
                    "vdc" => s.dc_voltage = num(v)?,
                    "band" => s.band = num(v)?,
                    "carrier" => s.carrier_hz = num(v)?,
                    "bandwidth" => s.current_bandwidth_hz = num(v)?,
                    "speed" => {
                        s.mechanical = false;
                        s.speed_rpm = num(v)?;
                    }
                    "from" => {
                        s.mechanical = true;
                        s.speed_rpm = num(v)?;
                    }
                    "J" => {
                        s.mechanical = true;
                        s.inertia = num(v)?;
                    }
                    "damping" => s.damping = num(v)?,
                    "load" => s.load_const = num(v)?,
                    "k" => s.load_linear = num(v)?,
                    "k2" => s.load_quadratic = num(v)?,
                    "loadat" => s.load_step_time = num(v)?,
                    "ref" => {
                        s.speed_control = true;
                        s.mechanical = true;
                        s.speed_ref = num(v)?;
                    }
                    "kp" => s.kp = num(v)?,
                    "ki" => s.ki = num(v)?,
                    "design" => vi = num(v)? as usize,
                    _ => return Err(format!("unknown setting {k}")),
                }
                i += 1;
            }
            let model = FluxModel::new(&r, vi, r.project.drive.phase_resistance).map_err(|e| e.0)?;
            if mtpa {
                s.advance_deg = model.mtpa_advance(s.current_peak.abs());
            }
            let sw = Instant::now();
            let o = simulate(&model, &s, r.project.drive.dc_voltage).map_err(|e| e.0)?;
            println!(
                "{}: {} pole pairs, R {:.4} ohm, lambda_pm {:.4} Wb, Ld {:.3} mH, Lq {:.3} mH",
                r.variants[vi].label,
                model.pole_pairs,
                model.resistance,
                model.lam_pm,
                model.ld * 1e3,
                model.lq * 1e3
            );
            println!(
                "{}, {:.1} A peak at {:.1} deg from the d axis{}; {} steps of {:.3e} s in {:.2} s",
                s.supply.label(),
                s.current_peak,
                s.advance_deg,
                if s.speed_control { format!(", PI speed control to {:.0} rpm", s.speed_ref) } else { String::new() },
                o.t.len() - 1,
                s.time_step,
                sw.elapsed().as_secs_f64()
            );
            println!("   t [ms]  speed [rpm]  torque [N m]   load [N m]    ia [A]  ia ref [A]");
            for k in (0..o.t.len()).step_by((o.t.len() / 12).max(1)) {
                println!(
                    "  {:7.2}  {:11.1}  {:12.3}  {:11.3}  {:8.2}  {:10.2}",
                    o.t[k] * 1e3,
                    o.speed[k],
                    o.torque[k],
                    o.load[k],
                    o.i_abc[0][k],
                    o.i_ref[k]
                );
            }
            println!(
                "last {:.2} ms: speed {:.1} rpm, torque {:.3} N m (ripple {:.3}), phase current {:.3} A rms, tracking error {:.3} A",
                o.window * 1e3,
                o.speed_end,
                o.torque_mean,
                o.torque_ripple,
                o.current_rms,
                o.tracking_error
            );
            println!(
                "power: mechanical {:.1} W, copper loss {:.1} W, electrical {:.1} W, efficiency {:.2} % (copper loss only)",
                o.p_mech, o.p_copper, o.p_in, o.efficiency
            );
            if o.switching_hz > 0.0 {
                println!("inverter: Vdc {:.0} V, {:.0} Hz per switch on average", o.dc_voltage, o.switching_hz);
            }
            if let (Some(c), Some(v)) = (&o.current_spectrum, &o.voltage_spectrum) {
                println!(
                    "harmonics at {:.2} Hz: current {:.3} A peak, THD {:.2} %; line voltage {:.2} V peak ({:.2} V rms fundamental), THD {:.1} %",
                    c.fundamental_hz,
                    c.amplitude[1],
                    c.thd,
                    v.amplitude[1],
                    v.amplitude[1] / 2f64.sqrt(),
                    v.thd
                );
            }
            for n in &o.notes {
                println!("note: {n}");
            }
            if let Some(file) = csv {
                std::fs::write(&file, o.csv()).map_err(|e| e.to_string())?;
                println!("wrote {file}");
            }
            return Ok(None);
        }
        "run" | "mesh" | "point" | "check" => {}
        _ => return Ok(Some(usage())),
    }
    let proj = PathBuf::from(&args[2]);
    let mut p = Project::load(&proj).map_err(|e| e.0)?;
    let Some(machine) = p.machine.clone() else { return Err("the project has no machine".into()) };
    match cmd {
        "check" => {
            let problems = check_geometry(&machine);
            if problems.is_empty() {
                println!("geometry OK");
            } else {
                for s in &problems {
                    println!("- {s}");
                }
                return Ok(Some(ExitCode::from(1)));
            }
        }
        "mesh" => {
            let sw = Instant::now();
            let m = build_mesh(&machine, &p.mesh).map_err(|e| e.0)?;
            println!(
                "{} nodes, {} elements, 1/{} of the machine{}, {} slide steps ({} deg elec), {:.2} s",
                m.node_count(),
                m.element_count(),
                m.sectors,
                if m.antiperiodic { " antiperiodic" } else { "" },
                m.slide_steps,
                magcraft_core::util::fmt_gp(m.step_elec_deg(), 3),
                sw.elapsed().as_secs_f64()
            );
            println!("winding factor {:.4}, smallest angle {:.1} deg", m.winding_factor, m.min_angle);
        }
        "point" => {
            if args.len() < 5 {
                return Ok(Some(usage()));
            }
            let id = num(&args[3])?;
            let iq = num(&args[4])?;
            let phi = match args.get(5) {
                Some(s) => num(s)?,
                None => 0.0,
            };
            let mesh = Arc::new(build_mesh(&machine, &p.mesh).map_err(|e| e.0)?);
            let mut m = MachineModel::new(&machine, mesh, &p.custom_materials).map_err(|e| e.0)?;
            let mut ws = Workspace::default();
            let sw = Instant::now();
            let off = m.calibrate(&mut ws).map_err(|e| e.0)?;
            println!("d axis offset {:.3} deg elec ({:.2} s)", off * 180.0 / PI, sw.elapsed().as_secs_f64());
            let sw = Instant::now();
            let r = m.solve(&mut ws, id, iq, m.position_index(phi), true).map_err(|e| e.0)?;
            println!("Id {id:.2} A  Iq {iq:.2} A  position {:.2} deg", r.phi);
            println!(
                "torque {:.4} N m   1.5 p (ld iq - lq id) = {:.4} N m",
                r.torque,
                1.5 * m.pole_pairs() as f64 * (r.lam_d * iq - r.lam_q * id)
            );
            println!(
                "lambda d {:.5}  q {:.5}  0 {:.2e} Wb   iterations {} {}  {:.3} s",
                r.lam_d,
                r.lam_q,
                r.lam_0,
                r.iterations,
                if r.converged { "" } else { "(not converged)" },
                sw.elapsed().as_secs_f64()
            );
            println!("phase resistance estimate {:.4} ohm", m.phase_resistance());
        }
        "run" => {
            let mut out: Option<PathBuf> = None;
            let mut i = 3;
            while i + 1 < args.len() {
                match args[i].as_str() {
                    "--out" => {
                        out = Some(PathBuf::from(&args[i + 1]));
                        i += 1;
                    }
                    "--threads" => {
                        p.sweep.threads = num(&args[i + 1])? as i32;
                        i += 1;
                    }
                    _ => {}
                }
                i += 1;
            }
            let out = out.unwrap_or_else(|| {
                let name = proj.file_name().and_then(|s| s.to_str()).unwrap_or("project");
                let stem = name.trim_end_matches(".json").trim_end_matches(".magcraft");
                proj.parent().unwrap_or(std::path::Path::new(".")).join(format!("{stem}_results")).join(timestamp_compact())
            });
            let r = run_sweep(&p, &out, |s| println!("{s}")).map_err(|e| e.0)?;
            for v in &r.variants {
                println!("{}", v.label);
                for pt in v.points.iter().filter(|p| p.done) {
                    println!(
                        "  Id {:8.2}  Iq {:8.2}   T {:9.3} N m  ripple {:7.3}   ld {:8.5}  lq {:8.5}",
                        pt.id, pt.iq, pt.t_mean, pt.t_ripple, pt.ld_mean, pt.lq_mean
                    );
                }
                if let Some(nl) = &v.noload {
                    let e = nl.emf(r.pole_pairs(), 1000.0);
                    println!(
                        "  no load: lambda_pm {:.4} Wb, EMF {:.1} V line rms at 1000 rpm, THD {:.1} %, cogging {:.3} N m pk-pk, gap B1 {:.3} T",
                        nl.lam_pm, e.line_rms, e.thd, e.cogging_pp, e.gap_b1
                    );
                }
                let worst = v.points.iter().filter(|p| p.done && p.margin.is_finite()).min_by(|a, b| a.margin.total_cmp(&b.margin));
                if let Some(p) = worst {
                    println!(
                        "  magnets: lowest margin to the knee {:.0} kA/m at Id {:.1} A, Iq {:.1} A{}",
                        p.margin / 1e3,
                        p.id,
                        p.iq,
                        if p.margin < 0.0 { format!(" ({:.1} % of the magnet area past the knee)", p.demag_pct) } else { String::new() }
                    );
                }
            }
            println!("results in {}", out.display());
        }
        _ => unreachable!(),
    }
    Ok(None)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 3 {
        return usage();
    }
    match run(&args) {
        Ok(Some(code)) => code,
        Ok(None) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::from(1)
        }
    }
}
