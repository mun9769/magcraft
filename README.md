<p align="center">
  <img src="docs/img/icon.png" width="96" alt="MagCraft icon">
</p>

<h1 align="center">MagCraft</h1>

<p align="center">
  <b>2-D finite-element design and parametric sweeps for permanent-magnet motors.</b><br>
  Download, unzip, double-click. No installer, no licence server, no Python or MATLAB.
</p>

<p align="center">
  <a href="https://github.com/mun9769/magcraft/releases/latest"><img alt="Release" src="https://img.shields.io/github/v/release/mun9769/magcraft?label=download&color=2563eb"></a>
  <a href="https://github.com/mun9769/magcraft/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/mun9769/magcraft/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="Platforms" src="https://img.shields.io/badge/platform-Windows%20%7C%20macOS%20%7C%20Linux-555">
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/badge/license-GPL--3.0-555"></a>
</p>

<p align="center">
  <b>English</b> · <a href="README.ko.md">한국어</a>
</p>

![MagCraft: flux density and flux lines of a V-shape IPM motor](docs/img/field.png)

You enter a motor as a handful of dimensions. MagCraft draws and meshes it and solves the
nonlinear magnetostatic field over a grid of d-q currents and rotor positions. You get torque
and flux maps, ripple, waveforms, MTPA, the torque-speed curve and an efficiency map with copper and iron loss.
It also gives the back-EMF, cogging torque, Ld/Lq maps, a magnet demagnetisation check and animated field plots.
Everything runs on your own computer in a single ~13 MB program.

---

## Download

| System | File | Then |
|---|---|---|
| **Windows 10 / 11** (64-bit) | [**MagCraft-windows-x64.zip**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-windows-x64.zip) | unzip, run `magcraft.exe` |
| **macOS 11+** (Apple Silicon and Intel) | [**MagCraft-macos-universal.zip**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-macos-universal.zip) | unzip, drag `MagCraft.app` to Applications |
| **Linux** (x86-64) | [**MagCraft-linux-x64.tar.gz**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-linux-x64.tar.gz) | extract, run `./magcraft` |

All releases: <https://github.com/mun9769/magcraft/releases>

### Windows

1. Download **MagCraft-windows-x64.zip** and unzip it anywhere, for example on the Desktop. No admin rights are needed.
2. Double-click **`magcraft.exe`**.
3. The first time, Windows SmartScreen may say *"Windows protected your PC"*, because the program is not code-signed.
   Click **More info → Run anyway**. This happens only once.

To uninstall, delete the folder. Settings live in `%APPDATA%\MagCraft`.

### macOS

1. Download **MagCraft-macos-universal.zip**. Safari usually unzips it for you. Otherwise double-click the zip.
2. Drag **MagCraft.app** into **Applications**.
3. The app is not notarised by Apple, so the first launch needs one extra step:
   - **Right-click** (or Control-click) MagCraft.app → **Open** → **Open**, or
   - open it once, then go to **System Settings → Privacy & Security** and click **Open Anyway**
     at the bottom, or
   - in Terminal:
     ```sh
     xattr -dr com.apple.quarantine /Applications/MagCraft.app
     ```
   After that it opens normally with a double-click.

The same build runs natively on Apple Silicon (M1 to M4) and on Intel Macs.
The command-line tool `magcraft-cli` is in the same zip.

### Linux

```sh
tar xzf MagCraft-linux-x64.tar.gz
cd MagCraft-linux-x64
./magcraft
```

It needs an X11 or Wayland desktop with OpenGL, which any normal desktop install has.

### Build from source (any platform)

With [Rust](https://rustup.rs) installed:

```sh
git clone https://github.com/mun9769/magcraft
cd magcraft
cargo run --release -p magcraft-app      # the desktop app
cargo run --release -p magcraft-cli      # the command line
```

---

## Quick start (two minutes)

1. Start MagCraft and click **Example: V-shape IPM** on the start page.
2. Press **Run sweep** (or **F5**). The 81 current points × 31 rotor positions take a few seconds.
3. Open **Results**, then look through **Maps**, **No-load**, **Waveforms**, **Torque-speed** and **Field**.
4. Change a dimension, for example the magnet width under **Rotor**, and run again. Every run is
   kept, so you can switch between them.

---

## What is inside

### Model a motor from dimensions

Stator, rotor and winding are described by named dimensions with units and tooltips. There
are two rotor types: a **V-shape interior PM** (IPM) and a **surface PM** (SPM). The
cross-section redraws as you type, and an automatic geometry check explains what is wrong,
for example *"pockets of neighbouring poles overlap"*.

![Machine page: the full cross-section, key figures and the property inspector](docs/img/machine.png)

| Rotor (IPM) | Surface PM example (10 poles, 12 slots) |
|---|---|
| ![Rotor page](docs/img/rotor.png) | ![SPM example](docs/img/spm-machine.png) |

### Windings

The winding layout comes from the poles, slots and coil pitch, for double-layer distributed
and concentrated tooth coils alike. The page shows the slot table, winding factor, series turns
and the symmetry used for the model (periodic or antiperiodic sector).

![Winding page](docs/img/winding.png)

### Materials

The built-in library holds non-oriented electrical steels, CoFe, NdFeB grades, bonded NdFeB,
ferrite, copper and air. You can add your own steels (B-H points edited as text, density and iron-loss
coefficients) and magnets (Br, μr, Hcj and their temperature coefficients). The B-H curve is plotted on a log axis.

![Materials page](docs/img/materials.png)

### Mesh

The program has its own mesher. Elements are fine in the air gap and grow away from it.
Only the smallest symmetric sector is solved, and the rotor slides against the stator along
the air-gap joint.

![Mesh page](docs/img/mesh.png)

### Parametric sweep

- a current grid in **Id / Iq** or **current / angle**
- rotor positions over one electrical period
- **iron loss** (on by default): each current point is also solved over one full electrical period
- optional **design variable**: repeat the whole sweep for several values of any dimension,
  for example the magnet width, V angle or air gap
- the number of worker threads, and **low process priority** by default, so your computer stays usable

![Sweep page: the operating points in the dq plane with the current limit](docs/img/sweep.png)

### Results

| | |
|---|---|
| **Maps**: torque, ripple, λd, λq, apparent Ld and Lq, iron loss at any speed and the magnet margin over the dq plane, with contours, the MTPA line and the current limit. Click any point. | ![Maps](docs/img/maps.png) |
| **No-load**: magnet flux linkage, back-EMF waveforms and harmonics (THD), cogging torque and the air-gap flux density. | ![No-load](docs/img/no-load.png) |
| **Waveforms**: torque against rotor position, with mean and ripple; flux linkage in abc or dq. | ![Waveforms](docs/img/waveforms.png) |
| **Torque-speed**: MTPA up to base speed, then field weakening inside the voltage ellipse. Shows power and an efficiency map with copper and iron loss. | ![Torque-speed](docs/img/torque-speed.png) |
| **Field**: \|B\| colours and flux lines over the full machine, animated over rotor position. **Magnets** colours each magnet element by its margin to the knee; red means it would demagnetise. | ![Field](docs/img/field.png) |
| **Compare**: design variants side by side: peak torque within the current limit, ripple, cogging, back-EMF and magnet margin. | ![Compare](docs/img/compare.png) |
| **Table**: every solved point with Ld and Lq. Copy as CSV with one click. | ![Table](docs/img/table.png) |

The **Machine constants** panel lists λpm, the back-EMF constant, cogging, phase resistance, Ld/Lq,
saliency, characteristic current, the knee field and the steel mass. **Copy MATLAB tables** gives
the flux-map lookup tables (Ψd, Ψq, torque, Ld, Lq, iron-loss coefficients) as a MATLAB / Octave
script for a drive or system model.

| Ld map | Magnet margin at the peak-torque point |
|---|---|
| ![Ld map](docs/img/maps-ld.png) | ![Demagnetisation check](docs/img/demag.png) |

### Drive simulation (system level, in time)

The **Drive simulation** tab of the results puts the motor on a supply with its controller and a load and
steps it through time, the way a circuit simulator co-simulates an equivalent-circuit model of a field
solution. The motor model is the run's own flux maps: flux linkages and torque as functions of the d-q currents.

- **Supply**: ideal current sources, a three-phase inverter with **hysteresis-band** current control, or a
  **PWM** inverter with PI current control in d-q
- **Rotor position feedback**: the current phasor sits at an advance angle from the rotor d axis
  (90° is the q axis; the **MTPA** button sets the angle of the highest torque)
- **Speed**: constant, or from the mechanical equation with inertia, friction and a load (constant with a
  step time, proportional to speed, proportional to speed squared)
- **PI speed controller** with a limiter, which sets the current amplitude
- **Results**: speed, torque and load, phase and d-q currents, line voltage, then over the last electrical
  period the rms current, torque ripple, power, copper loss, switching frequency and the **harmonics** with THD.
  Everything exports to CSV.

![Drive simulation: run-up under PI speed control on a PWM inverter](docs/img/simulation.png)

A switching inverter needs a time step of a few microseconds. Tune the controller on the ideal sources
first, which run in milliseconds, then switch to the inverter. The model uses the position-averaged maps,
so slot ripple and cogging are not in these waveforms (see **Waveforms** and **No-load** for those),
and the efficiency here counts copper loss only.

### Drive limits

DC-link voltage, current limit, maximum speed and phase resistance. The phase resistance is
estimated from the winding if you leave it at zero. The torque-speed envelope updates from
the last sweep, without solving again.

![Drive page](docs/img/drive.png)

### Three styles

**Clean** (light), **Ocean** (light with a dark navigation bar) and **Graphite** (dark grey).
Switch styles in the top-right corner.

| Ocean | Graphite |
|---|---|
| ![Ocean style](docs/img/ocean-maps.png) | ![Graphite style](docs/img/graphite-field.png) |

### Command line

The same solver runs without a window, which suits scripts, servers and long overnight sweeps:

```sh
magcraft-cli example ipm motor.magcraft.json      # write an example project
magcraft-cli check   motor.magcraft.json          # geometry check
magcraft-cli run     motor.magcraft.json --threads 8
magcraft-cli point   motor.magcraft.json -60 80   # one operating point
magcraft-cli drive   motor_results/20261209_101500 # torque-speed of a finished run
magcraft-cli simulate motor_results/20261209_101500 supply=pwm ref=2000 J=0.02 k=0.2 ipk=120 advance=115 stop=0.4 step=5e-6
                                                 # drive simulation in time: PWM inverter, PI speed control
```

---

## Files

- A **project** is one readable JSON file (`*.magcraft.json`) that holds the machine, materials, sweep and drive settings.
- Every **run** is a folder next to the project (`<project>_results/<YYYYMMDD_HHMMSS>/`) with
  `results.json`, `summary.csv`, `waveforms.csv`, `lut.m` and `log.txt`. The CSV files open directly in Excel,
  MATLAB, Python or any other tool. `lut.m` holds the lookup tables as a MATLAB / Octave script.

## Method

MagCraft is written from public textbook theory. It contains no vendor data, file formats or code.

- 2-D magnetostatics in the magnetic vector potential A<sub>z</sub>, first-order triangles,
  permanent magnets as equivalent magnetisation, `curl(ν curl A) = J + curl(ν B_r)`
- nonlinear steel by Newton–Raphson on the magnetic energy (exact symmetric Jacobian, line search),
  monotone PCHIP B-H interpolation
- sparse Cholesky factorisation ([faer](https://github.com/sarah-quinones/faer-rs))
- periodic or antiperiodic sector boundaries and a sliding rotor–stator joint in the air gap
- torque by Arkkio's method over the air-gap band; flux linkage from the coil-side averages of A
- the mesher builds a constrained Delaunay triangulation ([spade](https://github.com/Stoeoef/spade)) with a radial size field and smoothing
- no load: zero-current solves over one electrical period; back-EMF from the Fourier series of the flux linkage,
  cogging torque, and the radial air-gap flux density along the gap
- iron loss: Bertotti's separation `p = kh f B² + kc (f B)² + ke (f B)^1.5` (W/kg), applied to every harmonic
  of both flux-density components in every steel element, then scaled to any speed
- demagnetisation: the field along the magnetisation direction, compared with the knee at 0.9 Hcj(T)
- apparent inductances `Ld = (λd − λpm) / id` and `Lq = λq / iq`
- drive analysis: MTPA, the voltage-ellipse field-weakening envelope, and efficiency from copper and iron loss
  (magnet eddy current, AC copper and mechanical losses are not included)

It is a design and teaching tool. Check important results against measurements or other software.

## Project layout

```
crates/magcraft-core   geometry, mesher, FEM solver, sweep, results (no GUI)
crates/magcraft-cli    command-line front end
crates/magcraft-app    desktop app (egui)
examples/              example projects
packaging/             icons, macOS Info.plist
```

## License

GPL-3.0-or-later. See [LICENSE](LICENSE).
The app embeds the [Inter](https://rsms.me/inter/) typeface (SIL Open Font License, see
`assets/fonts/OFL-Inter.txt`).
