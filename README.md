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
3. Open **Results**, then look through **Maps**, **No-load**, **Waveforms**, **Torque-speed**, **Drive simulation** and **Field**.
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
| **Drive simulation**: the motor on a supply with its controller and a load, in time: run-up, inverter ripple, speed control, harmonics. [Step by step below](#drive-simulation-system-level-in-time). | ![Drive simulation](docs/img/simulation.png) |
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
steps it through time. It answers the questions a static map cannot: how fast does it start, does the
current controller hold the current, how much ripple does the inverter add, does the speed loop overshoot.
The motor model is the run's own flux maps (flux linkages and torque as functions of the d-q currents),
the way a circuit simulator co-simulates an equivalent-circuit model of a field solution. No extra setup:
if a sweep has finished, the tab works.

#### First run: start against a load (one minute)

1. Run a sweep (or open the **V-shape IPM** example and press **Run sweep**), then open
   **Results &rarr; Drive simulation**. A first simulation runs by itself with the saved settings.
2. On the left, under **Drive and load**, set:

   | Setting | Value | What it means |
   |---|---|---|
   | Supply | *Ideal current sources* | the phase currents follow their references exactly; the fastest way to look at the mechanics |
   | Current | 100 A pk | peak phase current |
   | Advance angle | 115&deg; | angle of the current ahead of the rotor d axis. 90&deg; is the q axis. Press **MTPA** and MagCraft sets the angle that gives the most torque at this current |
   | Speed | *From the load* | the speed follows from torque, load and inertia. *Constant* fixes it instead |
   | Inertia | 0.02 kg&middot;m&sup2; | rotor plus load |
   | Load: per speed | 0.3 N&middot;m&middot;s | load torque = constant + this &times; speed (rad/s) + the next &times; speed&sup2; |
   | Stop time / Time step | 400 ms / 100 &micro;s | the line below shows the number of steps |

3. Press **Run simulation**. It takes a few milliseconds.

![Run-up on ideal current sources: speed, torque against load, phase currents, harmonics](docs/img/sim-run-up.png)

How to read the page:

- **Tiles**: speed at the end, torque, rms phase current and efficiency over the last electrical period.
  The tags under them give the torque ripple, output power, copper loss and line voltage.
- **Speed** and **Torque**: the motor torque (orange) is constant here because the current is; the load
  (blue) grows with the speed until the two meet. That crossing is the steady speed.
- **Waveforms**: opens on the last three electrical periods. Drag to pan, scroll to zoom, double-click to
  reset. Switch between **Phase currents** (with the reference of phase a), **d / q** and **Line voltage**.
- **Harmonics**: the spectrum of the phase current or the line voltage over the last period, in percent of
  the fundamental, with the THD.
- **Export CSV** writes every curve and the spectrum into the run's folder.

#### An inverter with hysteresis-band current control

Change **Supply** to *Inverter, hysteresis band*, set **Band width** 5 A, **Speed** *Constant* 1500 rpm,
and use a short step: stop 40 ms, step 2 &micro;s. Each inverter leg now switches between +Vdc/2 and
-Vdc/2 whenever its phase current leaves the band around the reference.

![Hysteresis-band inverter: currents inside the band](docs/img/sim-hysteresis.png)

The currents zigzag around their references, and the torque carries the same ripple (4.7 N&middot;m here).
Switch both lower cards to **Line voltage** to see what the inverter puts on the motor: pulses of
&plusmn;Vdc, a fundamental of 155 V rms, and a switching frequency of 9.3 kHz that the band sets by itself.

![Line voltage of the hysteresis inverter and its spectrum](docs/img/sim-hysteresis-voltage.png)

A narrower band gives less ripple and more switching; a wider one the opposite. Try 2 A and 10 A.
**DC link voltage** 0 means "the voltage of the Drive limits page".

#### PWM inverter with a speed controller

Set **Supply** to *Inverter, PWM + PI current*, **Speed** *From the load*, tick **PI controller sets the
current** and enter a **Speed reference** of 2000 rpm. The **Current limit** (120 A) is now the most the
controller may ask for. Add a **Load: constant** of 15 N&middot;m with **Constant load from** 0.3 s to
see a load step. Stop 500 ms, step 5 &micro;s.

![PWM inverter under PI speed control: run-up, overshoot and a load step](docs/img/simulation.png)

The motor accelerates at the current limit, overshoots the reference a little, settles, and at 0.3 s the
extra load pulls the speed down until the controller raises the torque. The **d / q** view shows the
controller's current command (dashed) and the d and q currents that follow it:

![d-q currents and the current command](docs/img/sim-speed-control-dq.png)

Tuning: a larger **Kp** reacts faster, a larger **Ki** removes the remaining error sooner but overshoots
more. **Current loop bandwidth** sets the PI current controllers (Kp = bandwidth &times; L,
Ki = bandwidth &times; R); keep it a few times below the carrier frequency.

#### Good to know

- **Time step.** Ideal current sources are fine with 100 &micro;s. A switching inverter needs a step well
  below its switching period: 2 to 5 &micro;s. With a longer step the PWM inverter is averaged (no ripple)
  and a note says so; the hysteresis inverter warns when the current can leave the band within one step.
  Tune on the ideal sources first, then switch to the inverter.
- **Harmonics** need at least one electrical period at the final speed, otherwise the card says so.
- **What is in the model.** The maps are averaged over the rotor position, so slot ripple and cogging are
  not in these waveforms (see **Waveforms** and **No-load** for those). The efficiency counts copper loss only.
- Currents beyond the swept range are continued with constant inductances, and a note tells you. Sweep a
  wider current range for a saturated answer.
- The settings are saved in the project file, and the same run is available without the window:
  `magcraft-cli simulate <results folder> supply=pwm ref=2000 ...` (see **Command line**).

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
