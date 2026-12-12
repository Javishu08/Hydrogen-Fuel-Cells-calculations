# Hydrogen PEMFC Aircraft Sizing & Mission Simulation (C11)

Conceptual sizing and 1D time-stepped mission performance model for a hydrogen Proton Exchange Membrane Fuel Cell (PEMFC) electric propeller aircraft, implemented in a single standalone **C11** source file ([`pemfc_sim.c`](pemfc_sim.c)) with zero external runtime dependencies beyond the standard math library (`-lm`).

The original Python scripts are archived unmodified in [`legacy/`](legacy/) as the numerical baseline.

---

## Project Layout & Architecture

```text
.
├── README.md        # Engineering documentation
├── pemfc_sim.c      # Standalone C11 source (config, aero, mission, PEMFC sizing, self-tests, CLI)
├── pemfc_sim        # Compiled Linux x86-64 executable
├── pemfc_sim.exe    # Compiled Windows x86-64 PE32+ executable (static, no external MinGW DLLs)
└── legacy/          # Original Python scripts (config.py, aero.py, hydrogen.py, fuel_cell.py, main.py)
```

Unlike the legacy Python scripts (which executed at import time via module globals), [`pemfc_sim.c`](pemfc_sim.c) isolates every calculation stage into pure functions driven by `const AircraftConfig *` and value-returned structs:

```mermaid
flowchart LR
    C["config_default() -> AircraftConfig"] --> A["aero_compute() -> AeroResults"]
    C --> H["hydrogen_simulate() -> HydrogenResults"]
    A --> F["fuel_cell_size() -> FuelCellResults"]
    H --> F
    F --> M["main() CLI Report"]
```

---

## Governing Equations & Physical Model

### 1. Drivetrain Efficiency Chain

Both `aero_compute()` and `hydrogen_simulate()` use `config_drivetrain_eff()` to convert useful propulsive power $P_{\text{useful}}\ [\text{W}]$ into electric bus power $P_{\text{electric}}\ [\text{kW}]$:

$$\eta_{\text{drive}} = \eta_{\text{prop}} \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}} = 0.85 \times 0.95 \times 0.98 = 0.79135$$

$$P_{\text{electric}}\ [\text{kW}] = \frac{P_{\text{useful}}\ [\text{W}]}{1000 \cdot \eta_{\text{prop}} \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}}}$$

### 2. Steady Cruise & Takeoff Sizing (`aero_compute`)

**Steady Level Cruise ($L = W = m_0 g$):**

$$W = m_0 g, \qquad D = \frac{W}{L/D}, \qquad P_{\text{useful}} = D \cdot v_{\text{cruise}}$$

$$P_{\text{shaft}} = \frac{P_{\text{useful}}}{\eta_{\text{prop}}}, \qquad P_{\text{electric}} = \frac{P_{\text{shaft}}}{1000 \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}}}$$

**Takeoff Acceleration (`takeoff_runway_m = 800.0 m`):**

$$v_{\text{stall}} = \sqrt{\frac{2 W}{\rho \cdot S \cdot C_{L,\max}}}, \qquad v_{\text{TO}} = 1.2 \, v_{\text{stall}}, \qquad a_{\text{TO}} = \frac{v_{\text{TO}}^2}{2 \cdot \text{takeoff\_runway\_m}}$$

Evaluated pointwise at liftoff velocity $v_{\text{TO}}$ assuming constant ground-roll acceleration $a_{\text{TO}}$:

$$F_{\text{net,TO}} = \text{MTOW} \cdot a_{\text{TO}}, \qquad D_{\text{TO}} = \frac{1}{2} \rho v_{\text{TO}}^2 S C_{D,\text{TO}}, \qquad F_{\text{TO}} = F_{\text{net,TO}} + D_{\text{TO}}$$

$$P_{\text{TO}} = F_{\text{TO}} \cdot v_{\text{TO}}, \qquad P_{\text{electric,TO}} = \frac{P_{\text{TO}}}{1000 \cdot \eta_{\text{drive}}}$$

### 3. Time-Stepped Mission Integration (`hydrogen_simulate`)

The $500\ \text{km}$ mission is divided into three sequential phases (`PHASE_ASCENT`, `PHASE_CRUISE`, `PHASE_DESCENT`) using horizontal range fractions $f_{\text{phase}} \in \{0.1, 0.8, 0.1\}$:

$$d_{\text{phase}} = 1000 \cdot \text{range\_km} \cdot f_{\text{phase}}, \qquad t_{\text{phase}} = \frac{d_{\text{phase}}}{v_{\text{cruise}}}$$

Each phase is integrated with explicit forward-Euler steps of size $\Delta t \le \text{dt\_s}$ (`1.0 s` default), updating aircraft mass $m(t)$ after every step:

$$D(t) = \frac{m(t) \cdot g}{L/D}, \qquad P_{\text{useful}}(t) = \max\!\left(0,\; D(t) \cdot v_{\text{cruise}} + m(t) \cdot g \cdot v_z\right)$$

$$P_{\text{electric}}(t) = \frac{P_{\text{useful}}(t)}{1000 \cdot \eta_{\text{drive}}}, \qquad \dot{m}_{\text{H}_2}(t)\ [\text{kg/h}] = \frac{P_{\text{electric}}(t)}{\eta_{\text{FC}} \cdot \text{PCI}_{\text{H}_2}}$$

$$\Delta m_{\text{H}_2} = \dot{m}_{\text{H}_2}(t) \cdot \frac{\Delta t}{3600}, \qquad m(t + \Delta t) = m(t) - \Delta m_{\text{H}_2}$$

Summary outputs:

$$t_{\text{flight}}\ [\text{h}] = \frac{1000 \cdot \text{range\_km}}{3600 \cdot v_{\text{cruise}}}, \qquad \dot{m}_{\text{H}_2,\text{avg}} = \frac{m_{\text{H}_2}}{t_{\text{flight}}}, \qquad \Delta h_{\text{climb}} = v_{z,\text{climb}} \cdot t_{\text{climb}}$$

### 4. PEMFC Stack Sizing (`fuel_cell_size`)

$$P_{\text{required}} = \max\!\left(P_{\text{electric,TO}},\; P_{\text{max,mission}}\right)$$

$$P_{\text{fuel\_cell}} = P_{\text{required}} \cdot \text{power\_margin}, \qquad m_{\text{fuel\_cell}} = \frac{P_{\text{fuel\_cell}}}{\text{fuel\_cell\_power\_density}}$$

---

## Configuration Reference (`AircraftConfig`)

Default values in `config_default()` inside [`pemfc_sim.c`](pemfc_sim.c) match [`legacy/config.py`](legacy/config.py) (with `takeoff_runway_m` promoted from [`legacy/aero.py`](legacy/aero.py)):

| `AircraftConfig` Field | Legacy Symbol | Default | Unit | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `mtow_kg` | `MTOW` | `8600.0` | $\text{kg}$ | Maximum takeoff mass; synced from `Initial mass` (`-i`, `--mtow`, `--mass`) |
| `m0_kg` | `m0` | `8600.0` | $\text{kg}$ | Initial mission mass; interactive (`-i`), `--mtow`/`--mass`, or independent `--m0` |
| `payload_kg` | `PL` | `2000.0` | $\text{kg}$ | Payload mass (**reserved; not used in MTOW closure**) |
| `wing_area_m2` | `S` | `37.0` | $\text{m}^2$ | Wing reference area |
| `lift_to_drag` | `lift_to_drag` | `13.5` | — | Constant aerodynamic $L/D$ ratio; interactive (`-i`) or `--ld` |
| `cl_max` | `cl_max` | `2.0` | — | Maximum lift coefficient $C_{L,\max}$; interactive (`-i`) or `--cl-max` |
| `cd_to` | `cd_to` | `0.05` | — | Takeoff drag coefficient $C_{D,\text{TO}}$; interactive (`-i`) or `--cd-to` |
| `takeoff_runway_m` | *(hardcoded `800`)* | `800.0` | $\text{m}$ | Ground-roll runway length |
| `range_km` | `range_km` | `500.0` | $\text{km}$ | Total mission range; interactive (`-i`) or `--range-km` |
| `v_cruise_ms` | `v_cruise` | `100.0` | $\text{m/s}$ | Cruise / horizontal speed ($360\ \text{km/h}$); interactive (`-i`) or `--v-cruise` |
| `rho_kg_m3` | `rho` | `1.225` | $\text{kg/m}^3$ | Sea-level ISA air density; interactive (`-i`) or `--rho` |
| `climb_fraction` | `climb_fraction` | `0.1` | — | Ascent range fraction ($50\ \text{km}$) |
| `cruise_fraction` | `cruise_fraction` | `0.8` | — | Cruise range fraction ($400\ \text{km}$) |
| `descent_fraction` | `descent_fraction` | `0.1` | — | Descent range fraction ($50\ \text{km}$) |
| `climb_rate_ms` | `climb_rate` | `5.0` | $\text{m/s}$ | Vertical speed during `Ascent` |
| `descent_rate_ms` | `descent_rate` | `5.0` | $\text{m/s}$ | Vertical speed parameter for `Descent` |
| `propeller_eff` | `propeller_eff` | `0.85` | — | Propeller efficiency $\eta_{\text{prop}}$ `(0, 1]`; interactive (`-i`) or `--prop-eff` |
| `motor_eff` | `motor_eff` | `0.95` | — | Motor efficiency $\eta_{\text{motor}}$ `(0, 1]`; interactive (`-i`) or `--motor-eff` |
| `electronics_eff` | `electronics_eff` | `0.98` | — | Inverter / electronics efficiency $\eta_{\text{elec}}$ `(0, 1]`; interactive (`-i`) or `--elec-eff` |
| `fuel_cell_eff` | `fuel_cell_eff` | `0.5` | — | Constant PEMFC stack efficiency $\eta_{\text{FC}}$ `(0, 1]`; interactive (`-i`) or `--fc-eff` |
| `power_margin` | `power_margin` | `1.15` | — | 15% power margin multiplier |
| `fuel_cell_power_density_kw_kg` | `fuel_cell_power_density` | `0.7` | $\text{kW/kg}$ | Specific power ($700\ \text{W/kg}$) |
| `g_ms2` | `g` | `9.81` | $\text{m/s}^2$ | Standard gravity |
| `pci_h2_kwh_kg` | `PCI_h2` | `33.3` | $\text{kWh/kg}$ | Hydrogen lower heating value (LHV) |
| `dt_s` | `dt` | `1.0` | $\text{s}$ | Euler time step; overridable via `--dt` |
| `fix_descent_sign` | *(none)* | `false` | `bool` | `false` preserves legacy `+descent_rate`; `--fix-descent` negates it |

---

## Compiling, Running & Testing

### Compile from Source

**Linux (`gcc` or `clang`):**

```bash
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -O2 pemfc_sim.c -lm -o pemfc_sim
```

*(Also compiles cleanly with `clang` and `-fsanitize=address,undefined`.)*

**Windows 64-bit `.exe` (MinGW-w64 cross-compile from Linux, statically linked & stripped):**

```bash
x86_64-w64-mingw32-gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -O2 -s -static pemfc_sim.c -lm -o pemfc_sim.exe
```

*(Links only standard Windows system DLLs `KERNEL32.dll` and `msvcrt.dll`.)*

### Run Simulation, Interactive Input & Self-Tests

```bash
# Interactive mode (default when run with no args or double-clicked on Windows)
./pemfc_sim

# Non-interactive baseline run (matches legacy/main.py; use pemfc_sim.exe on Windows)
./pemfc_sim --defaults

# Override parameters directly via CLI flags (add -i to also prompt interactively)
./pemfc_sim --range-km 600 --v-cruise 105 --rho 1.112 --mass 9000 --ld 14.0 --fc-eff 0.55

# Run with corrected negative descent vertical speed
./pemfc_sim --fix-descent

# Run built-in unit tests and legacy numerical parity checks
./pemfc_sim --test
```

#### Interactive Mode (Default on No Args & Windows Double-Click)

Running `./pemfc_sim` or `pemfc_sim.exe` with no CLI arguments (including double-clicking `pemfc_sim.exe` in Windows Explorer or launching it from `cmd.exe` / PowerShell) prompts sequentially for the 11 user-configurable parameters (flight, aerodynamics, mass, and all 4 efficiencies separately). When double-clicked in its own Windows console window, `pemfc_sim.exe` also waits for `Press Enter to exit...` after printing results so the window stays open; when run from an existing `cmd.exe` or PowerShell terminal, it exits cleanly back to the shell prompt. Pass `--defaults` (or `--batch`) to skip prompts, or press `Enter` on any prompt to keep the shown default; out-of-range values (such as efficiencies outside `(0, 1]`) are rejected and re-prompted safely:

```text
=== Aircraft & Mission Input Configuration (press Enter to keep default) ===
  Range [km] (default 500): 600
  Cruise speed [m/s] (default 100):
  Air density [kg/m^3] (default 1.225):
  Initial mass [kg] (default 8600): 9000
  CL max [-] (default 2):
  CD Takeoff [-] (default 0.05):
  L/D (lift/drag) [-] (default 13.5): 14.0
  Propeller efficiency [0-1] (default 0.85): 0.88
  Motor efficiency [0-1] (default 0.95):
  Electronics efficiency [0-1] (default 0.98):
  Fuel cell efficiency [0-1] (default 0.5): 0.55
```

#### CLI Reference (`--help`)

```text
Usage: ./pemfc_sim [OPTIONS]
Mode Options:
  (no args)           Prompt interactively for flight, aero & efficiency inputs
  -i, --interactive   Force interactive prompts even when combined with flags
  --defaults, --batch Run non-interactively using default configuration
  --fix-descent       Negate descent vertical speed during Descent phase
  --test              Run built-in unit & parity self-tests
  -h, --help          Show this help message

Configuration Overrides:
  --range-km <val>        Range [km]
  --v-cruise <val>        Cruise speed [m/s]
  --rho <val>             Air density [kg/m^3]
  --mtow, --mass <val>    Initial mass [kg]
  --cl-max <val>          CL max [-]
  --cd-to <val>           CD Takeoff [-]
  --ld <val>              L/D (lift/drag) [-]
  --prop-eff <val>        Propeller efficiency [0-1]
  --motor-eff <val>       Motor efficiency [0-1]
  --elec-eff <val>        Electronics efficiency [0-1]
  --fc-eff <val>          Fuel cell efficiency [0-1]
  --m0 <val>              Initial mass override (keeps MTOW unchanged) [kg]
  --dt <val>              Euler integration time step [s]
```

---

## Baseline Output & Comparison

Running `./pemfc_sim --defaults` (or pressing `Enter` on all prompts) reproduces [`legacy/main.py`](legacy/main.py):

```text

========== MISSION ==========
Distance: 500.0 km
Cruise speed: 100.0 m/s
Take Off speed: 51.772134286529656 m/s
Flight elapsed time: 1.389 h

========== HYDROGEN ==========
Ascent: 11.027 kg
Cruise: 52.471 kg
Descent: 10.946 kg
Total consumption: 74.444 kg
Initial consumption rate: 79.445 kg/h
Average Consumption rate: 53.599 kg/h

========== MASS ==========
Initial mass: 8600.0 kg
Final mass: 8525.556 kg
Altitude gained: 2500.0 m

========== POWER ==========
Cruise electric power: 789.71 kW
Take off electric power: 1141.24 kW
Mission max power: 1322.76 kW
Max power phase: Ascent

========== PEMFC ==========
Nominal power: 1521.17 kW
Estimated mass: 2173.10 kg
```

### Effect of `--fix-descent`

| Metric | Legacy Parity (`./pemfc_sim --defaults`) | Corrected Descent (`./pemfc_sim --fix-descent`) |
| :--- | :--- | :--- |
| `Ascent` $\text{H}_2$ | `11.027 kg` | `11.027 kg` |
| `Cruise` $\text{H}_2$ | `52.471 kg` | `52.471 kg` |
| `Descent` $\text{H}_2$ | `10.946 kg` | `2.125 kg` |
| Total $\text{H}_2$ consumed | `74.444 kg` | `65.623 kg` |
| Average burn rate | `53.599 kg/h` | `47.249 kg/h` |
| Final mass | `8525.556 kg` | `8534.377 kg` |
| PEMFC nominal power / mass | `1521.17 kW` / `2173.10 kg` | `1521.17 kW` / `2173.10 kg` |

---

## Engineering Analysis: Assumptions & Scope Boundaries

1. **Legacy Descent Sign Behavior (`--fix-descent`)**:
   [`legacy/config.py`](legacy/config.py) defines `descent_rate = 5.0` and [`legacy/hydrogen.py`](legacy/hydrogen.py) passes it positively as `vertical_speed`, modeling `Descent` as a second climb (`+m*g*5.0`, `~1039 kW` useful power at descent entry). By default, `config_default()` keeps `fix_descent_sign = false` for exact 1:1 regression parity with [`legacy/main.py`](legacy/main.py); passing `--fix-descent` negates `descent_rate_ms` during `PHASE_DESCENT` (`~202 kW` useful power at descent entry).
2. **Aerodynamic & Atmospheric Simplifications**:
   - Constant $L/D = 13.5$ across ascent, cruise, and descent (no parabolic drag polar $C_{D0} + k C_L^2$, flap schedule, or $L = W \cos\gamma$ correction).
   - Constant sea-level density (`rho_kg_m3 = 1.225 kg/m^3`) despite `2500.0 m` altitude gain.
   - `v_cruise_ms` is treated simultaneously as horizontal ground speed and total airspeed ($\sim 0.13\%$ difference at $v_z = 5\ \text{m/s}$).
   - Takeoff power is evaluated pointwise at $v_{\text{TO}} = 1.2\, v_{\text{stall}}$ with constant acceleration, cruise `propeller_eff = 0.85`, and no rolling resistance.
3. **Propulsion & Mass-Closure Scope**:
   - Constant `fuel_cell_eff = 0.5` ignores polarization-curve part-load efficiency and compressor/cooling parasitics.
   - `m_fuel_cell_kg` (`2173.10 kg`, $25.27\%$ of MTOW) sizes only the PEMFC powerplant; heat rejection hardware ($\sim 1.32\ \text{MW}$ waste heat at peak power), motors, inverters, propellers, $\text{H}_2$ storage tanks, and structural OEW + `payload_kg` closure against `mtow_kg` are not yet modeled.
