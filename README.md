# Hydrogen PEMFC Aircraft Sizing & Mission Simulation

Conceptual sizing and 1D time-stepped mission performance model for a hydrogen Proton Exchange Membrane Fuel Cell (PEMFC) electric propeller aircraft. The codebase evaluates steady-cruise and takeoff electric power demands, integrates phase-by-phase hydrogen mass consumption with variable aircraft weight, and estimates nominal fuel-cell stack power and mass.

---

## Architecture & Execution Flow

All modules execute procedurally at **import time** using top-level statements driven by the shared parameter store in [`config.py`](config.py). There are no function/class abstractions or `if __name__ == "__main__":` entry guards.

```mermaid
flowchart LR
    C["config.py (Parameters and Constants)"] --> A["aero.py (Cruise and Takeoff Power)"]
    C --> H["hydrogen.py (Time-Stepped Mission Fuel)"]
    A --> F["fuel_cell.py (PEMFC Power and Mass Sizing)"]
    H --> F
    C --> M["main.py (Console Summary Output)"]
    A --> M
    H --> M
    F --> M
```

| Module | Role | Inputs / Imports | Key Exported Symbols |
| :--- | :--- | :--- | :--- |
| [`config.py`](config.py) | Central aircraft, aerodynamic, mission, drivetrain, and physical constants | None (stdlib only) | `MTOW`, `S`, `lift_to_drag`, `range_km`, `v_cruise`, `PCI_h2`, efficiencies |
| [`aero.py`](aero.py) | Steady-level cruise power and point-mass takeoff acceleration sizing | `config`, `numpy` | `W`, `D`, `P_electric`, `v_stall`, `v_to`, `a_to`, `P_electric_to` |
| [`hydrogen.py`](hydrogen.py) | Explicit Euler mission simulation (`Ascent`, `Cruise`, `Descent`) | `config` | `phase_results`, `phase_power`, `m_h2`, `dm_h2_initial`, `dm_h2_av`, `P_max_mission`, `m_final`, `altitude_gain` |
| [`fuel_cell.py`](fuel_cell.py) | Peak power envelope selection, margin scaling, and stack mass estimate | `config`, `aero`, `hydrogen` | `P_required`, `P_fuel_cell`, `m_fuel_cell` |
| [`main.py`](main.py) | Triggers module execution via imports and prints formatted telemetry | `config`, `aero`, `hydrogen`, `fuel_cell` | Formatted stdout report (`MISSION`, `HYDROGEN`, `MASS`, `POWER`, `PEMFC`) |

---

## Governing Equations & Physical Model

### 1. Drivetrain Efficiency Chain

Both [`aero.py`](aero.py) and [`hydrogen.py`](hydrogen.py) convert aerodynamic/propulsive useful power $P_{\text{useful}}\ [\text{W}]$ to electric bus power $P_{\text{electric}}\ [\text{kW}]$ through a series drivetrain chain:

$$\eta_{\text{drive}} = \eta_{\text{prop}} \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}} = 0.85 \times 0.95 \times 0.98 = 0.79135$$

$$P_{\text{electric}}\ [\text{kW}] = \frac{P_{\text{useful}}\ [\text{W}]}{1000 \cdot \eta_{\text{prop}} \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}}}$$

### 2. Steady Cruise & Takeoff Sizing (`aero.py`)

**Steady Level Cruise ($L = W = m_0 g$):**

$$W = m_0 g, \qquad D = \frac{W}{L/D}, \qquad P_{\text{useful}} = D \cdot v_{\text{cruise}}$$

$$P_{\text{shaft}} = \frac{P_{\text{useful}}}{\eta_{\text{prop}}}, \qquad P_{\text{electric}} = \frac{P_{\text{shaft}}}{1000 \cdot \eta_{\text{motor}} \cdot \eta_{\text{elec}}}$$

**Takeoff Acceleration ($800\ \text{m}$ hardcoded runway):**

$$v_{\text{stall}} = \sqrt{\frac{2 W}{\rho \cdot S \cdot C_{L,\max}}}, \qquad v_{\text{TO}} = 1.2 \, v_{\text{stall}}, \qquad a_{\text{TO}} = \frac{v_{\text{TO}}^2}{2 \times 800}$$

Evaluated at liftoff velocity $v_{\text{TO}}$ assuming constant ground-roll acceleration $a_{\text{TO}}$:

$$F_{\text{net,TO}} = \text{MTOW} \cdot a_{\text{TO}}, \qquad D_{\text{TO}} = \frac{1}{2} \rho v_{\text{TO}}^2 S C_{D,\text{TO}}, \qquad F_{\text{TO}} = F_{\text{net,TO}} + D_{\text{TO}}$$

$$P_{\text{TO}} = F_{\text{TO}} \cdot v_{\text{TO}}, \qquad P_{\text{electric,TO}} = \frac{P_{\text{TO}}}{1000 \cdot \eta_{\text{drive}}}$$

### 3. Time-Stepped Mission Integration (`hydrogen.py`)

The $500\ \text{km}$ mission is divided into three sequential phases (`Ascent`, `Cruise`, `Descent`) using horizontal range fractions $f_{\text{phase}} \in \{0.1, 0.8, 0.1\}$:

$$d_{\text{phase}} = 1000 \cdot \text{range\_km} \cdot f_{\text{phase}}, \qquad t_{\text{phase}} = \frac{d_{\text{phase}}}{v_{\text{cruise}}}$$

Each phase is integrated with explicit forward Euler time steps (`dt = 1.0 s` local to [`hydrogen.py`](hydrogen.py), `step = min(dt, duration - elapsed)`), updating instantaneous aircraft mass $m(t)$ after every step:

$$D(t) = \frac{m(t) \cdot g}{L/D}, \qquad P_{\text{useful}}(t) = \max\!\left(0,\; D(t) \cdot v_{\text{cruise}} + m(t) \cdot g \cdot v_z\right)$$

$$P_{\text{electric}}(t) = \frac{P_{\text{useful}}(t)}{1000 \cdot \eta_{\text{drive}}}, \qquad \dot{m}_{\text{H}_2}(t)\ [\text{kg/h}] = \frac{P_{\text{electric}}(t)}{\eta_{\text{FC}} \cdot \text{PCI}_{\text{H}_2}}$$

$$\Delta m_{\text{H}_2} = \dot{m}_{\text{H}_2}(t) \cdot \frac{\Delta t}{3600}, \qquad m(t + \Delta t) = m(t) - \Delta m_{\text{H}_2}$$

Post-integration summary quantities:

$$t_{\text{flight}}\ [\text{h}] = \frac{1000 \cdot \text{range\_km}}{3600 \cdot v_{\text{cruise}}}, \qquad \dot{m}_{\text{H}_2,\text{avg}} = \frac{m_{\text{H}_2}}{t_{\text{flight}}}, \qquad \Delta h_{\text{climb}} = v_{z,\text{climb}} \cdot t_{\text{climb}}$$

### 4. PEMFC Stack Sizing (`fuel_cell.py`)

The fuel-cell system is sized against the worst-case electric power demand across takeoff and mission phases, scaled by `power_margin`:

$$P_{\text{required}} = \max\!\left(P_{\text{electric,TO}},\; P_{\text{max,mission}}\right)$$

$$P_{\text{fuel\_cell}} = P_{\text{required}} \cdot \text{power\_margin}, \qquad m_{\text{fuel\_cell}} = \frac{P_{\text{fuel\_cell}}}{\text{fuel\_cell\_power\_density}}$$

---

## Configuration Reference (`config.py`)

Units below are inferred from dimensional consistency across [`aero.py`](aero.py), [`hydrogen.py`](hydrogen.py), and [`fuel_cell.py`](fuel_cell.py); [`config.py`](config.py) itself does not declare units inline.

| Parameter | Baseline Value | Implied Unit | Description & Usage Notes |
| :--- | :--- | :--- | :--- |
| `MTOW` | `8600.0` | $\text{kg}$ | Maximum takeoff mass; used in `aero.py` (`F_net_to`) and `m0` |
| `m0` | `MTOW` (`8600.0`) | $\text{kg}$ | Initial mission mass in `aero.py` and `hydrogen.py` |
| `PL` | `2000.0` | $\text{kg}$ | Payload mass (**defined but unused** in all calculations) |
| `S` | `37.0` | $\text{m}^2$ | Wing reference area |
| `lift_to_drag` | `13.5` | — | Constant aerodynamic $L/D$ ratio across all flight phases |
| `cl_max` | `2.0` | — | Maximum lift coefficient $C_{L,\max}$ for stall/takeoff speed |
| `cd_to` | `0.05` | — | Takeoff drag coefficient $C_{D,\text{TO}}$ (marked provisional in `aero.py`) |
| `range_km` | `500.0` | $\text{km}$ | Total mission horizontal range |
| `v_cruise` | `100.0` | $\text{m/s}$ | Constant true airspeed / horizontal speed ($360\ \text{km/h}$) |
| `rho` | `1.225` | $\text{kg/m}^3$ | Sea-level ISA air density (constant) |
| `climb_fraction` | `0.1` | — | Fraction of mission range spent in `Ascent` ($50\ \text{km}$) |
| `cruise_fraction` | `0.8` | — | Fraction of mission range spent in `Cruise` ($400\ \text{km}$) |
| `descent_fraction` | `0.1` | — | Fraction of mission range spent in `Descent` ($50\ \text{km}$) |
| `climb_rate` | `5.0` | $\text{m/s}$ | Vertical speed during `Ascent` |
| `descent_rate` | `5.0` | $\text{m/s}$ | Vertical speed passed for `Descent` (**positive value; see engineering notes**) |
| `propeller_eff` | `0.85` | — | Propeller efficiency $\eta_{\text{prop}}$ |
| `motor_eff` | `0.95` | — | Electric motor efficiency $\eta_{\text{motor}}$ |
| `electronics_eff` | `0.98` | — | Power electronics / inverter efficiency $\eta_{\text{elec}}$ |
| `fuel_cell_eff` | `0.5` | — | Constant PEMFC stack efficiency $\eta_{\text{FC}}$ |
| `power_margin` | `1.15` | — | 15% sizing margin applied to peak required electric power |
| `fuel_cell_power_density` | `0.7` | $\text{kW/kg}$ | Specific power ($700\ \text{W/kg}$) used to estimate `m_fuel_cell` |
| `g` | `9.81` | $\text{m/s}^2$ | Standard gravitational acceleration |
| `PCI_h2` | `33.3` | $\text{kWh/kg}$ | Hydrogen lower heating value (LHV / *Poder Calorífico Inferior*) |
| `dt` | `1.0` | $\text{s}$ | Simulation time step (**unused**; `hydrogen.py` shadows it with local `dt = 1.0`) |

---

## Requirements & Running

### Dependencies

- **Python 3** (verified on Python 3.14.8)
- **NumPy** (used only in [`aero.py`](aero.py) for `np.sqrt`)

```bash
pip install numpy
```

### Execution

Run [`main.py`](main.py) from the project root:

```bash
python3 main.py
```

### Baseline Output

Running `python3 main.py` with the default [`config.py`](config.py) values produces:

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
Estimated mass: 2173.1 kg
```

#### Key Derived Baseline Quantities

| Category | Metric | Value | Notes |
| :--- | :--- | :--- | :--- |
| Aerodynamics | Weight $W$ / Steady cruise drag $D$ | $84{,}366.0\ \text{N}$ / $6{,}249.33\ \text{N}$ | Evaluated at $m_0 = 8600\ \text{kg}$, $L/D = 13.5$ |
| Takeoff | Stall speed $v_{\text{stall}}$ / Liftoff $v_{\text{TO}}$ | $43.14\ \text{m/s}$ / $51.77\ \text{m/s}$ | $v_{\text{TO}} = 1.2\, v_{\text{stall}}$ |
| Takeoff | Acceleration $a_{\text{TO}}$ / Net force $F_{\text{net,TO}}$ / Drag $D_{\text{TO}}$ | $1.675\ \text{m/s}^2$ / $14{,}406.90\ \text{N}$ / $3{,}037.18\ \text{N}$ | Over $800\ \text{m}$ runway; $P_{\text{TO}} = 903.12\ \text{kW}$ mech |
| Mission Peak | `Ascent` / `Cruise` / `Descent` max electric power | $1322.76\ \text{kW}$ / $788.69\ \text{kW}$ / $1312.99\ \text{kW}$ | Cruise peak is lower than `aero.P_electric` ($789.71\ \text{kW}$) due to $11.027\ \text{kg}$ $\text{H}_2$ burned in `Ascent` |
| PEMFC Sizing | Design mass fraction ($m_{\text{fuel\_cell}} / \text{MTOW}$) | $25.27\%$ ($2173.1\ \text{kg} / 8600\ \text{kg}$) | Sized on `Ascent` peak ($1322.76\ \text{kW} \times 1.15 = 1521.17\ \text{kW}$) |

---

## Engineering Analysis: Findings, Assumptions & Limitations

### 1. Critical Finding: Descent Vertical Speed Sign Error

In [`config.py`](config.py), `descent_rate` is defined as positive `+5.0`, and [`hydrogen.py`](hydrogen.py) passes it directly as `vertical_speed`:

```python
phases = [
    ("Ascent", config.climb_fraction, config.climb_rate),
    ("Cruise", config.cruise_fraction, 0.0),
    ("Descent", config.descent_fraction, config.descent_rate),
]
```

Because `P_useful = D * config.v_cruise + m_current * config.g * vertical_speed`, **the `Descent` phase models a second climb** ($+m g \cdot 5.0 \approx +419\ \text{kW}$ useful power at descent entry) rather than a descent ($-m g \cdot 5.0$). As a result:
- `Descent` peak electric power is `1312.99 kW` and hydrogen burn is `10.946 kg`—nearly identical to `Ascent` (`1322.76 kW`, `11.027 kg`), differing only because aircraft mass decreased during ascent and cruise.
- The negative-power clamp `P_useful = max(0.0, P_useful)` in [`hydrogen.py`](hydrogen.py) is never reached.
- Correcting the sign to `-config.descent_rate` would reduce descent useful power at descent entry from $\sim 1039\ \text{kW}$ to $\sim 202\ \text{kW}$ and materially reduce total mission $\text{H}_2$ burn.

### 2. Hardcoded, Shadowed, and Unused Parameters

- **Shadowed `dt`**: [`config.py`](config.py) defines `dt = 1.0`, but [`hydrogen.py`](hydrogen.py) hardcodes a local `dt = 1.0` instead of reading `config.dt` (and defines an unused `time = 0.0` variable).
- **Hardcoded Runway Length**: [`aero.py`](aero.py) embeds `800` m directly in `a_to = v_to**2 / (2 * 800)` rather than exposing it in [`config.py`](config.py).
- **Unused Payload (`PL`)**: `config.PL = 2000.0` is defined in [`config.py`](config.py) without any structural/empty-weight/tank-mass closure check (`MTOW - PL - m_fuel_cell - m_h2`).
- **Commented Legacy Code**: [`hydrogen.py`](hydrogen.py) retains an obsolete multiline comment referencing a nonexistent `config.t` attribute.

### 3. Aerodynamic & Flight-Mechanics Simplifications

- **Constant $L/D$ Polar**: Fixed `lift_to_drag = 13.5` across ascent, cruise, and descent neglects induced/parasitic drag variation ($C_D = C_{D0} + k C_L^2$), flap deployment, compressibility, and climb-angle lift reduction ($L = W \cos\gamma$).
- **Speed Projection in Climb/Descent**: `v_cruise` (`100.0 m/s`) is simultaneously used as horizontal ground speed ($t = d_{\text{horiz}} / v_{\text{cruise}}$) and total airspeed ($D \cdot v_{\text{cruise}}$) rather than resolving $V = \sqrt{v_x^2 + v_z^2}$ ($\sim 0.13\%$ difference at $v_z = 5\ \text{m/s}$).
- **Constant Atmosphere**: `rho = 1.225 kg/m^3` (sea level) is held constant despite a `2500.0 m` climb (`altitude_gain`), ignoring density lapse effects on indicated/true airspeed, propeller aerodynamics, and fuel-cell air compressor parasitic load.
- **Simplified Takeoff Physics**: [`aero.py`](aero.py) evaluates takeoff power at a single point ($v_{\text{TO}}$) with constant acceleration, omits rolling friction $\mu(W - L)$ and ground effect, and reuses cruise `propeller_eff = 0.85` under static/low-speed takeoff conditions.

### 4. Propulsion & Mass-Closure Scope

- **Constant PEMFC Efficiency**: `fuel_cell_eff = 0.5` is fixed across all operating points (from idle/descent to $1323\ \text{kW}$ peak), neglecting the PEMFC polarization curve (higher efficiency at part load, voltage droop at peak current) and balance-of-plant (BoP) parasitics (air compressor, coolant pumps, humidification).
- **Partial Powertrain Mass Accounting**: [`fuel_cell.py`](fuel_cell.py) estimates only `m_fuel_cell` ($2173.1\ \text{kg}$, using `0.7 kW/kg`). Thermal management / heat rejection (at $\eta_{\text{FC}} = 0.5$, peak electric power of $1323\ \text{kW}$ corresponds to $\sim 1.32\ \text{MW}$ of low-grade waste heat), electric motors, inverters, propellers, $\text{H}_2$ storage tanks (cryogenic $\text{LH}_2$ or $350/700\ \text{bar}$ $\text{GH}_2$ gravimetric penalty), and reserve fuel are not modeled.
- **No Hybrid Buffer**: Peak power occurs during climb (`1322.76 kW`), nearly $1.68\times$ cruise power (`789.71 kW`); peak-shaving battery hybridization is not evaluated.

### 5. Software Engineering Considerations

- **Import-Time Side Effects**: Importing any module immediately runs its calculations, preventing clean unit testing, parameter sweeps, or sensitivity analyses without module reloads.
- **No Automated Tests or Packaging**: No test suite (`pytest`), lockfile/`pyproject.toml`, or CLI parameterization is present.

---

## Recommended Engineering Next Steps

1. **Fix Descent Sign**: Negate `config.descent_rate` in [`hydrogen.py`](hydrogen.py) (`-config.descent_rate`) or define `descent_rate = -5.0` consistently, and verify descent energy/power clamping behavior.
2. **Centralize Parameters**: Reference `config.dt` in [`hydrogen.py`](hydrogen.py) and parameterize takeoff runway length (`runway_length_m = 800.0`) in [`config.py`](config.py).
3. **Refactor to Pure Functions**: Wrap calculations in callable functions (e.g., `compute_aero(cfg)`, `simulate_mission(cfg)`, `size_fuel_cell(cfg, aero_res, mission_res)`) with an `if __name__ == "__main__":` guard in [`main.py`](main.py) to enable parametric sweeps and `pytest` unit tests.
4. **Expand Mass & Thermal Closure**: Add $\text{H}_2$ tank gravimetric index, motor/electronics specific power, radiator/BoP mass, and payload + OEW budget validation against `MTOW`.
