import config

"""P_electric = aero.P_shaft / (config.motor_eff * config.electronics_eff) / 1000 #P_shat is in W, we need in kW
dm_h2 = P_electric / (config.fuel_cell_eff * config.PCI_h2)
m_h2 = dm_h2 + config.t"""

max_power = 0.0
max_power_phase = ""

dt = 1.0
time = 0.0

m_current = config.m0
m_h2 = 0.0
dm_h2_initial = None

phase_results = {}
phase_power = {}

phases = [("Ascent", config.climb_fraction, config.climb_rate), ("Cruise", config.cruise_fraction, 0.0), ("Descent", config.descent_fraction, config.descent_rate)]

for name, fraction, vertical_speed in phases:
    distance = config.range_km * fraction * 1000 #m
    duration = distance / config.v_cruise

    elapsed = 0.0
    phase_h2 = 0.0
    phase_max_power = 0.0

    while elapsed < duration:
        step = min(dt, duration - elapsed)

        D = (m_current * config.g) / config.lift_to_drag
        P_useful = D * config.v_cruise + m_current * config.g * vertical_speed
        P_useful = max(0.0, P_useful)

        P_electric = P_useful / (config.propeller_eff * config.motor_eff * config.electronics_eff * 1000)

        dm_h2 = P_electric / (config.fuel_cell_eff * config.PCI_h2)
        if dm_h2_initial is None:
            dm_h2_initial = dm_h2

        if P_electric > max_power:
            max_power = P_electric
            max_power_phase = name

        phase_max_power = max(phase_max_power, P_electric)

        consumed = dm_h2 * step/3600

        m_h2 += consumed
        phase_h2 += consumed
        m_current -= consumed

        elapsed += step

    phase_results[name] = phase_h2
    phase_power[name] = phase_max_power

flight_time = config.range_km * 1000 / (config.v_cruise * 3600)
dm_h2_av = m_h2 / flight_time
P_max_mission = max_power
m_final = m_current
climb_time = (config.range_km * config.climb_fraction * 1000) / config.v_cruise
altitude_gain = config.climb_rate * climb_time