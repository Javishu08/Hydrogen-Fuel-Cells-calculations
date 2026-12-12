import config, aero, hydrogen

P_required = max(aero.P_electric_to, hydrogen.P_max_mission)
P_fuel_cell = P_required * config.power_margin

m_fuel_cell = P_fuel_cell / config.fuel_cell_power_density