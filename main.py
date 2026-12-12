import config
import aero
import hydrogen
import fuel_cell
import cooling

print("\n========== MISSION ==========")

print("Distance:", config.range_km, "km")
print("Cruise speed:", config.v_cruise, "m/s")
print("Take Off speed:", aero.v_to, "m/s")
print("Flight elapsed time:", round(hydrogen.flight_time, 3), "h")

print("\n========== HYDROGEN ==========")

for phase, consumption in hydrogen.phase_results.items():
    print(phase + ":", round(consumption, 3), "kg")

print("Total consumption:", round(hydrogen.m_h2, 3), "kg")
print("Initial consumption rate:", round(hydrogen.dm_h2_initial, 3), "kg/h")
print("Average Consumption rate:", round(hydrogen.dm_h2_av, 3), "kg/h")

print("\n========== MASS ==========")

print("Initial mass:", config.m0, "kg")
print("Final mass:", round(hydrogen.m_final, 3), "kg")
print("Altitude gained:", round(hydrogen.altitude_gain, 1), "m")

print("\n========== POWER ==========")

print("Cruise electric power:", round(aero.P_electric, 2), "kW")
print("Take off electric power:", round(aero.P_electric_to, 2), "kW")
print("Mission max power:", round(hydrogen.P_max_mission, 2), "kW")
print("Max power phase:", hydrogen.max_power_phase)

print("\n========== PEMFC ==========")

print("Nominal power:", round(fuel_cell.P_fuel_cell, 2), "kW")
print("Estimated mass:", round(fuel_cell.m_fuel_cell, 2), "kg")

print("\n========== COOLING SYSTEM ==========")
print("Heat to remove:", cooling.Q_dot / 1000, "kW")
print("Coolant mass flow:", round(cooling.m_dot_coolant, 2), "kg/s")
print("Coolant mass flow:", round(cooling.m_dot_coolant_h, 2), "kg/h")