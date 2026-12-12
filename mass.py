import hydrogen, config, fuel_cell

#Principal
m_payload = config.PL
m_fuel_cell = fuel_cell.m_fuel_cell
m_h2 = hydrogen.m_h2

m_remaining = config.MTOW - m_payload - m_fuel_cell - m_h2