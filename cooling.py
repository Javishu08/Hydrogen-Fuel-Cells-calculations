import configparser

Q_dot = 790_000 # W

cp_coolant = 3500 # J/(Kg*K)
delta_T = 10 #K

m_dot_coolant = Q_dot / (cp_coolant * delta_T)
m_dot_coolant_h = m_dot_coolant * 3600