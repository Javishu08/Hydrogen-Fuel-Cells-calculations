import config
import numpy as np

#L = W = mg --> L/D = 13.5 --> D = mg / (L/D) 
#P_useful = D * V 

#Weight
W = config.m0 * config.g

#Drag
D = W / config.lift_to_drag

#Power
P_useful = D * config.v_cruise
P_shaft = P_useful / config.propeller_eff
P_electric = P_shaft / (config.motor_eff * config.electronics_eff) / 1000

#Take Off
v_stall = np.sqrt((2 * W) / (config.rho * config.S * config.cl_max))
v_to = 1.2 * v_stall
a_to = v_to**2 / (2 * 800) #v^2_f = v^2_0 + 2*a*l #800m runway
F_net_to = config.MTOW * a_to
D_to = 0.5 * config.rho * v_to**2 * config.S * config.cd_to #C_D = 0.05 provisional
F_to = F_net_to + D_to

P_to = F_to * v_to
P_electric_to = P_to / (config.propeller_eff * config.motor_eff * config.electronics_eff) / 1000 #W to kW