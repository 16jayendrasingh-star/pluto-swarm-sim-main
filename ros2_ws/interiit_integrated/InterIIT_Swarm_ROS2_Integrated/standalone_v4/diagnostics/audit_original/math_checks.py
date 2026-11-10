"""AUDIT DIAGNOSTIC (auditor's addition): analytical checks of the 6-DoF plant defaults and loop margins.
Reads project defaults by import; does not modify anything."""
import sys, math
import numpy as np
sys.path.insert(0, sys.argv[1])
from swarm_simulation.rigid_body import QuadParameters, G, RigidBodyQuad, rotation
from swarm_cascaded_controller.core import Config
q = QuadParameters()
print("== Plant defaults (all labelled 'illustrative, UNMEASURED' in rigid_body.py:1-10)")
fmax = q.k_thrust*q.max_motor_rad_s**2
print(f"mass={q.mass_kg} kg  weight={q.mass_kg*G:.4f} N  max thrust/motor={fmax:.4f} N  total={4*fmax:.4f} N  T/W={4*fmax/(q.mass_kg*G):.2f}")
w_h = math.sqrt(q.mass_kg*G/4/q.k_thrust)
print(f"hover omega={w_h:.1f} rad/s ({w_h*60/2/math.pi:.0f} rpm) = {100*w_h/q.max_motor_rad_s:.1f}% of max")
print(f"k_drag/k_thrust={q.k_drag/q.k_thrust:.4f} m (yaw arm)")
print("max tilt authority: headroom torque at hover: roll torque max =", 
      "%.4f N.m" % (2*(fmax-q.mass_kg*G/4)*q.arm_radius_m/math.sqrt(2)*2/2))
# --- Attitude loop (surrogate firmware): J*(kp e - kd rate) through motor lag tau_m
kp, kd, tm = q.attitude_kp_s2, q.attitude_kd_s, q.motor_time_constant_s
poly = [tm, 1.0, kd, kp]
print("\n== Attitude loop char. poly  tm*s^3 + s^2 + kd*s + kp, roots:", np.round(np.roots(poly),3))
print("   Routh cond (a2*a1 > a3*a0):", 1.0*kd, ">", tm*kp, "->", 1.0*kd > tm*kp)
# frequency response of attitude closed loop: theta/theta_d
def att_cl(w):
    s = 1j*w
    L = (kd*s + kp)/(s*s*(tm*s+1))
    return L/(1+L)
for w in (0.5, 1, 2, 5, 9.5):
    print(f"   |theta/theta_d|({w} rad/s)={abs(att_cl(w)):.3f}  phase={np.degrees(np.angle(att_cl(w))):.1f} deg")
# --- Cascade: position P -> velocity PI -> accel -> tilt (g*theta) with attitude CL, + sensing delay + ref
c = Config()
kpp, kpv, kiv = c.pos_kp[0], c.vel_kp[0], c.vel_ki[0]
def L_total(w, delay):
    s = 1j*w
    th = att_cl(w)                         # theta/theta_d, a_cmd=g*theta_d (small angle)
    plant_v = th/s                         # a_cmd -> a_actual = g*sin(theta) with theta_d = a_cmd/g, so plant is th(s)/s (no extra g)
    C_v = kpv + kiv/s
    # inner loop closed on velocity (with delay), outer P on position (held 10 Hz -> ZOH half-period delay)
    Lv = C_v*plant_v*np.exp(-s*delay)
    Tv = Lv/(1+Lv)
    Lp = kpp*Tv/s*np.exp(-s*0.05)         # 10 Hz ZOH ~ 0.05 s effective delay
    return Lv, Lp
ws = np.logspace(-1, 1.3, 4000)
for delay in (0.0, 0.085, 0.15, 0.25, 0.4):
    out = []
    for name, idx in (("velocity loop",0),("position loop",1)):
        Lm = np.array([L_total(w, delay)[idx] for w in ws])
        mag = np.abs(Lm); ph = np.unwrap(np.angle(Lm))
        # gain crossover
        k = np.where((mag[:-1]>=1)&(mag[1:]<1))[0]
        if len(k):
            i = k[0]; wc = ws[i]; pm = 180+np.degrees(ph[i])
            out.append(f"{name}: wc={wc:.2f} rad/s PM={pm:.1f} deg")
        else:
            out.append(f"{name}: no crossover")
    print(f"delay in velocity feedback = {delay*1000:.0f} ms ->", " | ".join(out))
print("\nNote: delay of the velocity feedback = camera latency 55 ms + frame-sampling (<=33 ms) + Kalman lag + 30 ms 'command_delay' compensation.")
