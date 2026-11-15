"""Minimal raw-in / state-out demo: one drone, ArUco detections + raw MSP altitude frames."""
import math, struct
import numpy as np
from swarm_v4.state_layer import SwarmFusion
from swarm_v4.state_layer import msp

T_map_cam=np.eye(4)                                  # camera frame == map frame for this demo
fusion=SwarmFusion(['D1'],baro_lag_s=0.10,use_vario=True,use_imu_accel=False)

for k in range(90):                                   # 3 s of data
    t=k/30.0
    x,y,z=0.5*math.sin(t),0.2*t,1.2+0.1*math.sin(2*t)
    now=t+0.05
    # 1) camera detection in the camera frame, stamped with CAPTURE time
    fusion.add_camera_detection('D1',t_capture=t,t_receive=t+0.05,point_cam_m=(x,y,z),
                                T_map_cam=T_map_cam,sigma_m=(0.02,0.02,0.03),marker_type='aruco',now=now)
    # 2) raw MSP_ALTITUDE reply bytes exactly as received from the drone (20 Hz)
    if k%3==0:
        frame=msp.encode_response(109,struct.pack('<ih',int(round((z+0.08)*100)),int(round(0.2*math.cos(2*t)*100))))
        fusion.add_msp_frame('D1',frame,t_recv=now,now=now)

s=fusion.get_state('D1',now=3.0,command_delay_s=0.04)     # ready for the cascaded PID
print("status:",s.status)
print("position  x,y,z   :",np.round(s.position,3))
print("velocity vx,vy,vz :",np.round(s.velocity,3))
print("1-sigma pos / vel :",np.round(s.pos_sigma,3),np.round(s.vel_sigma,3))
print("health            :",{k:round(v,2) for k,v in s.health.items()})
