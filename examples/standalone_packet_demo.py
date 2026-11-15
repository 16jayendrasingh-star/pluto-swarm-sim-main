"""No sensors or ROS needed: one drone, delayed baro and quick marker Z."""
import math
from swarm_v4.state_layer import DroneEstimator, Packet

e=DroneEstimator('D1')
e.add(Packet('xy',1.000,1.008,(0.4,0.3,math.nan),(0.02,0.02,0.05),seq=1),1.008)
e.add(Packet('cam1',1.000,1.008,(math.nan,math.nan,1.2),
             (0.03,0.03,0.025),seq=2,marker_type='whycon'),1.008)
print('fast camera:',e.estimate(1.008).x.tolist())
e.add(Packet('baro',1.000,1.300,(math.nan,math.nan,1.30),
             (0.10,0.10,0.12),seq=3),1.300)
s=e.estimate(1.300)
print('baro arrived 300ms late, state:',s.x.tolist())
print('bias estimate (m):',s.baro_bias_m,'state:',s.status)
