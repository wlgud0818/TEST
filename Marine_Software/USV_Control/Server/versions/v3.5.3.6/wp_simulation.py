"""Off-line simplified 3-DOF kinematic model, not a physical sea-trial certification."""
import sys,math,random,json
from pathlib import Path
BASE=Path(__file__).resolve().parent
sys.path.insert(0,str(BASE))
from wp_guidance import WPController,WPGains,NavSample,relative_ne,move_ne,wrap_deg
sys.path.insert(0,str(BASE.parent/'Navigation_Manual_v3_4_0'))
from wp_mixer_reference import mix, NEUTRAL


def simulate(name,points_xy,wind=(0,0),noise=0.08,heading_noise=0.35,turn_initial=0,
             tau=(0.7,0.6,0.5),time_limit=420, seed=4):
    rng=random.Random(seed)
    home=(35.075326,129.084603)
    points=[move_ne(home,*p) for p in points_xy]
    c=WPController(WPGains())
    c.start(points,NavSample(*home,turn_initial,True,0),now=0)
    e=n=0.0; yaw=turn_initial
    u=v=r=0.0
    dt=0.1
    max_xte=0.0; above1=0; steps=0; progress=[0]; status_counts={}
    initial_dist=math.hypot(*points_xy[0]); max_dist=initial_dist
    reached=0
    for i in range(int(time_limit/dt)):
        now=round(i*dt,9)
        lat,lon=move_ne(home,e,n)
        lat,lon=move_ne((lat,lon),rng.gauss(0,noise),rng.gauss(0,noise))
        measured_yaw=(yaw+rng.gauss(0,heading_noise))%360
        sample=NavSample(lat,lon,measured_yaw,True,now)
        out=c.step(sample,now=now)
        status_counts[out.status]=status_counts.get(out.status,0)+1
        if not c.active and not c.awaiting_choice:
            return dict(name=name,completed=False,reason=c.message,time_s=round(now,1),max_xte_m=round(max_xte,2))
        if c.awaiting_choice:
            return dict(name=name,completed=True,time_s=round(now,1),max_xte_m=round(max_xte,2),
                        percent_outside_1m=round(100*above1/max(1,steps),1),
                        waypoint_switches=len(points),mode='awaiting operator', statuses=status_counts)
        if out.waypoint_number!=progress[-1]:
            progress.append(out.waypoint_number)
        # realistic-ish first-order surge/sway/yaw response with sensor noise + current.
        delta=[(x-NEUTRAL)/c.gains.speed_limit for x in mix(out.surge,out.sway,out.yaw,c.gains.speed_limit)]
        # Mixer-aware 3-DOF illustrative plant, including surge loss and yaw-sway coupling.
        target_u=1.35*sum(delta)/4.0
        target_v=0.90*(delta[0]+delta[1]-delta[2]-delta[3])/2.0
        target_r=1.35*(delta[0]-delta[1]+delta[2]-delta[3])
        u+=(target_u-u)*dt/tau[0]
        v+=(target_v-v)*dt/tau[1]
        r+=(target_r-r)*dt/tau[2]
        angle=math.radians(yaw)
        # wind/current in earth frame
        e+=(u*math.sin(angle)+v*math.cos(angle)+wind[0])*dt
        n+=(u*math.cos(angle)-v*math.sin(angle)+wind[1])*dt
        yaw=(yaw+math.degrees(r*dt))%360
        max_xte=max(max_xte,abs(out.xte_m))
        above1+=int(abs(out.xte_m)>1.0)
        steps+=1
    return dict(name=name,completed=False,reason='timeout',time_s=time_limit,
                max_xte_m=round(max_xte,2),percent_outside_1m=round(100*above1/max(1,steps),1),progress=progress,statuses=status_counts)

SCENARIOS=[
('straight_30m',[(0,30)],(0,0),0.03,0.15,0),
('square_15m',[(0,15),(15,15),(15,0),(0,0)],(0,0),0.05,0.25,0),
('zigzag',[(0,15),(10,25),(20,15),(30,25)],(0,0),0.06,0.3,0),
('current_west_0.12',[(0,25),(15,25)],(-0.12,0),0.05,0.3,0),
('current_east_0.25',[(0,30),(18,30)],(.25,0),0.08,0.3,0),
('initial_heading_80',[(0,25),(15,25)],(0,0),0.06,.25,80),
('noisy_gnss_0.35',[(0,25),(15,25)],(0,0),.35,.4,0),
]
if __name__=='__main__':
 results=[simulate(n,points,w,noise,hn,angle) for n,points,w,noise,hn,angle in SCENARIOS]
 print(json.dumps(results,indent=2,ensure_ascii=False))
 (BASE/'SIMULATION_RESULTS.json').write_text(json.dumps(results,indent=2,ensure_ascii=False))
