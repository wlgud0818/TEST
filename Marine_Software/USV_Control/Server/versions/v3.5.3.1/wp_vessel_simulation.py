"""Reproducible 3-DOF, 1500-kg USV WP simulation.

Model: m(du-vr)=Fx-X_drag, m(dv+ur)=Fy-Y_drag,
       Iz*dr=Mz-N_drag; r clockwise-positive from north.

IMPORTANT: Nominal thruster forces, yaw lever, damping and thrust signs are
UNMEASURED ASSUMPTIONS for sensitivity tests, not calibrated sea-trial data.
The actual client motor mixer is imported without modifying its code.
"""
from __future__ import annotations
import json, math, random, csv
from dataclasses import dataclass, asdict
from pathlib import Path
import sys
from wp_guidance import WPController, WPGains, NavSample, move_ne, relative_ne

HERE = Path(__file__).resolve().parent
CLIENT = HERE.parent / 'Navigation_Manual_v3_4_3'
if (CLIENT / 'hardware.py').exists():
    sys.path.append(str(CLIENT))  # do not shadow server app/protocol during tests
    from hardware import mix, NEUTRAL  # actual deployed client code
else:
    from wp_mixer_reference import mix, NEUTRAL  # byte-for-byte frozen copy


HOME=(35.075326,129.084603)
# Same five-WP hairpin used in v3.5.0; 40-m longitudinal, 10-m transverse
ROUTE=[(0.,40.),(10.,40.),(10.,0.),(20.,0.),(20.,40.)]
DT=.1

@dataclass(frozen=True)
class VesselAssumptions:
    length_m: float=4.350
    beam_m: float=1.866
    height_m: float=1.200
    mass_kg: float=1500.0
    # uniform planform approximation; ballast/mass distribution UNKNOWN
    inertia_factor: float=1.0
    # ABSOLUTELY NOT SAC4 datasheet thrust numbers: illustrative only
    nominal_per_thruster_N: float=180.0
    thruster_angle_deg: float=45.0
    # symmetric effective yaw lever; to be calibrated with yaw-rate trials
    yaw_lever_m: float=0.933
    surge_linear_damping_N_per_mps: float=320.0
    surge_quadratic_damping: float=120.0
    sway_linear_damping_N_per_mps: float=450.0
    sway_quadratic_damping: float=180.0
    yaw_linear_damping_Nms_per_rad: float=240.0
    yaw_quadratic_damping: float=120.0
    max_ground_speed_mps: float=1.028888  # 2kn target; actual cap is SOG governor in WP controller

    @property
    def izz_kgm2(self):
        return self.inertia_factor*self.mass_kg*(self.length_m**2+self.beam_m**2)/12.

SCENARIOS={
 'calm': dict(current=(0.,0.),gnss_sd=.05,heading_sd=.25),
 'west_current_0_12':dict(current=(-.12,0.),gnss_sd=.05,heading_sd=.25),
 'east_current_0_25':dict(current=(.25,0.),gnss_sd=.05,heading_sd=.25),
 'gnss_noise_0_35':dict(current=(0.,0.),gnss_sd=.35,heading_sd=.4),
}


def run(scenario='calm', seed=4, params=None, gains=None, time_limit_s=650., store_trace=False):
    params=params or VesselAssumptions()
    gains=gains or WPGains()
    rng=random.Random(seed)
    waypoints=[move_ne(HOME,*p) for p in ROUTE]
    ctl=WPController(gains)
    opt=SCENARIOS[scenario]
    ctl.start(waypoints, NavSample(*HOME,0.,True,0.),now=0.)
    e=n=yaw=u=v=r=0.
    max_sog_knots=0.; max_body_speed_knots=0.
    max_xte=0.; max_actual_xte=0.; count_xte_over_1=0; count_xte_over_2=0
    count_actual_over_1=0; count_actual_over_2=0
    steps=0; trace=[]; reached=[]; last_wp=1
    done='timeout'; t=0.
    for i in range(int(time_limit_s/DT)):
        t=round(i*DT,8)
        lat,lon=move_ne(HOME,e,n)
        gm=move_ne((lat,lon),rng.gauss(0,opt['gnss_sd']),rng.gauss(0,opt['gnss_sd']))
        heading=math.degrees(yaw)
        ve=u*math.sin(yaw)+v*math.cos(yaw)+opt['current'][0]
        vn=u*math.cos(yaw)-v*math.sin(yaw)+opt['current'][1]
        sog_knots=math.hypot(ve,vn)/0.514444
        max_sog_knots=max(max_sog_knots,sog_knots)
        max_body_speed_knots=max(max_body_speed_knots,math.hypot(u,v)/0.514444)
        sample=NavSample(*gm,(heading+rng.gauss(0,opt['heading_sd']))%360,True,t,sog_knots)
        step=ctl.step(sample,now=t)
        if not ctl.active:
            done='completed' if ctl.awaiting_choice else 'safety_stop'
            if done=='completed': reached.append({'wp':len(ROUTE),'time_s':t})
            break
        if step.waypoint_number!=last_wp:
            reached.append({'wp':last_wp,'time_s':t})
            last_wp=step.waypoint_number
        # True cross-track relative to CURRENT leg (not measured GNSS XTE).
        leg_i=ctl.index
        start=(0.,0.) if leg_i==0 else ROUTE[leg_i-1]
        end=ROUTE[leg_i]
        vx=end[0]-start[0];vy=end[1]-start[1]
        length=max(1e-12,math.hypot(vx,vy))
        true_xte=(-(e-start[0])*vy+(n-start[1])*vx)/length
        max_actual_xte=max(max_actual_xte,abs(true_xte))
        max_xte=max(max_xte,abs(step.xte_m))
        count_xte_over_1+=abs(step.xte_m)>1.0
        count_xte_over_2+=abs(step.xte_m)>2.0
        count_actual_over_1+=abs(true_xte)>1.0
        count_actual_over_2+=abs(true_xte)>2.0
        if store_trace:
            trace.append({'time_s':t,'east_m':e,'north_m':n,'yaw_deg':math.degrees(yaw)%360,
                          'surge_mps':u,'sway_mps':v,'yaw_rate_deg_s':math.degrees(r),
                          'wp':step.waypoint_number,'xte_m':step.xte_m,
                          'true_xte_m':true_xte,'distance_to_wp_m':step.distance_m,
                          'cmd_surge':step.surge,'cmd_sway':step.sway,'cmd_yaw':step.yaw,'status':step.status})
        # Same client hardware.mix as deployable program, normalized command.
        norm=[(w-NEUTRAL)/gains.speed_limit for w in
              mix(step.surge,step.sway,step.yaw,gains.speed_limit)]
        T=params.nominal_per_thruster_N
        a=math.radians(params.thruster_angle_deg)
        fx=T*math.cos(a)*sum(norm)
        fy=T*math.sin(a)*(norm[0]+norm[1]-norm[2]-norm[3])
        if step.status in ('WP 정지 중','WP 헤딩 정렬'):
            # Effective low-speed lateral control authority is ASSUMED;
            # exact four-thruster azimuth and force curves are uncalibrated.
            fy += T*math.sin(a)*2.0*step.sway/gains.speed_limit
        mz=T*params.yaw_lever_m*(norm[0]-norm[1]+norm[2]-norm[3])
        # During pure-yaw ALIGN derive the *assumed* turning moment from
        # the actual four motor COMMAND WORDS, not an extra torque magically
        # created from the requested yaw value. This prevents the simulator
        # from hiding saturation / surge mixing. Still an uncalibrated model.
        if step.status == 'WP 헤딩 정렬':
            mz = T*params.yaw_lever_m*(norm[0]+norm[1]-norm[2]-norm[3])
        du=(fx-params.surge_linear_damping_N_per_mps*u-
            params.surge_quadratic_damping*u*abs(u))/params.mass_kg + v*r
        dv=(fy-params.sway_linear_damping_N_per_mps*v-
            params.sway_quadratic_damping*v*abs(v))/params.mass_kg - u*r
        dr=(mz-params.yaw_linear_damping_Nms_per_rad*r-
            params.yaw_quadratic_damping*r*abs(r))/params.izz_kgm2
        # semi-implicit integration for stability
        u+=du*DT;v+=dv*DT;r+=dr*DT
        if math.hypot(u,v)>5.0 or not math.isfinite(r):
            done='unstable';break
        yaw+=r*DT
        e+=(u*math.sin(yaw)+v*math.cos(yaw)+opt['current'][0])*DT
        n+=(u*math.cos(yaw)-v*math.sin(yaw)+opt['current'][1])*DT
        steps+=1
    return {'scenario':scenario,'seed':seed,'result':done,'time_s':round(t,1),
            'reached_wp':len(reached),'max_sog_knots':round(max_sog_knots,3),
            'max_body_speed_knots':round(max_body_speed_knots,3),'max_measured_xte_m':round(max_xte,3),
            'max_true_xte_m':round(max_actual_xte,3),
            'percent_measured_xte_over_1m':round(100*count_xte_over_1/max(1,steps),2),
            'percent_true_xte_over_1m':round(100*count_actual_over_1/max(1,steps),2),
            'percent_true_xte_over_2m':round(100*count_actual_over_2/max(1,steps),2),
            'wp_transitions':reached,
            'trace':trace if store_trace else []}


def run_suite(output=None, seeds=range(30), params=None, gains=None):
    params=params or VesselAssumptions()
    gains=gains or WPGains()
    reps={k:run(k,4,params,gains,store_trace=True) for k in SCENARIOS}
    stats={}
    for scenario in SCENARIOS:
        runs=[run(scenario,seed,params,gains) for seed in seeds]
        stats[scenario]={
            'runs':len(runs),'completed':sum(r['result']=='completed' for r in runs),
            'max_true_xte_m':max(r['max_true_xte_m'] for r in runs),
            'max_sog_knots':max(r['max_sog_knots'] for r in runs),
            'overspeed_2_kn_runs':sum(r['max_sog_knots']>2.0 for r in runs),
            'median_max_true_xte_m':sorted(r['max_true_xte_m'] for r in runs)[len(runs)//2],
            'runs_true_xte_over_1m':sum(r['max_true_xte_m']>1 for r in runs),
            'runs_true_xte_over_2m':sum(r['max_true_xte_m']>2 for r in runs),
            'percent_runs_within_2m':round(100*sum(r['max_true_xte_m']<=2.0 for r in runs)/len(runs),1),
            'median_duration_s':sorted(r['time_s'] for r in runs)[len(runs)//2],
            'timeout_count':sum(r['result']=='timeout' for r in runs),
            'safety_stop_count':sum(r['result']=='safety_stop' for r in runs),
        }
    result={'model':'Planar 3-DOF with estimated mass/yaw inertia + assumed four-thruster force and damping',
        'assumption_warning':'NOT identified vessel dynamics or calibrated thrust; cannot certify sea-trial XTE',
        'vessel':asdict(params)|{'estimated_izz_kgm2':params.izz_kgm2},
        'gains':asdict(gains),'dt_s':DT,'waypoints_east_north_m':ROUTE,'initial_east_north_m':[0,0],
        'WP_arrival_radius_m':gains.waypoint_radius_m,
        'xte_target_m':gains.xte_target_m,
        'wp_operating_speed_ceiling_kn':gains.speed_hard_limit_kn,
        'scenarios':SCENARIOS,'representative':{k:{k2:v for k2,v in run.items() if k2!='trace'} for k,run in reps.items()},
        'monte_carlo':stats}
    if output is not None:
        out=Path(output);out.mkdir(parents=True,exist_ok=True)
        (out/'SIMULATION_V3_5_3_1.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
        with (out/'SUMMARY.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f);w.writerow(['scenario','runs','completed','max_true_xte_m','median_max_true_xte_m','runs_true_xte_over_1m','runs_true_xte_over_2m','median_duration_s'])
            for name,v in stats.items():w.writerow([name]+[v[x] for x in ('runs','completed','max_true_xte_m','median_max_true_xte_m','runs_true_xte_over_1m','runs_true_xte_over_2m','median_duration_s')])
        for name,rep in reps.items():
            with (out/f'TRACE_{name}.csv').open('w',newline='',encoding='utf-8-sig') as f:
                tr=rep['trace'];w=csv.DictWriter(f,fieldnames=tr[0].keys());w.writeheader();w.writerows(tr)
        make_charts(reps,out)
    return result


def make_charts(reps,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(7,9),layout='constrained')
    plan=[(0,0)]+ROUTE
    ax.plot([p[0] for p in plan],[p[1] for p in plan],'--',label='Planned WP route',linewidth=2)
    for name,rep in reps.items():
        tr=rep['trace'];ax.plot([p['east_m'] for p in tr],[p['north_m'] for p in tr],label=name,linewidth=1.5)
    for index,p in enumerate(ROUTE,1):
        ax.add_patch(plt.Circle(p,2.0,fill=False,linestyle=':',alpha=.6))
        ax.annotate('WP'+str(index),p,xytext=(4,5),textcoords='offset points')
    ax.set_title('1500 kg USV / 2 m WP radius, align every leg (ASSUMED THRUST & DRAG)')
    ax.set(xlabel='East (m)',ylabel='North (m)');ax.set_aspect('equal',adjustable='box')
    ax.legend(fontsize=8,loc='lower center');ax.grid(alpha=.25)
    fig.savefig(out/'TRACKS_1500kg.png',dpi=155);plt.close(fig)
    fig,ax=plt.subplots(figsize=(11,4.5),layout='constrained')
    gains_2m=3.0
    for name,rep in reps.items():
        tr=rep['trace'];ax.plot([p['time_s'] for p in tr],[abs(p['true_xte_m']) for p in tr],label=name,linewidth=1.2)
    ax.axhline(gains_2m,ls='--',label='3 m CTE trigger')
    ax.set(xlabel='Time (s)',ylabel='Abs true XTE (m)',title='Path error against active leg (corner transitions included)')
    ax.legend(fontsize=8);ax.grid(alpha=.25)
    fig.savefig(out/'XTE_1500kg.png',dpi=155);plt.close(fig)

if __name__=='__main__':
    result=run_suite(HERE/'SIMULATION_1500kg')
    print(json.dumps(result['monte_carlo'],ensure_ascii=False,indent=2))
