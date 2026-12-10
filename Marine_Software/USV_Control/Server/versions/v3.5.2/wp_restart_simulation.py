"""Operational reroute regression and assumed 500-kg vessel simulation.

Reuses shipped WPController and Navigation client's unchanged thruster mixer.
Physical speed/CTE numbers depend on unmeasured thrust and drag and DO NOT
validate field operation.  Restart equivalence compares fresh-vs-reused state
at the same GNSS/INS pose under follow, brake and align interruption.
"""
from pathlib import Path
import json, math
from wp_guidance import WPController, NavSample, move_ne
from wp_vessel_simulation import run_suite, HOME

HERE=Path(__file__).resolve().parent

def p(e,n): return move_ne(HOME,e,n)
def nav(e=0,n=0,yaw=0,t=0,sog=.1): return NavSample(*p(e,n),yaw,True,t,sog)

def restart_equivalence():
    cases=[]
    for phase in ('follow','brake','align'):
        for yaw in (0.,30.,60.,90.,180.):
            for offset in (-.4,0.,.4):
                old=WPController()
                old.start([p(0,10),p(12,10)],nav(t=0),now=0)
                if phase in ('brake','align'):
                    old.step(nav(e=0,n=8.5,t=.1,sog=.8),now=.1)
                else:
                    old.step(nav(e=offset,n=.2,t=.1),now=.1)
                if phase=='align':
                    for t in (.2,.6,1.1):old.step(nav(n=8.5,t=t,sog=.1),now=t)
                assert old.phase==phase,(phase,old.phase)
                old.stop('운용자 경로 변경')
                current=nav(e=offset,n=8.5,yaw=yaw,t=20,sog=.1)
                route=[p(12,25),p(30,25)]
                old.start(route,current,now=20)
                fresh=WPController()
                fresh.start(route,current,now=20)
                next_s=nav(e=offset,n=8.6,yaw=yaw,t=20.1,sog=.1)
                a=old.step(next_s,now=20.1)
                b=fresh.step(next_s,now=20.1)
                assert a==b,(phase,yaw,offset,a,b)
                assert old.phase=='follow' and old.index==0
                cases.append({'previous_phase':phase,'yaw_deg':yaw,'offset_e_m':offset,
                              'new_wp':a.waypoint_number,'status':a.status,
                              'surge':a.surge,'sway':a.sway,'yaw':a.yaw,'match_fresh_controller':True})
    return {'checked':len(cases),'passed':len(cases),'phases':['follow','brake','align'],
            'result':'All new-route first commands equal fresh-controller outputs',
            'cases':cases}

def main():
    output=HERE/'SIMULATION_v3_5_2'
    output.mkdir(exist_ok=True)
    repeat=restart_equivalence()
    (output/'WP_RESTART_CHECK.json').write_text(json.dumps(repeat,indent=2,ensure_ascii=False),encoding='utf8')
    # Re-run the supplied 500-kg 3DOF vessel assumptions without changing the
    # WP guidance gains; this is a regression, NOT thruster identification.
    model=run_suite(seeds=range(8))
    (output/'500KG_WP_REGRESSION.json').write_text(json.dumps(model,indent=2,ensure_ascii=False),encoding='utf8')
    summary={'software_restart_cases':repeat['checked'],
             'software_restart_passed':repeat['passed'],
             'assumed_mass_kg':500,'wp_radius_m':2,'xte_target_m':2,
             'monte_carlo_seeds_per_condition':8,
             'monte_carlo':model['monte_carlo'],
             'limitations':'Assumed motor force, damping, yaw inertia. Not a physical sea trial or real closed-loop gain validation.'}
    (output/'SUMMARY.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf8')
    print(json.dumps(summary,indent=2,ensure_ascii=False))

if __name__=='__main__': main()
