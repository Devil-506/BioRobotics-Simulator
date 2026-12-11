import numpy as np
from main import fk,ik,simulate

def metrics(controller,target,dt):
    r=simulate(controller,target=target,dt=dt,seconds=10)
    e=np.abs(target-r[:,1]);outside=np.flatnonzero(e>.02*abs(target))
    settle=None if len(outside) and outside[-1]==len(e)-1 else float(r[outside[-1]+1,0]) if len(outside) else 0.
    return {'controller':controller,'target_rad':target,'dt_s':dt,'rmse_rad':float(np.sqrt(np.mean(e**2))),'final_error_rad':float(e[-1]),'settling_time_2pct_s':settle,'peak_abs_torque':float(np.abs(r[:,3]).max()),'integrated_abs_error':float(e.sum()*dt)}
def evaluate():
    runs=[metrics(c,target,dt) for c in ('pid','fuzzy') for target in (-1.5,-.5,.5,1.5) for dt in (.01,.005)]
    errors=[]
    for a in np.linspace(-2,2,9):
        for b in np.linspace(.1,2.5,9):
            p=fk((a,b));errors.append(float(np.linalg.norm(fk(ik(*p))-p)))
    return {'controller_runs':runs,'kinematic_roundtrips':len(errors),'max_kinematic_error':max(errors),'warning':'Idealized scalar joint control and separate two-link geometric model; no real actuator, biomechanics or physical safety validation.'}

if __name__=='__main__':
    import json
    print(json.dumps(evaluate(),indent=2,allow_nan=False))
