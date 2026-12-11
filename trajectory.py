import numpy as np
from main import fk,ik

def jacobian(q,l=(1.,.7)):
    a,b=q
    return np.array([[-l[0]*np.sin(a)-l[1]*np.sin(a+b),-l[1]*np.sin(a+b)],[l[0]*np.cos(a)+l[1]*np.cos(a+b),l[1]*np.cos(a+b)]])
def damped_velocity(q,v,damping=.08,max_speed=2.0):
    if damping<=0 or max_speed<=0:raise ValueError("Positive damping and speed required")
    j=jacobian(q);dq=j.T@np.linalg.solve(j@j.T+damping**2*np.eye(2),np.asarray(v))
    norm=np.max(np.abs(dq))
    if norm>max_speed:dq=dq*(max_speed/norm)
    return dq
def track(dt=.01,seconds=8):
    if not 0<dt<=.05 or not 1<=seconds<=60:raise ValueError("Invalid horizon")
    center=np.array([.9,.35]);radius=.2;omega=2*np.pi/4
    q=np.array(ik(*(center+[radius,0])),dtype=float);rows=[]
    for t in np.arange(0,seconds,dt):
        desired=center+radius*np.array([np.cos(omega*t),np.sin(omega*t)])
        feed=radius*omega*np.array([-np.sin(omega*t),np.cos(omega*t)])
        position=fk(q);dq=damped_velocity(q,feed+5*(desired-position))
        rows.append([t,*desired,*position,*q,*dq,float(np.linalg.norm(desired-position))])
        q=q+dt*dq
    return np.array(rows)
def evaluate():
    r=track();return {"samples":len(r),"tracking_rmse":float(np.sqrt(np.mean(r[:,-1]**2))),"peak_tracking_error":float(r[:,-1].max()),"peak_joint_speed":float(np.abs(r[:,7:9]).max()),"scope":"Ideal planar numerical trajectory; not clinical robotics."}
if __name__=="__main__":
    import json
    print(json.dumps(evaluate(),indent=2))
