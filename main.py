import math,numpy as np

def fk(q,l=(1.,.7)):
    a,b=q;return np.array([l[0]*math.cos(a)+l[1]*math.cos(a+b),l[0]*math.sin(a)+l[1]*math.sin(a+b)])
def ik(x,y,l=(1.,.7)):
    a,b=l;c=(x*x+y*y-a*a-b*b)/(2*a*b)
    if abs(c)>1+1e-10:raise ValueError('Unreachable point')
    q2=math.acos(np.clip(c,-1,1));q1=math.atan2(y,x)-math.atan2(b*math.sin(q2),a+b*math.cos(q2));return q1,q2

def fuzzy(error,velocity):
    # Smooth triangular membership in negative, zero and positive regions.
    e=np.clip(error/.5,-1,1);v=np.clip(-velocity/1.5,-1,1)
    memberships=lambda z:np.array([max(-z,0),1-abs(z),max(z,0)])
    rules=np.array([[-5,-4,-2],[-2,0,2],[2,4,5]])
    return float(memberships(e)@rules@memberships(v))
def simulate(controller='pid',target=1.,dt=.01,seconds=5.):
    if controller not in ('pid','fuzzy') or dt<=0 or seconds<=dt:raise ValueError('Invalid simulation settings')
    q=v=integral=0.;rows=[]
    for t in np.arange(0,seconds,dt):
        error=target-q;integral=float(np.clip(integral+error*dt,-1,1));u=float(np.clip(6*error+integral-3*v,-5,5)) if controller=='pid' else fuzzy(error,v)
        v+=(u-.8*v)*dt;q+=v*dt;rows.append([t,q,v,u])
    return np.array(rows)
if __name__=='__main__':
    from pathlib import Path
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    Path('outputs').mkdir(exist_ok=True)
    for controller in ['pid','fuzzy']:
        r=simulate(controller);plt.plot(r[:,0],r[:,1],label=controller);print(controller,'final error',abs(1-r[-1,1]))
    plt.axhline(1,linestyle='--',label='target');plt.xlabel('Time (s)');plt.ylabel('Angle (rad)');plt.legend();plt.savefig('outputs/controller_comparison.png')
