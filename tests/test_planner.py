"""Offline kinematic tests, not Gazebo physics tests."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from autonomous_control import *


def simulate(p,b,o,move=False):
    p,b,o=map(lambda x:np.array(x,dtype=float),(p,b,o))
    c=Controller(); h=math.pi/2; dt=.1
    for i in range(2500):
        if move and i==130: o=np.array([.45,.72])
        v,w=c.step(p,h,b,o,i*dt)
        assert abs(v)<=.151 and abs(w)<=1.001
        h=wrap(h-w*dt); f=np.array([math.cos(h),math.sin(h)])
        pn=p+v*dt*f
        # Idealized contact: ball slides with the bumper once in range.
        if v>0 and norm(b-pn)<CONTACT and np.dot(b-p,f)>0:
            b=b+v*dt*f
        p=pn
        if c.state=='GOAL': return i*dt,b
    return None,b


def main():
    assert not clear_segment(np.array([-1.,0]),np.array([1.,0]),[(np.zeros(2),.2)])
    assert clear_segment(np.array([.1,0]),np.array([.3,0]),[(np.zeros(2),.2)])
    assert not clear_segment(np.array([.1,0]),np.array([0.,0]),[(np.zeros(2),.2)])
    v=Vision(); frame=np.zeros((720,1280,3),np.uint8)
    # Synthetic BGR marker images, separated by 0.15 m.
    cv2.circle(frame,(640,360),10,(0,140,255),-1)
    cv2.rectangle(frame,(625,220),(655,228),(255,0,255),-1)
    cv2.rectangle(frame,(625,261),(655,269),(255,255,0),-1)
    cv2.rectangle(frame,(625,500),(655,508),(255,0,0),-1)
    cv2.rectangle(frame,(625,541),(655,549),(255,255,255),-1)
    ball,p,h,o=v.observe(frame)
    assert ball is not None and p is not None and o is not None
    assert norm(ball)<.01
    print('PASS: geometry and synthetic marker detection')
    cases=[('clear lane',[0,-.7],[0,0],[.7,.7],False),
           ('opponent blocks goal',[0,-.7],[0,0],[0,.7],False),
           ('ball close to opponent',[0,-.2],[0,.48],[0,.76],False),
           ('offset ball',[ -.05,.1],[.38,.7],[0,.76],False),
           ('car initially ahead of ball',[0,.7],[0,0],[.5,.5],False),
           ('opponent changes position',[0,-.7],[0,0],[0,.7],True)]
    for name,p,b,o,m in cases:
        t,ball=simulate(p,b,o,m)
        print(f'{"PASS" if t is not None else "FAIL"}: {name}; simulated time={t}; ball={ball.round(3)}',flush=True)
        assert t is not None,name

if __name__=='__main__': main()
