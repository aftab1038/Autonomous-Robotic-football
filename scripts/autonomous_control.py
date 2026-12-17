#!/usr/bin/env python3
"""Camera-only RC football: planning, control, vision and first-to-three match."""
import math
import heapq
import time
import subprocess
import re
import numpy as np
import cv2

# Coordinates: image right = +x, image down = +y (metres).
GOAL = np.array([0., 1.58])
GOAL_LINE = 1.54
GOAL_HALF = .23
CAR_RADIUS = .14
BALL_RADIUS = .05
# Estimated from existing models; tune after measuring actual SDF geometry.
CAR_CLEAR = .27
BALL_CLEAR = .18
APPROACH = .27
CONTACT = .16
NAV_BALL = .205


def norm(v):
    return float(np.linalg.norm(v))


def unit(v):
    return v / max(norm(v), 1e-9)


def angle(v):
    return math.atan2(v[1], v[0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def segment_distance(a, b, p):
    d = b-a
    t = np.clip(np.dot(p-a,d)/max(np.dot(d,d),1e-12),0,1)
    return norm(a+t*d-p)


def clear_segment(a,b,obstacles,escape=True):
    for p,r in obstacles:
        if norm(a-p) < r and escape:
            # A conservative zone can overlap an object already. Allow only
            # non-inward movement, never demand impossible initial clearance.
            if np.dot(a-p,b-a) < -1e-8 or norm(b-p) <= norm(a-p)+1e-6:
                return False
        elif segment_distance(a,b,p) < r-1e-7:
            return False
    return True


def car_inside(p):
    return abs(p[0]) <= .84 and (abs(p[1]) <= 1.37 or
        (abs(p[0]) <= .17 and abs(p[1]) <= 1.49))


def ball_inside(p):
    return (abs(p[0]) <= .94 and abs(p[1]) <= 1.46) or (
        abs(p[0]) <= GOAL_HALF and abs(p[1]) <= 1.64)


def inside_segment(a,b,inside):
    return all(inside(a+(b-a)*t) for t in (.25,.5,.75,1.))


def route(a,b,obstacles,inside):
    """Visibility graph + Dijkstra. Waypoints surround inflated obstacles."""
    if not inside(b):
        return None
    if any(norm(b-p)<r-1e-7 for p,r in obstacles):
        return None
    def safe(x,y):
        return inside_segment(x,y,inside) and clear_segment(x,y,obstacles)
    if safe(a,b):
        return [b.copy()]
    nodes=[a,b]
    for p,r in obstacles:
        for i in range(16):
            t=i*math.tau/16
            q=p+(r+.065)*np.array([math.cos(t),math.sin(t)])
            if inside(q) and all(norm(q-o)>=s for o,s in obstacles):
                nodes.append(q)
    costs=[float('inf')]*len(nodes); prev=[-1]*len(nodes)
    costs[0]=0.; queue=[(0.,0)]
    while queue:
        cost,i=heapq.heappop(queue)
        if cost>costs[i]+1e-9: continue
        if i==1:
            path=[]
            while i:
                path.append(nodes[i].copy()); i=prev[i]
            return path[::-1]
        for j,q in enumerate(nodes):
            if j==i or j==0: continue
            nc=cost+norm(q-nodes[i])
            if nc<costs[j] and safe(nodes[i],q):
                costs[j]=nc; prev[j]=i; heapq.heappush(queue,(nc,j))
    return None


def car_obstacles(opponent):
    return [] if opponent is None else [(opponent,CAR_CLEAR)]


def ball_obstacles(opponent):
    return [] if opponent is None else [(opponent,BALL_CLEAR)]


def attack_valid(ball,d,length,opponent):
    """Check the ball sweep and car sweep separately."""
    end=ball+d*length
    stage=ball-d*APPROACH
    contact=ball-d*CONTACT
    car_end=end-d*CONTACT
    return (car_inside(stage) and car_inside(contact) and
        inside_segment(stage,car_end,car_inside) and
        inside_segment(ball,end,ball_inside) and
        clear_segment(stage,car_end,car_obstacles(opponent),False) and
        clear_segment(ball,end,ball_obstacles(opponent)))


def choose_attack(position,heading,ball,opponent,avoid=None):
    """Joint ball-route and car-approach planning, not blind recovery."""
    obstacles=car_obstacles(opponent)+[(ball,NAV_BALL)]
    bobs=ball_obstacles(opponent)
    # Funnel the ball toward the middle before entering the goal mouth.
    target=GOAL if abs(ball[0])<.095 or ball[1]<.95 or ball[1]>1.35 else np.array([0.,min(1.27,ball[1]-.02)])
    direct=unit(target-ball)
    # Route around opponent for the ball itself; account for car clearance
    # by planning a wider preferred lane when possible.
    wide=[] if opponent is None else [(opponent,.36)]
    desired=route(ball,target,wide,ball_inside)
    preferred=unit(desired[0]-ball) if desired else direct
    base=angle(preferred)
    options=[]
    for offset in [0]+[x for k in range(15,180,15) for x in (k,-k)]+[180]:
        a=base+math.radians(offset); d=np.array([math.cos(a),math.sin(a)])
        if avoid is not None and np.dot(d,avoid)>.94: continue
        for length in (.26,.14,.08,.05,.035):
            if length>norm(target-ball)+.025: continue
            if not attack_valid(ball,d,length,opponent): continue
            end=ball+d*length
            if norm(end-target)>norm(ball-target)+.08 and opponent is None: continue
            # Estimate remaining ball travel around the opponent. A lateral
            # push can beat a direct push when the opponent blocks the lane.
            future=route(end,target,wide,ball_inside)
            if future is None:
                future=route(end,target,bobs,ball_inside)
            if future is None: continue
            remaining=sum(norm(y-x) for x,y in zip([end]+future,future))
            stage=ball-d*APPROACH
            path=route(position,stage,obstacles,car_inside)
            if path is None: continue
            travel=sum(norm(y-x) for x,y in zip([position]+path,path))
            # Reward clearing the opponent's wider lane if starting inside it.
            clearance_gain=0 if opponent is None else min(.36,norm(end-opponent))-min(.36,norm(ball-opponent))
            score=remaining+(.10 if ball[1]>.95 else .32)*travel+.04*abs(wrap(angle(d)-heading))-.25*length-1.4*clearance_gain
            if ball[1]>.95: score+=.8*abs(end[0])
            options.append((score,d,length,path))
            break
    if not options: return None
    _,d,length,path=min(options,key=lambda x:x[0])
    return d,length,path


class Controller:
    """Pure state machine: only one committed action per update."""
    def __init__(self): self.reset()

    def reset(self):
        self.state='SEARCH'; self.path=[]; self.direction=None
        self.origin=None; self.opponent_at_plan=None; self.length=0.
        self.next_plan=0.; self.started=0.; self.avoid=None
        self.progress_at=0.; self.best=float('inf'); self.target=None
        self.reason='Waiting for tracking'; self.error=0.
        self.reverse=False

    def invalidate(self,now,reason,blacklist=False):
        if blacklist and self.direction is not None: self.avoid=self.direction.copy()
        self.direction=None; self.path=[]; self.target=None
        self.state='REPLAN'; self.reason=reason; self.next_plan=now+.20
        return 0.,0.

    def steer(self,p,h,q,speed=.15,reverse=False):
        e=wrap(angle(q-p)-h-(math.pi if reverse else 0.))
        self.error=e
        w=float(np.clip(-1.8*e,-1.0,1.0))
        v=0. if abs(e)>.20 else min(speed,max(.035,.9*norm(q-p)))
        return (-v if reverse else v),w

    def step(self,p,h,b,o,now):
        if abs(b[0])<=GOAL_HALF and abs(b[1])>=GOAL_LINE:
            self.state='GOAL'; return 0.,0.
        if self.direction is None:
            if now<self.next_plan: return 0.,0.
            self.next_plan=now+.4
            plan=choose_attack(p,h,b,o,self.avoid)
            if plan is None and self.avoid is not None:
                self.avoid=None; plan=choose_attack(p,h,b,o)
            if plan is None:
                self.state='BLOCKED'; self.reason='No safe attack; retrying'; return 0.,0.
            self.direction,self.length,self.path=plan
            self.origin=b.copy(); self.opponent_at_plan=None if o is None else o.copy()
            self.state='APPROACH'; self.started=now; self.progress_at=now; self.best=float('inf')
            self.reason='Committed attack'; self.avoid=None
        d=self.direction
        progress=float(np.dot(b-self.origin,d))
        if self.state=='PUSH' and progress>=self.length-min(.025,self.length*.25):
            return self.invalidate(now,'Dribble segment complete')
        if self.state!='PUSH' and norm(b-self.origin)>.055:
            return self.invalidate(now,'Ball moved')
        if ((o is None)!=(self.opponent_at_plan is None) or
            (o is not None and self.opponent_at_plan is not None and norm(o-self.opponent_at_plan)>.075)):
            return self.invalidate(now,'Opponent moved')
        stage=self.origin-d*APPROACH
        if now-self.started>35: return self.invalidate(now,'Plan timeout',True)
        # Dynamic short-range checks on every image, independent of replanning.
        obs=car_obstacles(o)
        if self.state=='APPROACH':
            while self.path and norm(p-self.path[0])<.035: self.path.pop(0)
            if norm(p-stage)<.045:
                self.state='ALIGN'; self.progress_at=now; self.best=float('inf')
            elif not self.path:
                self.path=[stage]
            if self.state=='APPROACH':
                q=self.path[0]; self.target=q
                if not clear_segment(p,q,obs+[(b,NAV_BALL)]) or not inside_segment(p,q,car_inside):
                    return self.invalidate(now,'Approach obstructed',True)
                # Reverse is useful if already in contact with the ball.
                reverse=norm(p-b)<NAV_BALL and abs(wrap(angle(q-p)-h))>math.pi/2
                metric=norm(p-q)+.10*abs(wrap(angle(q-p)-h-(math.pi if reverse else 0)))
                if metric<self.best-.008: self.best=metric; self.progress_at=now
                if now-self.progress_at>5: return self.invalidate(now,'Approach stalled',True)
                return self.steer(p,h,q,reverse=reverse)
        if self.state=='ALIGN':
            self.target=b
            e=wrap(angle(b-p)-h); self.error=e
            if norm(p-stage)>.10: return self.invalidate(now,'Alignment position changed',True)
            if abs(e)<.12:
                self.state='PUSH'; self.progress_at=now; self.best=-progress
            else:
                if now-self.progress_at>7: return self.invalidate(now,'Turn stalled',True)
                return 0.,float(np.clip(-1.8*e,-1.,1.))
        if self.state=='PUSH':
            self.target=self.origin+d*self.length
            rel=b-p; distance=norm(rel); e=wrap(angle(rel)-h); self.error=e
            lateral=abs(float(d[0]*rel[1]-d[1]*rel[0]))
            if distance>.43 or np.dot(rel,d)<=0 or lateral>.095 or abs(e)>.55:
                return self.invalidate(now,'Lost dribble alignment',True)
            # Aim toward ball with modest correction toward committed heading.
            forward=np.array([math.cos(h),math.sin(h)])
            nxt=p+forward*.045; ball_next=b+unit(rel)*min(.045,max(.012,self.length-progress))
            if (not car_inside(nxt) or not ball_inside(ball_next) or
                not clear_segment(p,nxt,obs) or
                not clear_segment(b,ball_next,ball_obstacles(o))):
                return self.invalidate(now,'Push lane blocked',True)
            if -progress<self.best-.012: self.best=-progress; self.progress_at=now
            # Allow time to close the initial gap before detecting a stalled push.
            if now-self.progress_at>6: return self.invalidate(now,'Ball not moving',True)
            steer=wrap(angle(d)-h)
            return (.12 if abs(e)<.25 else .045),float(np.clip(-1.4*e-.30*steer,-.7,.7))
        return 0.,0.


class Vision:
    def __init__(self): self.kernel=np.ones((3,3),np.uint8)
    def points(self,hsv,lo,hi,min_area=25):
        mask=cv2.inRange(hsv,np.array(lo),np.array(hi))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,self.kernel)
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        out=[]
        for c in contours:
            area=cv2.contourArea(c); m=cv2.moments(c)
            if area>=min_area and m['m00']:
                out.append((area,np.array([m['m10']/m['m00'],m['m01']/m['m00']])))
        return [p for _,p in sorted(out,key=lambda t:-t[0])]
    def observe(self,frame):
        h,w=frame.shape[:2]; self.center=np.array([w/2,h/2]); self.scale=w/(2*2.97*math.tan(1.35/2))
        hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
        def pts(lo,hi,area=25): return [(p-self.center)/self.scale for p in self.points(hsv,lo,hi,area)]
        balls=pts([5,140,100],[25,255,255],35)
        fronts=pts([140,120,80],[169,255,255]); rears=pts([80,130,100],[99,255,255])
        pairs=[(abs(norm(f-r)-.15),f,r) for f in fronts for r in rears if .09<=norm(f-r)<=.22]
        pair=min(pairs,key=lambda q:q[0]) if pairs else None
        blues=pts([105,130,70],[135,255,255]); whites=pts([0,0,180],[179,65,255])
        opponent=None
        if blues:
            blue=blues[0]
            possible=[q for q in whites if .10<=norm(q-blue)<=.20]
            opponent=(blue+min(possible,key=lambda q:abs(norm(q-blue)-.15)))/2 if possible else blue
        return (balls[0] if balls else None), (None if pair is None else (pair[1]+pair[2])/2), (None if pair is None else angle(pair[1]-pair[2])), opponent
    def pixel(self,p): return tuple(np.rint(self.center+p*self.scale).astype(int))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    from cv_bridge import CvBridge

    class Football(Node):
        def __init__(self):
            super().__init__('autonomous_football')
            self.bridge=CvBridge(); self.vision=Vision(); self.control=Controller()
            self.ai=self.create_publisher(Twist,'/autonomous_car/cmd_vel',10)
            self.manual=self.create_publisher(Twist,'/manual_car/cmd_vel',10)
            self.enabled=self.create_publisher(Bool,'/football/play_enabled',10)
            self.sub=self.create_subscription(Image,'/overhead_camera/image',self.image,qos_profile_sensor_data)
            self.timer=self.create_timer(.10,self.tick)
            self.score=[0,0]; self.phase='KICKOFF'; self.message='Waiting for center'; self.frame=None
            self.last=time.monotonic(); self.deadline=self.last+10; self.goal_count=0; self.command=(0.,0.)
            self.goal_side=None; self.center_count=0; self.last_opp=None; self.last_opp_time=0.
            cv2.namedWindow('RC Football Championship',cv2.WINDOW_NORMAL)
        def send(self,v=0.,w=0.):
            m=Twist(); m.linear.x=float(v); m.angular.z=float(w); self.ai.publish(m); self.command=(v,w)
        def gate(self,enabled):
            m=Bool(); m.data=enabled; self.enabled.publish(m)
            if not enabled: self.send(); self.manual.publish(Twist())
        def world(self,request):
            try:
                p=subprocess.run(['gz','service','-s','/world/football_arena/control','--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean','--timeout','3000','--req',request],capture_output=True,text=True,timeout=5)
                ok=p.returncode==0 and bool(re.search(r'data:\s*true',p.stdout))
                if not ok: self.get_logger().error(p.stdout+p.stderr)
                return ok
            except Exception as e: self.get_logger().error(str(e)); return False
        def reset(self):
            self.gate(False); self.control.reset(); self.center_count=0; self.goal_count=0; self.goal_side=None; self.last_opp=None
            if not self.world('reset: {all: true}') or not self.world('pause: false'):
                self.phase='ERROR'; self.message='Gazebo reset failed'; return
            self.phase='KICKOFF'; self.message='Returning to kickoff'; self.deadline=time.monotonic()+10
        def goal(self,side):
            self.score[side]+=1; self.gate(False)
            self.phase='FULL TIME' if self.score[side]>=3 else 'GOAL'
            self.message=('AI CAR' if side else 'MANUAL CAR')+(' WINS!' if self.phase=='FULL TIME' else ' SCORES!')
            if not self.world('pause: true'):
                self.phase='ERROR'; self.message='Pause failed; controllers stopped'
            self.deadline=time.monotonic()+3
            self.get_logger().info(f'{self.message} | {self.score[0]} - {self.score[1]}')
        def image(self,msg):
            try: frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8').copy()
            except Exception: self.gate(False); return
            now=time.monotonic(); self.last=now
            b,p,h,o=self.vision.observe(frame)
            if o is not None: self.last_opp=o; self.last_opp_time=now
            elif now-self.last_opp_time<.5: o=self.last_opp
            # No motion without both cars and ball reliably tracked.
            if self.phase=='KICKOFF':
                self.center_count=self.center_count+1 if b is not None and norm(b)<.12 else 0
                if self.center_count>=3:
                    self.phase='PLAYING'; self.message='First to 3'; self.control.reset()
            if self.phase=='PLAYING':
                side=None
                if b is not None and abs(b[0])<=GOAL_HALF and abs(b[1])>=GOAL_LINE: side=int(b[1]>0)
                self.goal_count=self.goal_count+1 if side is not None and side==self.goal_side else int(side is not None)
                self.goal_side=side
                if self.goal_count>=3: self.goal(side)
                elif b is not None and p is not None and o is not None:
                    self.gate(True); self.send(*self.control.step(p,h,b,o,now))
                else:
                    self.control.reset(); self.gate(False)
            else: self.gate(False)
            px=self.vision.pixel
            if b is not None: cv2.circle(frame,px(b),int(NAV_BALL*self.vision.scale),(0,140,255),1)
            if o is not None: cv2.circle(frame,px(o),int(CAR_CLEAR*self.vision.scale),(0,0,255),2)
            if p is not None:
                cv2.arrowedLine(frame,px(p),px(p+.19*np.array([math.cos(h),math.sin(h)])),(255,255,255),2)
                last=p
                for q in self.control.path:
                    cv2.line(frame,px(last),px(q),(255,255,0),2); last=q
            if self.control.target is not None: cv2.circle(frame,px(self.control.target),7,(0,255,255),2)
            if b is not None and self.control.direction is not None: cv2.arrowedLine(frame,px(b),px(b+.25*self.control.direction),(0,255,0),2)
            self.frame=frame
        def tick(self):
            now=time.monotonic()
            if self.phase=='GOAL' and now>=self.deadline: self.reset()
            elif self.phase=='KICKOFF' and now>=self.deadline: self.phase='ERROR'; self.message='Center not detected; press R'; self.gate(False)
            elif self.phase!='PLAYING' or now-self.last>.5:
                self.gate(False)
                if now-self.last>.5 and self.phase=='PLAYING': self.control.reset()
            if self.frame is None: return
            frame=self.frame.copy(); width=frame.shape[1]
            header=np.full((130,width,3),24,np.uint8)
            def text(s,x,y,color=(255,255,255),size=.65): cv2.putText(header,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,2,cv2.LINE_AA)
            text(f'MANUAL {self.score[0]}',15,30,(255,150,30),.85)
            text(f'AI {self.score[1]}',int(width*.77),30,(255,80,255),.85)
            text(self.phase+' | '+self.message,15,60,(0,255,255))
            text(f'{self.control.state}: {self.control.reason}',15,85)
            text(f'v={self.command[0]:.2f} w={self.command[1]:.2f} | R: new match | Q: quit',15,112)
            cv2.imshow('RC Football Championship',np.vstack([header,frame]))
            key=cv2.waitKey(1)&255
            if key==ord('r'): self.score=[0,0]; self.reset()
            elif key==ord('q'): self.gate(False); self.world('pause: true'); rclpy.shutdown()
    rclpy.init(); node=Football()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.gate(False)
        cv2.destroyAllWindows(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
