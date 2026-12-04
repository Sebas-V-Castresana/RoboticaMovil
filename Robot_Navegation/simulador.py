"""I2C and camera simulation; never opens hardware. Simplified sensor/plant model."""
import math, struct, time
import numpy as np
import cv2
from control_robusto import twist_step

class BusSim:
    def __init__(self,*_): self.cmd=(0,0,0); self.pose=(0.,0.,0.); self.t=time.monotonic(); self.angle=45; self.direction=3; self.last_scan=0; self.packet=(200,999,200,45); self.closed=False
    def close(self): self.closed=True; self.cmd=(0,0,0)
    def i2c_rdwr(self,msg):
        now=time.monotonic(); self.pose=twist_step(*self.pose,self.cmd[0],-self.cmd[1],self.cmd[2],now-self.t); self.t=now
        if msg.addr==0x65:
            if msg.flags&1:
                if hasattr(msg,'buf'): msg.buf[0]=1
                else: msg[0]=1
            else:
                x,y,w=struct.unpack('>hhh',bytes(list(msg))); self.cmd=(x,y,w/100.)
            return
        if now-self.last_scan>=.21:
            self.last_scan=now; self.angle+=self.direction
            if self.angle in (45,135): self.direction=-self.direction
            # fixed circular obstacle at 700 mm ahead; wall distances not modeled
            out=[]
            for off,k in [(-90,30/18),(0,30/34),(90,30/14)]:
                a=self.pose[2]+math.radians(-(-(self.angle-90)+off)); dx=700-self.pose[0]; dy=0-self.pose[1]
                along=dx*math.cos(a)+dy*math.sin(a); perp=abs(-dx*math.sin(a)+dy*math.cos(a))
                d=along-math.sqrt(max(0,90**2-perp**2)) if along>0 and perp<90 else 1600
                out.append(max(0,min(999,int(d/(10*k)))))
            self.packet=(*out,self.angle)
        for i,b in enumerate(struct.pack('>HHHB',*self.packet)):
            if hasattr(msg,'buf'): msg.buf[i]=b
            else: msg[i]=b

class CameraSim:
    def __init__(self,*_): self.val={}; self.closed=False
    def set(self,p,v): self.val[p]=v; return True
    def get(self,p): return self.val.get(p,0)
    def getBackendName(self): return 'V4L2'
    def read(self):
        time.sleep(.066)
        frame=np.full((720,1280,3),42,np.uint8)
        # synthetic static cones: preview only, not a dynamic camera/mission simulator
        for x in [420,860]:
            cv2.fillConvexPoly(frame,np.array([[x-10,270],[x+10,270],[x+64,470],[x-64,470]],np.int32),(0,115,255)); cv2.rectangle(frame,(x-68,470),(x+68,480),(0,115,255),-1)
        return True,cv2.rotate(frame,cv2.ROTATE_180)
    def release(self): self.closed=True
