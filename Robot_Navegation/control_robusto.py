"""Small deterministic control helpers. Units mm, s, rad; visual y is right."""
import math

def clamp(x, lo, hi): return max(lo,min(hi,x))

def lateral(error_cm, max_v=50., dead_cm=3., gain=4., horizon=.45, min_v=0.):
    """Optional calibrated minimum velocity; a separate bounded pulse limits travel.
    True plant dead zone must be measured, not hidden by integrating commands.
    """
    e=abs(error_cm)
    if e<=dead_cm: return 0.
    return math.copysign(min(max_v,max(min_v,min(gain*(e-dead_cm),10*(e-dead_cm)/horizon))),error_cm)

def vision_pulse(error_cm, v, max_s=.18, dead_cm=3.):
    if not v: return 0.
    return min(max_s,max(0.,(abs(error_cm)-dead_cm)*10/abs(v)*.5))

def approach_error(y_cm, yaw_deg, x_cm, offset=15.):
    p=math.radians(yaw_deg)
    return (x_cm+offset)*math.sin(p)+y_cm*math.cos(p)

def twist_step(x,y,theta,vx,vy,w,dt):
    """Exact SE(2) integration for constant body twist."""
    a=w*dt
    if abs(w)<1e-8: dx,dy=vx*dt,vy*dt
    else:
        dx=(vx*math.sin(a)+vy*(math.cos(a)-1))/w
        dy=(vx*(1-math.cos(a))+vy*math.sin(a))/w
    c,s=math.cos(theta),math.sin(theta)
    return x+c*dx-s*dy,y+s*dx+c*dy,theta+a

def tramo(n, signo_vy=-1, samples=60):
    if not n.w: return [(n.x*i/samples,0.,0.) for i in range(samples+1)]
    duration=abs(n.theta/n.w)
    return [twist_step(0,0,0,n.vx,n.vy*signo_vy,n.w,duration*i/samples) for i in range(samples+1)]


class LateralPulse:
    """Bounded, visually remeasured lateral motion. No assumed encoder feedback."""
    MIN_SPEED = 65.0
    MAX_SPEED = 100.0
    MIN_TIME = .35
    MAX_TIME = .65
    SETTLE_TIME = .25
    def __init__(self):
        self.reset()
    def reset(self):
        self.last_error = None
        self.stalls = 0
        self.attempts = 0
        self.wrong = 0
    def plan(self, error_cm, minimum=65., dead_cm=3.):
        if not math.isfinite(error_cm):
            raise RuntimeError('Error Y no finito')
        if abs(error_cm) <= dead_cm:
            self.reset()
            return 0., 0.
        if self.last_error is not None:
            same_side = error_cm * self.last_error > 0
            self.wrong = self.wrong+1 if same_side and abs(error_cm)-abs(self.last_error)>1.2 else 0
            if error_cm * self.last_error < 0 or abs(self.last_error)-abs(error_cm) >= .65:
                self.stalls = 0
            else:
                self.stalls += 1
        if self.stalls >= 6 or self.attempts >= 40:
            raise RuntimeError('Alineacion Y sin progreso visual: comprobar motores, sentido y alimentacion')
        speed = clamp(float(minimum) + 10*(self.stalls//2), 50., self.MAX_SPEED)
        # Allow startup torque; target only part of remaining error.
        duration = clamp(.10 + .65*max(0.,abs(error_cm)-dead_cm/2)*10/speed, self.MIN_TIME, self.MAX_TIME)
        self.last_error = error_cm
        self.attempts += 1
        return math.copysign(speed,error_cm), duration
