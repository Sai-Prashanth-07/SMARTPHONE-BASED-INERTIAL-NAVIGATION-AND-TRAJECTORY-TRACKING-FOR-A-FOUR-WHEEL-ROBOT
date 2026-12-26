"""Relative path, phone ENU metres, clockwise headings from north."""
import math as m
from itertools import pairwise

SPEED = 0.30
YAW = 0.50
TOL = 0.10
CROSS_TRACK_LIMIT = 1.00  # beyond this the position no longer describes the path
NUDGE = .8      # seconds of driving that frees a stuck pivot
FAST_TURN = 70  # degrees per second. Ease off above this rate
LOOKAHEAD = 0.30
TURN = 25       # degrees. Smaller bends are driven through without a stop.
COAST_TIME = .12  # seconds of turning left after a stop command, from the logs


def wrap(a):
    return m.atan2(m.sin(a), m.cos(a))


def enu(lat, lon, origin):
    # Local tangent approximation over the short test course
    p = m.radians(origin[0])
    w = 1 - 0.00669437999014 * m.sin(p)**2
    return (m.radians(lon-origin[1])*6378137*m.cos(p)/m.sqrt(w),
            m.radians(lat-origin[0])*6335439.327/w**1.5)


def validate(points):
    if not isinstance(points, list) or not 2 <= len(points) <= 101:
        raise ValueError("Use 2–101 points")
    route = []
    for point in points:
        if not isinstance(point, dict) or not all(
                type(point.get(k)) in (int, float) and abs(point[k]) <= 100 for k in ('x','y')):
            raise ValueError("Invalid coordinates")
        route.append(complex(point['x'], point['y']))
    lengths = [abs(b-a) for a,b in pairwise(route)]
    if min(lengths) < .16:
        raise ValueError("A segment is under 16 cm. Redraw more smoothly or use a preset.")
    if sum(lengths) > 5:
        raise ValueError("Use a route of at most 5 m")
    return route


class Tracker:
    """Drive a leg, turn on the spot while still rolling, stop, drive the next.

    The robot hardly steers while driving and may stick when a pivot starts
    from standstill. Every real change of direction is therefore a pivot that
    begins out of forward motion, and a pivot always ends in a short stop.
    """
    def __init__(self, route, pose):
        self.route = route
        self.zero = complex(*pose[:2])
        self.first = route[0]
        delta = route[1]-route[0]
        angle = m.atan2(delta.real, delta.imag) - pose[2]
        self.rotation = complex(m.cos(angle), m.sin(angle))
        self.lengths = [abs(b-a) for a,b in pairwise(route)]
        self.i = 0
        self.phase = 'drive'
        self.progress = 0
        self.error = self.angle = 0
        self.position = [self.first.real,self.first.imag]
        self.until = self.changed = 0
        self.turning = False
        self.turn_started = None
        self.turn_side = self.turn_best = self.stalls = 0
        self.nudge_until = 0
        self.can_ease = False  # firmware that scales a pivot by its yaw command

    def bend(self):
        """Clockwise change of direction at the end of this leg, in degrees."""
        a,b,c = self.route[self.i:self.i+3]
        ratio = (c-b)/(b-a)
        return -m.degrees(m.atan2(ratio.imag,ratio.real))

    def aim(self, z, h):
        """Heading error towards a point ahead on the line of this leg."""
        a,b = self.route[self.i:self.i+2]
        leg = (b-a)/abs(b-a)
        along = max(0,((z-a)/leg).real)
        delta = (a+(along+LOOKAHEAD)*leg-z)*self.rotation
        return wrap(m.atan2(delta.real,delta.imag)-h),abs(delta)

    def nudge(self, now):
        """Roll forward in an arc, so the next pivot starts out of motion."""
        self.nudge_until = self.changed = now+NUDGE

    def turn(self, z, h, now):
        e = self.aim(z,h)[0]
        if self.turn_started is None:
            self.turn_started = self.changed = now
            self.turn_side = m.copysign(1,e)
            self.turned = self.turn_best = 0  # measured rotation, in degrees
            self.turn_seen = h,now
            self.turn_rate = 0
            self.phase = 'pivot'
        elif abs(e) > m.radians(150) and e*self.turn_side < 0:
            e += m.copysign(2*m.pi,self.turn_side)  # keep turning one way round
        if h != self.turn_seen[0]:
            old,then = self.turn_seen
            step = m.degrees(wrap(h-old))*self.turn_side
            self.turned += step
            self.turn_rate = max(0,step/max(.05,now-then))
            self.turn_seen = h,now
        self.angle = round(m.degrees(e),2)
        size = abs(self.angle)
        if now < self.nudge_until and size > TURN:
            return SPEED,m.copysign(YAW,e)
        # Stop early by the angle the robot still coasts at this turn rate.
        # Stop as well just past the target, instead of reversing the pivot.
        if size <= 3+min(20,self.turn_rate*COAST_TIME) or (size < TURN and e*self.turn_side < 0):
            self.turning = False
            self.turn_started = None
            self.phase = 'exit'
            self.until = now+.5
            return 0,0
        # Judge the pivot by rotation alone. The angle to the path also moves
        # when the position drifts.
        if self.turned < self.turn_best-40:
            raise RuntimeError("Robot turns the wrong way. Check left/right drive and heading.")
        if self.turned > self.turn_best+3:
            self.turn_best = self.turned
            self.changed = now
        elif now-self.changed >= 1.2:
            self.stalls += 1  # the server answers with more PWM or a nudge
            self.changed = now
        ease = .65 if self.can_ease and self.turn_rate > FAST_TURN else 1
        return 0,m.copysign(YAW*ease,e)

    def next_leg(self):
        self.i += 1
        self.progress = round(100*sum(self.lengths[:self.i])/sum(self.lengths),1)

    def step(self, pose, now):
        x,y,h = pose
        z = (complex(x,y)-self.zero)/self.rotation + self.first
        self.position = [z.real,z.imag]
        self.heading = (m.degrees(h + m.atan2(self.rotation.imag,self.rotation.real)))%360
        while True:
            a,b = self.route[self.i:self.i+2]
            length = self.lengths[self.i]
            final = self.i == len(self.lengths)-1
            projection = ((z-a)/(b-a)).real
            t = max(0,min(1,projection))
            # Past the end plane, measure sideways error from the leg's line.
            self.error = abs(z-(a+max(t,projection)*(b-a)))
            if self.error > CROSS_TRACK_LIMIT:
                raise RuntimeError(f'Off path. The phone puts the robot {self.error:.2f} m from the line')
            self.progress = round(min(99.9,100*(sum(self.lengths[:self.i])+t*length)/sum(self.lengths)),1)
            if self.turning:
                return self.turn(z,h,now)
            remaining = (1-projection)*length
            bend = 0 if final else self.bend()
            if final or abs(bend) >= TURN or remaining > .05:
                break
            self.next_leg()  # shallow bend: keep rolling into the next leg
        if final and (remaining <= 0 or abs(b-z) <= min(TOL,.30*length)):
            self.phase = 'finished'
            self.progress = 100
            self.angle = 0
            return None
        if self.phase == 'exit':
            if now < self.until:
                return 0,0
            self.phase = 'drive'
        # Corner. Slow into it with differential steering, then pivot out of
        # that motion so the wheels never start the pivot from standstill.
        near = min(.18,.35*length)
        if abs(bend) >= TURN and remaining <= near:
            if self.phase != 'entry':
                self.phase = 'entry'
                self.until = now+.50
                self.entry_from = remaining
            self.angle = round(bend,2)
            if (abs(bend) >= 50 and remaining > .045 and now < self.until and
                    self.entry_from-remaining < .075):
                return .15,m.copysign(YAW,bend)
            self.next_leg()
            self.turning = True
            return self.turn(z,h,now)
        self.phase = 'drive'
        e,reach = self.aim(z,h)
        self.angle = round(m.degrees(e),2)
        # Close to the end of a leg the next turn or the finish comes first.
        if abs(self.angle) > TURN and (remaining > .25 or abs(self.angle) > 60):
            self.turning = True
            return self.turn(z,h,now)
        speed = SPEED
        if final or abs(bend) >= TURN:
            speed = min(SPEED,max(.16,1.5*abs(b-z)))
        return speed,max(-YAW,min(YAW,2*speed*m.sin(e)/max(.05,reach)))


def advance(pose, cmd, dt=.1):
    x,y,h = pose
    v,w = cmd
    mid = h+w*dt/2
    return x+v*dt*m.sin(mid),y+v*dt*m.cos(mid),wrap(h+w*dt)
