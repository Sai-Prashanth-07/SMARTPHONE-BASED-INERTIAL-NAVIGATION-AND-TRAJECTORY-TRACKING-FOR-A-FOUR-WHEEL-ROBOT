import asyncio, json, math, time, secrets, sys, ipaddress
from contextlib import asynccontextmanager
from pathlib import Path
from collections import deque
from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse
import uvicorn
from navigation import SPEED, Tracker, advance, validate, enu, wrap
from ble_controller import ble, LinkDelay
from accuracy import AccuracyTest

ROOT = Path(__file__).parent
clock = time.monotonic
MOTORS = False
BENCH = False
ALL_CONTROLS = False
PORTS = []
VARIANT = 'B'
PHONE_FRESH = .35
# Wi-Fi can hold phone packets back and then deliver them in one burst.
# A running trajectory may ride out such a delay for at most COAST_MAX, and
# for less near a corner, the finish or the end of a turn. See coast_limit.
COAST_MAX = 1.0
COAST_TURN = 1.6  # rad/s, assumed upper bound on the real pivot rate
PIVOT_STEP = 20
NUDGES = 3           # Rolling restarts of one stuck pivot at the PWM limit
ROLL_OUT = .35       # Seconds the robot may still roll after driving stops
LINK_RETRIES = 5     # Late Bluetooth commands in a row, less than 3 s apart
PIVOT_MAX = 0     # set by --pivot-max, never above it
PROGRESS_LIMIT = 2.5  # healthy logged launches needed up to 1.4 s
LIVE_TURN_BUDGET = 12.0  # a sharp zigzag corner takes about 8 s
PULSES = {'straight':((.30,0),1.),'backward':((-.30,0),5.),'left':((0,-.5),.60),'right':((0,.5),.60)}
PHONE = None      # only set by --phone-only. Otherwise any network address works.
PHONE_HINT = None
ALLOWED = {'index.html','style.css','map.js','path.js','telemetry.js',
           'trajectory_plan.js','robot_control.js','georeference.js','accuracy.js'}


class Receiver(asyncio.DatagramProtocol):
    last = latitude = longitude = gap = None
    source = None
    stamp = None
    count = 0
    good = 0
    fault = ''
    anchor = None
    pose = None
    speed = 0

    # Reacquire on a separate stream of consistent samples so one old
    # accepted pose cannot permanently lock the receiver.
    candidate = None
    candidate_count = 0
    reacquisitions = 0
    raw_packets = wrong = dropped = 0
    sender = port = None
    issue = rejection = ""

    def __init__(self):
        self.run_measurement = None
        self.session = None
        self.motion = None
        self.old_sessions = deque(maxlen=16)
        self.position_samples = deque(maxlen=120)
        self.raw_pose = None
        self.raw_speed = None
        self.raw_stamp = None
        self.raw_received = None
        self.motion_anchor = None
        self.last_position_change = None
        # Mode 1 (GPS) or mode 2 (INS) as selected on the phone. Both tracks
        # are kept side by side; pose always follows the selected mode.
        self.mode = None
        self.tracks = dict(ins=None,gps=None)
        self.gps_info = None

    @staticmethod
    def track(block):
        """Optional second position. A bad one never spoils the packet."""
        if not isinstance(block,dict):
            return None
        p = block.get('east_m'),block.get('north_m')
        if not all(type(v) in (int,float) and math.isfinite(v) and abs(v)<100000 for v in p):
            return None
        return p

    def record_position(self, pose, stamp, now, reacquired=False):
        if reacquired or (self.position_samples and stamp <= self.position_samples[-1][0]):
            self.position_samples.clear()
            self.motion_anchor = None
        self.position_samples.append((stamp,pose[:2]))
        if self.run_measurement is not None:
            self.run_measurement.observe(pose, stamp, reacquired)
        while len(self.position_samples)>1 and stamp-self.position_samples[0][0] > 1_200_000_000:
            self.position_samples.popleft()
        if self.motion_anchor is None or math.dist(self.motion_anchor,pose[:2]) >= .02:
            self.motion_anchor = pose[:2]
            self.last_position_change = now

    def motion_metrics(self):
        derived = None
        if len(self.position_samples) >= 2:
            t0,p0 = self.position_samples[0]
            t1,p1 = self.position_samples[-1]
            dt = (t1-t0)/1e9
            if dt >= .4:
                derived = math.dist(p0,p1)/dt
        return dict(server_rev="R5", phone_rev="R5" if self.session else None,
                    session=self.session,motion=self.motion,position_speed_mps=derived,
                    localization=self.mode,tracks=self.tracks,gps=self.gps_info,
                    position_unchanged_s=round(clock()-self.last_position_change,2)
                    if self.last_position_change is not None else None,
                    raw_pose=self.raw_pose,raw_speed_mps=self.raw_speed,
                    raw_timestamp_ns=self.raw_stamp,
                    raw_age_ms=round((clock()-self.raw_received)*1000)
                    if self.raw_received is not None else None)

    def diagnostic(self):
        if not self.raw_packets:
            return "No UDP. Check Android export, laptop IP and firewall."
        if self.ready():
            return "Localization streaming"
        if self.raw_packets == self.wrong:
            return f"Phone is at {self.sender}, but --phone-only allows {PHONE}. Restart without --phone-only."
        if self.candidate_count:
            return f"Reacquiring localization: {self.candidate_count}/10 consistent packets"
        if self.last is None:
            return self.rejection
        if clock()-self.last>=.35:
            return "Phone stale. Check sender, timestamps and export."
        return self.issue or "Waiting for ten stable packets"

    def datagram_received(self, raw, address, port=5005):
        self.raw_packets += 1
        self.sender = address[0]
        ip = address[0]
        # The phone may come back with another address after a network change.
        # Follow it once the old address is silent, but never during a run.
        released = not run.active and (self.last is None or clock()-self.last >= 2.0)
        if (PHONE and ip != PHONE) or (self.source and ip != self.source and not released):
            self.wrong += 1
            return
        if self.port and self.port!=port and (run.active or (self.last is not None and clock()-self.last<PHONE_FRESH)):
            self.dropped += 1
            self.rejection = 'Second UDP stream ignored'
            return
        if len(raw)>4096:
            self.dropped += 1
            self.rejection = "Oversize packet"
            return
        try:
            d = json.loads(raw)
            if not isinstance(d,dict):
                raise ValueError()
            gps_mode = d.get('engine')=='GPS'
            local = gps_mode or d.get('engine')=='R5'
            session = None
            motion = None
            if local:
                session = d['session']
                motion = d['motion']
                east,north = d['east_m'],d['north_m']
                if (not isinstance(session,str) or not 1<=len(session)<=64
                        or motion not in ('rolling','brake','pivot','still','inertial','gps')
                        or not all(type(v) in (float,int) and math.isfinite(v)
                                   and abs(v)<(100000 if gps_mode else 10000) for v in (east,north))):
                    raise ValueError()
            stamp,lat,lon,h,s = [d[k] for k in ('timestamp_ns','latitude','longitude','heading_deg','speed_mps')]
            if not all(type(n) in (int,float) and math.isfinite(n) for n in (stamp,lat,lon,h,s)):
                raise ValueError()
            if not (stamp>=0 and abs(lat)<=90 and abs(lon)<=180 and abs(h)<=360 and 0<=s<=10):
                raise ValueError()
        except (KeyError,ValueError,TypeError,OverflowError,RecursionError):
            self.dropped += 1
            self.rejection = "Check JSON fields, units and numeric ranges"
            return
        now = clock()
        riding = run.active and run.state=='running' and run.mode in ('live','shadow')
        stale = self.last is not None and now-self.last >= (COAST_MAX if riding else PHONE_FRESH)
        # A phone reboot can restart its timestamp clock. Only recover a
        # new time epoch when no physical trajectory or pulse is in motion.
        timestamp_reset = (self.stamp is not None and stamp <= self.stamp)
        idle = not run.active or run.mode == 'sim'
        paused = run.state == 'paused' and run.mode in ('live','shadow')
        if timestamp_reset and not (stale and idle and now-self.last >= 2.0):
            self.reject('Repeated or old timestamp')
            return
        # One coordinate frame per run. Do not join two phone recordings
        # across an origin reset, including during a manual pause.
        if self.last is not None and session!=self.session:
            if not idle or session in self.old_sessions or (self.session and not local):
                self.reject("Phone recording changed. End the run before changing sessions.")
                return
            if self.session:
                self.old_sessions.append(self.session)
            self.good=0
            self.last=self.stamp=self.anchor=self.pose=None
            self.candidate=None
            self.candidate_count=0
            self.position_samples.clear()
            self.motion_anchor=None
            stale=False
        if self.port != port:
            self.candidate = None
            self.candidate_count = 0
        self.source = ip
        self.port = port
        self.anchor = self.anchor or (lat,lon)
        # R5 reports unrounded local odometry independently of the GNSS
        # origin corrections. Legacy recordings keep their original ENU path.
        x,y = (east,north) if local else enu(lat,lon,self.anchor)
        pose = x,y,math.radians(h)
        self.raw_pose = pose
        self.raw_speed = s
        self.raw_stamp = stamp
        self.raw_received = now
        if self.last is not None:
            self.gap = round((now-self.last)*1000,1)

        if stale:
            if not (idle or paused):
                self.reject('Awaiting disarm before localization reacquisition')
                return
            # Validate consecutively against the candidate, rather than
            # against the old accepted pose. Preserve the original ENU origin.
            previous = self.candidate
            consistent = False
            if previous is not None:
                prev_pose,prev_stamp,prev_arrival = previous
                dt = (stamp-prev_stamp)/1e9
                consistent = (0 < dt <= .6 and now-prev_arrival < PHONE_FRESH
                              and (gps_mode or self.plausible(pose,prev_pose,dt)))
            if previous is not None and stamp <= previous[1]:
                if idle and timestamp_reset and now-previous[2] >= PHONE_FRESH:
                    self.candidate_count = 0
                    consistent = False
                else:
                    self.reject('Repeated or old reacquisition timestamp')
                    return
            self.candidate_count = self.candidate_count+1 if consistent else 1
            self.candidate = pose,stamp,now
            if self.candidate_count < 10:
                self.reject(f'Reacquiring localization {self.candidate_count}/10')
                return
            self.reacquisitions += 1
            self.good = 9
        elif self.last is not None:
            dt = (stamp-self.stamp)/1e9
            # GPS really does jump by metres. Show it as the phone reports it.
            if not gps_mode and not self.plausible(pose,self.pose,dt):
                self.reject('Isolated pose jump')
                return

        # A speed estimate alone must not discard an otherwise valid pose.
        self.candidate = None
        self.candidate_count = 0
        self.session,self.motion = session,motion
        self.latitude,self.longitude = lat,lon
        self.pose = pose
        self.mode = 'GPS' if gps_mode else 'INS'
        gps,ins = self.track(d.get('gps')),self.track(d.get('ins'))
        self.tracks = dict(gps=(x,y) if gps_mode else gps,ins=ins if gps_mode else (x,y))
        info = d.get('gps') if gps else None
        self.gps_info = dict(accuracy_m=info['accuracy_m'] if type(info.get('accuracy_m')) in (int,float) and info['accuracy_m']>=0 else None,
                             age_ms=info.get('age_ms') if type(info.get('age_ms')) in (int,float) else None,
                             source=str(info.get('source',''))[:12]) if info else None
        self.record_position(pose,stamp,now,reacquired=stale)
        self.speed = s
        self.last,self.stamp = now,stamp
        self.count += 1
        self.good += 1
        if self.good >= 10:
            self.issue = ""

    @staticmethod
    def plausible(pose, previous, dt):
        age = min(.6,max(0,dt))
        return (math.dist(pose[:2],previous[:2]) <= .08+.45*age
                and abs(wrap(pose[2]-previous[2])) <= .18+2*age)

    def reject(self, reason):
        self.dropped += 1
        self.rejection = reason
        self.issue = reason

    def ready(self):
        return self.good>=10 and self.last is not None and clock()-self.last<PHONE_FRESH

rx = Receiver()
accuracy = AccuracyTest(ROOT/'logs'/'accuracy_tests.csv')


class Listener(asyncio.DatagramProtocol):
    def __init__(self,port):
        self.port=port

    def datagram_received(self,raw,address):
        rx.datagram_received(raw,address,self.port)


_address = dict(peer=None,at=-99.,text='')


def laptop_address():
    """Address to enter on the phone, for whichever network is in use now."""
    import socket
    peer = rx.source or rx.sender
    if _address['text'] and (run.active or (_address['peer'] == peer and clock()-_address['at'] < 5)):
        return _address['text']
    best = None
    for target in filter(None,(peer,PHONE or PHONE_HINT,'8.8.8.8')):
        try:
            # Asks Windows which adapter leads there. Sends nothing.
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
                probe.connect((target,5005))
                best = probe.getsockname()[0]
            break
        except OSError:
            pass
    text = f'{best}:5005' if best else 'connect the laptop to Wi-Fi first'
    if not peer:
        try:
            others = [a for a in socket.gethostbyname_ex(socket.gethostname())[2]
                      if a != best and not a.startswith(('127.','169.254.'))]
        except OSError:
            others = []
        if others:
            text += ' (or '+', '.join(others)+' if that is not your Wi-Fi)'
    if text != _address['text']:
        print('Android destination',text,flush=True)
    _address.update(peer=peer,at=clock(),text=text)
    return text


def diagnostics():
    return dict(server="online",expected_phone_ip=PHONE,last_sender_ip=rx.sender,
                listening=PORTS,udp_port=rx.port,android_target=laptop_address(),raw_packets=rx.raw_packets,
                accepted_packets=rx.count,rejected_packets=rx.dropped,wrong_ip_packets=rx.wrong,
                last_rejection=rx.rejection,good_packets=rx.good,gap_ms=rx.gap,
                candidate_packets=rx.candidate_count,reacquisitions=rx.reacquisitions,
                phone_connected=rx.ready(),packet_age_ms=round(1000*(clock()-rx.last)) if rx.last else None,
                pose=rx.pose,speed_mps=rx.speed,diagnosis=rx.diagnostic(),
                esp32_connected=ble.connected,navigation_state=run.state,**rx.motion_metrics())



class RunMeasurement:
    """Read-only for navigation. Uses accepted phone fixes, never commands.

    The control loop intentionally stops stepping Tracker during a pause.
    Retain the same origin and rotation while allowing new phone samples to
    update the map. Never use these observations to advance a waypoint.
    """
    def __init__(self, tracker, receiver):
        self.zero = tracker.zero
        self.first = tracker.first
        self.rotation = tracker.rotation
        self.offset = math.atan2(self.rotation.imag, self.rotation.real)
        self.receiver = receiver
        self.path_m = 0.0
        self.anchor = self.first
        self.last = self.first
        self.stamp = None
        self.gaps = 0
        self.samples = 0
        self.closed = False
        self.track_zero = {}
        self.ignored = 0j   # false travel while turning on the spot, see execute()
        self.tracks = {}
        self.observe(receiver.pose, receiver.stamp)

    def observe(self, pose, stamp, reacquired=False):
        if self.closed or pose is None:
            return
        if stamp is not None and self.stamp is not None and stamp <= self.stamp:
            return
        point = self.first + (complex(*pose[:2]) - self.zero - self.ignored) / self.rotation
        self.heading = math.degrees(pose[2]+self.offset) % 360.0
        # Avoid summing centimetre coordinate quantisation at packet rate.
        # The live marker and displacement still use every accepted point.
        if reacquired or (stamp is not None and self.stamp is not None and
                           stamp-self.stamp > int(PHONE_FRESH*1e9)):
            self.path_m += abs(self.last-self.anchor)
            self.anchor = point
            self.gaps += 1
        elif abs(point-self.anchor) >= .04:
            self.path_m += abs(point-self.anchor)
            self.anchor = point
        self.last = point
        self.stamp = stamp
        # INS and GPS in the drawing's frame, both zeroed at the run start.
        for name,p in self.receiver.tracks.items():
            if p is not None:
                zero = self.track_zero.setdefault(name,complex(*p))
                q = self.first + (complex(*p)-zero)/self.rotation
                self.tracks[name] = [q.real,q.imag]
        self.samples += 1

    def close(self):
        if self.receiver.run_measurement is self:
            self.receiver.run_measurement = None
        self.closed = True

    def display(self, detail, diagnostic):
        # Copy out state without changing Runner.detail, the resume reference,
        # the plan, or the tracker's last command and progress.
        detail['position'] = [self.last.real, self.last.imag]
        detail['heading'] = self.heading
        detail['run_tracks'] = self.tracks
        distance = self.path_m + abs(self.last-self.anchor)
        detail['run_displacement_m'] = abs(self.last-self.first)
        detail['run_path_m'] = distance
        detail['run_pose_ns'] = self.stamp
        detail['run_gaps'] = self.gaps
        detail['run_samples'] = self.samples
        prefix = 'Final' if self.closed else ('Live' if diagnostic['phone_connected'] else 'Last')
        suffix = ' (gaps excluded)' if self.gaps else ''
        diagnostic['diagnosis'] += f' · {prefix} phone path {distance:.3f} m{suffix}'


class Runner:
    measurement = None
    task = None
    pause_requested = False
    feedback_hold = False
    ticket = None
    paused_pose = None
    mode = 'idle'
    owner = ''
    beat = 0
    abort = ''
    state = 'idle'
    reason = ''
    detail = {}
    connecting = False
    plan = None
    plan_id = run_id = None
    ignored = 0j

    @property
    def active(self):
        return self.task is not None and not self.task.done()

    def status(self):
        detail = self.detail.copy()
        diagnostic = diagnostics()
        if self.mode in ('live','shadow') and self.measurement is not None:
            self.measurement.display(detail, diagnostic)
        return dict(variant=VARIANT,feedback_hold=self.feedback_hold,connecting=self.connecting,ticket=self.ticket,state=self.state,active=self.active,mode=self.mode,reason=self.reason,
                    physical_enabled=MOTORS,connected=ble.connected,latched=ble.latched,emergency=ble.emergency,advice=ble.advice,old_firmware=ble.old_firmware,ignored_m=round(abs(self.ignored),2),
                    last_write=ble.last,phone=rx.source,packets=rx.count,ready=rx.ready(),
                    age_ms=round(1000*(clock()-rx.last)) if rx.last else None,
                    pose=rx.pose,speed=rx.speed,plan_id=self.plan_id,run_id=self.run_id,
                    accuracy=accuracy.status(rx),diagnostic=diagnostic,bench=BENCH,all_controls=ALL_CONTROLS,pivot=ble.confirmed,configured=ble.pivot,
                    latitude=rx.latitude,longitude=rx.longitude,**detail)

    def check(self):
        if self.abort or ble.latched:
            raise RuntimeError(self.abort or ble.advice)
        if clock()-self.beat>.65:
            raise RuntimeError('Dashboard heartbeat lost')
        if self.mode == 'live' and not ble.connected:
            raise RuntimeError('BLE disconnected')

    def start(self,d):
        mode = d.get('mode')
        if ble.latched:
            raise ValueError(ble.advice)
        if self.active or self.connecting:
            raise ValueError('Busy with another operation')
        if mode not in ('sim','live','shadow','left','right','straight','backward'):
            raise ValueError('Choose mode')
        if mode in ('sim','live','shadow') and (not self.plan or d.get('id')!=self.plan_id):
            raise ValueError('Send this trajectory again')
        if mode in ('live','shadow'):
            if not rx.ready():
                raise ValueError('Wait for fresh phone data. Packets are missing or late')
            if rx.speed>(.5 if rx.mode=='GPS' else .08):
                raise ValueError(f'The phone reports movement ({rx.speed:.2f} m/s). Keep the robot still. '
                                 'If it stays, stop and restart recording on the phone')
        if mode not in ('sim','shadow') and not (MOTORS and ble.connected and d.get('confirm') is True):
            raise ValueError('Physical control locked or disconnected')
        if mode in PULSES and not BENCH:
            raise ValueError("Use bench mode with wheels raised")
        if mode=="live" and BENCH and not ALL_CONTROLS:
            raise ValueError("Bench mode excludes live navigation")
        if mode in ("left","right","live") and not ble.confirmed:
            raise ValueError("Pivot setting unconfirmed. Check firmware and approved PWM.")
        self.pause_requested = False
        self.feedback_hold = False
        self.ticket = None
        self.owner = d['owner']
        self.beat = clock()
        self.reason = self.abort = ''
        self.mode = mode
        self.measurement = None
        self.ignored = 0j
        self.run_id=secrets.token_hex(8)
        self.detail = dict(progress=0,phase='starting')
        if mode not in PULSES:
            self.detail['position']=[self.plan[0].real,self.plan[0].imag]
        self.state = 'running'
        self.task = asyncio.create_task(self.execute())

    def coast_limit(self,tracker):
        """Longest packet delay this moment of the path can ride out.

        Beyond PHONE_FRESH, never long enough to pass the end of the leg at
        full requested speed or to complete the remaining turn unseen.
        """
        cmd = self.detail.get('command')
        if not cmd:
            return PHONE_FRESH
        if tracker.phase == 'entry' or (cmd[0] == 0 and cmd[1]):
            budget = math.radians(abs(tracker.angle))/COAST_TURN
        elif cmd[0]:
            a,b = self.plan[tracker.i:tracker.i+2]
            along = ((complex(*tracker.position)-a)/(b-a)).real
            budget = (1-along)*abs(b-a)/SPEED
        else:
            budget = COAST_MAX
        return min(COAST_MAX,max(PHONE_FRESH,budget))

    def verify_pause(self):
        self.check()
        if self.mode == 'live' and (not ble.connected or not ble.confirmed):
            raise RuntimeError("Connection lost during pause")
    def verify_resume_pose(self):
        if self.mode != 'sim' and rx.ready():
            p = self.paused_pose
            distance_allowance = .15 if self.feedback_hold else .05
            angle_allowance = 20 if self.feedback_hold else 8
            if math.dist(p[:2],rx.pose[:2]) > distance_allowance or abs(wrap(p[2]-rx.pose[2])) > math.radians(angle_allowance):
                raise RuntimeError("Phone moved during pause. Realign and start again.")

    def resume(self,d):
        if (self.state != 'paused' or not self.ticket or d.get('ticket') != self.ticket
            or d.get('owner') != self.owner or d.get('id') != self.plan_id
            or d.get('confirm') is not True):
            raise ValueError("Resume the same paused path in its original tab")
        self.verify_pause()
        self.verify_resume_pose()
        if self.mode != "sim" and (not rx.ready() or rx.speed > (.5 if rx.mode=='GPS' else .05) or rx.stamp == self.pause_stamp):
            raise ValueError("Wait for stationary phone data")
        self.ticket = None
        self.pause_requested = False
        self.state = 'resuming'

    async def hold(self, physical):
        self.state = 'stopping'
        self.paused_pose, self.pause_stamp = rx.pose, rx.stamp
        if physical:
            await ble.send('S')
        self.verify_pause()
        self.detail['command'] = [0,0]
        self.ticket = secrets.token_hex(12)
        self.state = 'paused'
        settle = self.feedback_hold
        while self.pause_requested:
            self.verify_pause()
            if settle and rx.ready() and rx.pose is not None:
                # After a data gap the last known pose predates the stop. Use
                # the first fresh one, if the robot can have got there itself.
                settle = False
                if (math.dist(self.paused_pose[:2],rx.pose[:2]) <= .35 and
                        abs(wrap(self.paused_pose[2]-rx.pose[2])) <= math.radians(100)):
                    self.paused_pose = rx.pose
            await asyncio.sleep(.04)
        self.verify_pause()
        self.verify_resume_pose()
        if self.mode != 'sim' and not rx.ready():
            raise RuntimeError('Phone not ready to resume')
        if physical:
            await ble.send('A')
        self.check()
        self.feedback_hold = False
        self.reason = ''
        self.state = 'running'

    async def execute(self):
        physical = self.mode not in ('sim','shadow')
        pulse,duration=PULSES.get(self.mode,(None,0))
        print('Started',self.mode)
        log = None
        try:
            folder = ROOT/'logs'
            folder.mkdir(exist_ok=True)
            log = (folder/f'{self.mode}_{time.time_ns()}.jsonl').open('w')
            self.check()
            pose = (0,0,0) if self.mode=='sim' else rx.pose
            tracker = None if pulse else Tracker(self.plan,pose)
            if self.mode in ('live','shadow'):
                self.measurement = RunMeasurement(tracker,rx)
                rx.run_measurement = self.measurement
            if physical:
                if self.mode == 'live' and not rx.ready():
                    raise RuntimeError('Phone stale before arm')
                try:
                    await ble.send('A')
                except LinkDelay:
                    await ble.recover()
                self.check()
            late = 0
            late_at = 0
            nudges = (None,0)
            rolled = start_pose = None
            start = prev = clock()
            sim_time = 0.0
            live_turn_started = None
            progress_mark = None
            seen = None
            stalls = 0
            while True:
                self.check()
                now = clock()
                if self.mode!='sim' and now-prev>.35:
                    raise RuntimeError('Control loop delayed')
                if (self.mode in ('live','shadow') and not rx.ready() and
                        now-rx.last >= self.coast_limit(tracker)):
                    self.feedback_hold = True
                    self.reason = 'Phone stale. Trajectory paused; resume on fresh stationary data.'
                    self.pause_requested = True
                if self.pause_requested:
                    progress_mark = start_pose = None
                    await self.hold(physical)
                    delay = clock()-now
                    start += delay
                    if self.mode != 'sim':
                        tracker.changed += delay
                        if tracker.turn_started is not None:
                            tracker.turn_started += delay
                        if live_turn_started is not None:
                            live_turn_started += delay
                        if hasattr(tracker,'until'):
                            tracker.until += delay
                    prev = clock()
                    continue
                if self.mode in ('live','shadow'):
                    # Stall clocks only count time with new phone readings.
                    if rx.stamp == seen:
                        tracker.changed += now-prev
                        if progress_mark is not None:
                            progress_mark = (*progress_mark[:2],progress_mark[2]+now-prev)
                    seen = rx.stamp
                prev = now
                elapsed = now-start
                if elapsed>120:
                    raise RuntimeError('Time limit')
                if pulse:
                    if elapsed>=duration:
                        break
                    cmd = pulse
                    self.detail = dict(phase=self.mode,progress=round(100*elapsed/duration,1))
                else:
                    if self.mode!='sim':
                        pose = rx.pose
                    if self.mode == 'live' and rx.mode == 'INS':
                        # The phone takes strong vibration for driving. While
                        # the motors are told to turn on the spot or stand,
                        # it cannot be, so that travel is not used to steer.
                        here,last = complex(*pose[:2]),self.detail.get('command')
                        if rolled is None or (last and last[0] > 0):
                            rolled = now
                        if start_pose is not None and now-rolled > ROLL_OUT:
                            self.ignored += here-start_pose
                            self.measurement.ignored = self.ignored
                        start_pose = here
                        here -= self.ignored
                        pose = here.real,here.imag,pose[2]
                    tracker.can_ease = physical and (ble.confirmed or 0) > 120
                    cmd = tracker.step(pose,sim_time if self.mode=='sim' else now)
                    self.detail = dict(phase=tracker.phase,progress=tracker.progress,
                        position=tracker.position,heading=tracker.heading,segment=min(tracker.i+1,len(tracker.lengths)),
                        error=round(tracker.error,3),angle=tracker.angle)
                    if cmd is None:
                        break
                self.detail['command'] = cmd
                if self.mode == 'live' and tracker.stalls > stalls:
                    # The pivot is stuck. Give it one more step of torque and
                    # keep that setting for the rest of the session.
                    stalls = tracker.stalls
                    before = ble.confirmed
                    pwm = min(PIVOT_MAX,ble.limit,before+PIVOT_STEP)
                    if pwm > before:
                        await ble.raise_pivot(pwm)
                        print('Pivot stuck. PWM',before,'->',ble.confirmed)
                        prev = tracker.changed = clock()
                        seen = None
                        if ble.confirmed > before:
                            continue
                    # At the limit. Roll forward a little and pivot from that.
                    count = nudges[1]+1 if nudges[0] == tracker.i else 1
                    nudges = tracker.i,count
                    if count > NUDGES:
                        why = ('The ESP32 still has the older firmware, limited to 120. Upload SbotDrive.ino from this folder'
                               if ble.old_firmware else 'Check battery, wheels and wiring')
                        raise RuntimeError(f"Pivot stalled at PWM {ble.confirmed} after {NUDGES} rolling restarts. {why}.")
                    print('Pivot stuck at the limit. Rolling restart',count,'of',NUDGES)
                    tracker.nudge(clock())
                    continue
                # Common physical output limit for stalled pivot attempts.
                # Version B removes navigation heading-progress faults.
                if self.mode == 'live':
                    if cmd[0] == 0 and cmd[1] != 0:
                        live_turn_started = now if live_turn_started is None else live_turn_started
                        if now-live_turn_started >= LIVE_TURN_BUDGET:
                            raise RuntimeError('Physical pivot output limit reached')
                    else:
                        live_turn_started = None
                # A fresh timestamp is not evidence of forward travel.
                # Do not keep powering straight ahead on a frozen estimate.
                if self.mode == "live" and cmd[0] > .05:
                    a,b = self.plan[tracker.i:tracker.i+2]
                    along = ((complex(*tracker.position)-a)/(b-a)).real*abs(b-a)
                    if (progress_mark is None or progress_mark[0]!=tracker.i or
                            along >= progress_mark[1]+.025):
                        progress_mark = (tracker.i,along,now)
                    elif now-progress_mark[2] >= PROGRESS_LIMIT:
                        raise RuntimeError(f"No measured forward progress for {PROGRESS_LIMIT} s. Check phone pose and drive.")
                else:
                    progress_mark = None
                if physical:
                    self.check()
                    if (self.mode == 'live' and not rx.ready() and
                            clock()-rx.last >= self.coast_limit(tracker)):
                        continue
                    try:
                        await ble.send(cmd,reverse_test=self.mode=='backward')
                    except LinkDelay as exc:
                        late = late if clock()-late_at < 3 else 0
                        if self.mode != 'live' or not ble.connected or late >= LINK_RETRIES:
                            raise
                        # Never repeat the late command. Stop, have the ESP32
                        # confirm it, arm again and steer from a fresh pose.
                        late += 1
                        print('Bluetooth late',late,'of',LINK_RETRIES,'|',exc)
                        self.reason = 'Bluetooth late. Motors stopped, continuing when the ESP32 answers.'
                        self.detail['command'] = [0,0]
                        await ble.recover()
                        late_at = clock()
                        self.check()
                        self.reason = ''
                        progress_mark = None
                        delay = clock()-now
                        tracker.changed += delay
                        if tracker.turn_started is not None:
                            tracker.turn_started += delay
                        tracker.until += delay
                        prev,seen = clock(),None
                        continue
                log.write(json.dumps(dict(seconds=elapsed,pose=rx.pose if pulse else pose,packet=rx.stamp,speed=rx.speed,gap_ms=rx.gap,pivot_pwm=ble.confirmed,age_ms=round(1000*(clock()-rx.last)) if rx.last else None,engine="R5" if rx.session else "legacy",motion=rx.motion,local_pose=rx.pose,ignored=abs(self.ignored),localization=rx.mode,tracks=rx.tracks,**self.detail))+'\n')
                if self.mode=='sim':
                    pose = advance(pose,cmd)
                    sim_time += .1
                end=min(now+.1,start+duration) if pulse else now+.1
                await asyncio.sleep(max(0,end-clock()))
            self.state = 'finishing'
        except Exception as exc:
            self.state = 'stopped' if self.abort=='Operator stop' else 'fault'
            self.reason = str(exc)
        finally:
            self.ticket = None
            self.feedback_hold = False
            if physical:
                try:
                    await ble.send('E' if ble.emergency else 'S')
                except Exception as exc:
                    ble.unconfirmed = True
                    self.state = 'fault'
                    self.reason = ' '.join(filter(None,(self.reason,f'({exc})')))
            self.detail['command'] = [0,0]
            if self.state=='finishing':
                self.state = 'completed' if not self.abort else 'stopped'
                if not self.abort: self.detail['progress'] = 100
            if self.measurement is not None:
                self.measurement.close()
            print('Ended',self.state,self.reason)
            if log:
                log.write(json.dumps(self.status())+'\n')
                log.close()

run = Runner()


@asynccontextmanager
async def lifespan(app):
    transports=[]
    PORTS.clear()
    try:
        for port in (5005,9000):
            try:
                transport,_ = await asyncio.get_running_loop().create_datagram_endpoint(
                    lambda:Listener(port),local_addr=("0.0.0.0",port))
            except OSError:
                if port==5005: raise
                print("Port 9000 busy. Enter port 5005 explicitly on Android.")
                continue
            transports.append(transport)
            PORTS.append(port)
        print("Dashboard http://127.0.0.1:8000  UDP",PORTS)
        laptop_address()
        yield
    finally:
        for t in transports: t.close()
        run.abort="Shutdown"
        try:
            if run.active: await run.task
        finally:
            await ble.disconnect()

app = FastAPI(lifespan=lifespan,docs_url=None,redoc_url=None)


@app.middleware('http')
async def local(req:Request,call_next):
    from fastapi.responses import PlainTextResponse
    host = req.headers.get('host')
    if host not in ('localhost:8000','127.0.0.1:8000') or (
            req.method=='POST' and (req.headers.get('origin')!='http://'+host or
                                   req.headers.get('x-sbot')!='1')):
        return PlainTextResponse('Local dashboard required',403)
    r = await call_next(req)
    r.headers['Cache-Control']='no-store'
    r.headers['X-Frame-Options']='DENY'
    return r


@app.get("/health")
async def health():
    return diagnostics()


@app.post('/api/{action}')
async def api(action:str,d:dict):
    try:
        owner = d.get('owner')
        if not isinstance(owner,str) or len(owner)<12:
            raise ValueError('Dashboard ID missing')
        if action=='beat':
            if run.active and run.owner==owner:
                if clock()-run.beat>.65:
                    run.abort = run.abort or 'Dashboard heartbeat lost'
                run.beat = clock()
        elif action=='plan':
            if run.active:
                raise ValueError('Stop the current run first')
            run.plan = validate(d.get('waypoints'))
            run.plan_id = secrets.token_hex(10)
            run.detail = {}
            run.measurement = None
            run.state,run.reason,run.mode = 'stored','','idle'
        elif action=='start':
            run.start(d)
        elif action=='resume':
            run.resume(d)
        elif action=='stop' and run.active and run.mode not in PULSES and run.state in ('running','stopping','paused','resuming'):
            run.pause_requested = True
            run.ticket = None if run.state != 'paused' else run.ticket
            while run.active and run.state not in ('paused','fault','stopped','completed'):
                await asyncio.sleep(.02)
        elif action in ('stop','emergency','cancel'):
            if action=='emergency':
                ble.emergency = True
            run.abort = 'Emergency requested' if ble.emergency else 'Operator stop'
            if ble.connected and (not run.active or action=='emergency'):
                try:
                    await ble.send('E' if ble.emergency else 'S')
                except Exception as exc:
                    ble.unconfirmed = True
                    run.reason='Stop unconfirmed. Cut motor power.'
                    raise RuntimeError(run.reason) from exc
            if run.active:
                await asyncio.shield(run.task)
            if run.state!='fault': run.state='stopped'
            if ble.emergency:
                run.state,run.reason = 'emergency',''
        elif action=='test_start':
            accuracy.start(rx,clock())
        elif action=='test_finish':
            accuracy.finish(rx,clock(),d.get('true_m'),d.get('label',''))
        elif action=='test_cancel':
            accuracy.cancel()
        elif action in ('connect','disconnect'):
            if run.active or run.connecting:
                raise ValueError('Stop before changing connection')
            run.connecting = True
            try:
                if action=='connect':
                    await ble.connect()
                    if run.state in ('fault','emergency','stopped'):
                        run.state,run.reason = 'stored' if run.plan else 'idle',''
                else:
                    await ble.disconnect()
            finally:
                run.connecting = False
        else:
            raise ValueError('Unknown action')
        return run.status()
    except Exception as exc:
        raise HTTPException(409,str(exc) or type(exc).__name__)


@app.get('/')
@app.get('/{name}')
async def files(name:str='index.html'):
    if name not in ALLOWED:
        raise HTTPException(404)
    return FileResponse(ROOT/name)


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--phone',type=ipaddress.IPv4Address,
                        help='Optional. The phone is found automatically on any network')
    parser.add_argument('--phone-only',type=ipaddress.IPv4Address,
                        help='Accept position packets from this address only')
    parser.add_argument('--motors',action='store_true')
    parser.add_argument('--bench',action='store_true',help='Lifted pulse mode only')
    parser.add_argument('--all', '--all-controls', dest='all_controls', action='store_true',
                        help='Enable bench pulses and live navigation in one dashboard, one run at a time')
    parser.add_argument('--pivot-pwm',type=int, help='Hardware-approved pivot setting')
    parser.add_argument('--pivot-max',type=int,
                        help='Highest pivot PWM the server may step up to when a pivot sticks. Default: no increase')
    args = parser.parse_args()
    ALL_CONTROLS = args.all_controls or (args.motors and args.bench)
    BENCH = args.bench or ALL_CONTROLS
    MOTORS = args.motors or BENCH or ALL_CONTROLS
    live_enabled = args.motors or ALL_CONTROLS
    if args.pivot_pwm is not None and not 1<=args.pivot_pwm<=200:
        parser.error('Pivot must be inside the firmware range 1..200')
    if args.pivot_max is not None and not (args.pivot_pwm and args.pivot_pwm<=args.pivot_max<=200):
        parser.error('--pivot-max must be from --pivot-pwm up to 200')
    PIVOT_MAX = args.pivot_max or args.pivot_pwm or 0
    if live_enabled and not args.pivot_pwm:
        parser.error('Live navigation requires --pivot-pwm and SbotDrive')
    ble.pivot=args.pivot_pwm
    PHONE = str(args.phone_only) if args.phone_only else None
    PHONE_HINT = str(args.phone) if args.phone else None
    print("Sbot R5 |",ROOT.resolve(),flush=True)
    uvicorn.run(app,host='127.0.0.1',port=8000,access_log=False)
