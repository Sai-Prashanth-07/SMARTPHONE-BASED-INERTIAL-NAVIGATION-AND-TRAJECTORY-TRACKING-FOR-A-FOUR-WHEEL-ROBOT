"""Offline tests. No radio, motors, phone or live UDP required."""
import asyncio, json, math, time, unittest
import server
from navigation import Tracker, advance, validate
from ble_controller import BLE


class FakeClient:
    is_connected = True

    def __init__(self):
        self.commands = []

    async def read_gatt_char(self,uuid,**kw):
        return ("OK,"+self.commands[-1]).encode()

    async def write_gatt_char(self, uuid, data, response):
        self.commands.append(data.decode())


class FakeESP:
    """Same arm, stop, emergency and watchdog rules as SbotDrive.ino."""
    def __init__(self):
        self.link = True
        self.reset()

    def reset(self):
        self.estop = self.armed = False
        self.reply,self.last,self.log = 'IDLE',0,[]

    def client(self):
        """A new BLE connection, which always starts disarmed."""
        self.link,self.armed = True,False
        return FakeLink(self)


class FakeLink:
    delays = ()     # Extra seconds for the next drive commands

    def __init__(self,esp):
        self.esp = esp

    @property
    def is_connected(self):
        return self.esp.link

    async def connect(self):
        self.esp.link = True

    async def disconnect(self):
        self.esp.link = self.esp.armed = False

    async def read_gatt_char(self,uuid,**kw):
        if not self.esp.link:
            raise RuntimeError('Not connected')
        return self.esp.reply.encode()

    async def write_gatt_char(self,uuid,data,response):
        e,c = self.esp,data.decode()
        if c.startswith('V,') and self.delays:
            await asyncio.sleep(self.delays.pop(0))
        if not e.link:
            raise RuntimeError('Not connected')
        now = time.monotonic()
        e.log.append(c)
        e.reply = 'ERR'
        if c.startswith('P,'):
            e.reply = 'OK,'+c
        elif c == 'E':
            e.estop,e.armed,e.reply = True,False,'OK,E'
        elif c == 'S':
            e.armed,e.reply = False,'OK,E' if e.estop else 'OK,S'
        elif c == 'A' and not e.estop:
            e.armed,e.last,e.reply = True,now,'OK,A'
        elif c.startswith('V,') and e.armed:
            e.armed = now-e.last < .4
            e.last = now


def radio(esp):
    """Stand-in for the bleak module."""
    import types
    class Scanner:
        @staticmethod
        async def find_device_by_name(name,timeout):
            return name
    return types.SimpleNamespace(BleakScanner=Scanner,BleakClient=lambda *a,**k: esp.client())


class Test(unittest.IsolatedAsyncioTestCase):
    async def test_link_loss_needs_only_connect(self):
        from unittest.mock import patch
        import sys
        esp = FakeESP(); b = BLE(); b.pivot = 80
        with patch.dict(sys.modules,bleak=radio(esp)):
            await b.connect(); await b.send('A')
            esp.link = esp.armed = False
            with self.assertRaises(RuntimeError):
                await b.send('S')
            self.assertTrue(b.latched); self.assertFalse(b.emergency)
            self.assertIn('Connect ESP32',b.advice)
            with self.assertRaises(RuntimeError):
                await b.send('A')
            await b.connect()
            self.assertFalse(b.latched); self.assertEqual(b.confirmed,80)
            self.assertNotIn('E',esp.log)
            self.assertFalse(esp.armed)

    async def test_emergency_needs_robot_reset(self):
        from unittest.mock import patch
        import sys
        esp = FakeESP(); b = BLE(); b.pivot = 80
        with patch.dict(sys.modules,bleak=radio(esp)):
            await b.connect(); await b.send('A'); await b.send('E')
            self.assertFalse(esp.armed)
            for controller in (b,b,BLE()):      # the last one is a restarted server
                controller.pivot = 80
                with self.assertRaisesRegex(RuntimeError,'EN .reset. button'):
                    await controller.connect()
                self.assertTrue(controller.emergency)
                with self.assertRaises(RuntimeError):
                    await controller.send('A')
            esp.reset(); esp.link = False
            await b.connect()
            self.assertFalse(b.latched); self.assertEqual(b.confirmed,80)

    async def test_emergency_during_link_loss(self):
        """An emergency that never reached the robot is delivered on connect."""
        from unittest.mock import patch
        import sys
        esp = FakeESP(); b = BLE(); b.pivot = 80
        with patch.dict(sys.modules,bleak=radio(esp)):
            await b.connect(); esp.link = False
            with self.assertRaises(RuntimeError):
                await b.send('E')
            with self.assertRaisesRegex(RuntimeError,'EN .reset. button'):
                await b.connect()
            self.assertTrue(esp.estop and b.emergency)

    async def slow_run(self,delays):
        """Live straight run in real time over a link with late commands."""
        from unittest.mock import patch
        esp = FakeESP(); b = BLE(); b.client = esp.client(); b.pivot = b.confirmed = 80
        b.client.delays = list(delays)
        rx = server.Receiver(); r = server.Runner()
        r.plan,r.plan_id = [0j,.5j],'x'
        rx.good,rx.last,rx.pose,rx.stamp = 20,server.clock(),(0,0,0),1
        with patch.multiple(server,ble=b,rx=rx,MOTORS=True,BENCH=True,ALL_CONTROLS=True):
            r.start(dict(owner='test',mode='live',confirm=True,id='x'))
            old = server.clock()
            while r.active:
                await asyncio.sleep(.03)
                now = server.clock()
                moving = esp.armed and time.monotonic()-esp.last < .4 and esp.log[-1].startswith('V,')
                if moving:
                    rx.pose = advance(rx.pose,tuple(map(float,esp.log[-1].split(',')[1:])),now-old)
                old = r.beat = rx.last = now
                rx.stamp += 1
        return r,b,esp

    async def test_older_firmware_keeps_working(self):
        """Firmware that refuses more than 120 is noticed and used at 120."""
        b = BLE(); b.client = FakeClient(); b.pivot = 160
        async def read(uuid,**kw):
            c = b.client.commands[-1]
            return b'DISARMED' if c.startswith('P,') and int(c[2:])>120 else ('OK,'+c).encode()
        b.client.read_gatt_char = read
        await b.configure()
        self.assertEqual((b.confirmed,b.limit,b.old_firmware),(120,120,True))

    async def test_false_travel_while_stuck_is_ignored(self):
        """A humming, stuck pivot that the phone reports as driving."""
        from unittest.mock import patch
        b=BLE(); fake=b.client=FakeClient(); b.pivot=b.confirmed=120
        rx=server.Receiver(); r=server.Runner(); r.plan,r.plan_id=[0j,.6j,.6+.6j],'L'
        now=5.; real=(0,0,0); ghost=0j; sleep=asyncio.sleep; rx.mode='INS'
        rx.good,rx.last,rx.pose,rx.stamp=20,now,real,1
        async def tick(dt):
            nonlocal now,real,ghost
            now+=dt; cmd=fake.commands[-1]
            if cmd.startswith('V,'):
                v,w=map(float,cmd.split(',')[1:]); stuck=v==0 and w and b.confirmed<200
                real=advance(real,(v,0 if stuck else w),dt)
                if stuck: ghost+=complex(math.sin(real[2]),math.cos(real[2]))*.22*dt
            rx.last=r.beat=now; rx.stamp+=1; rx.pose=real[0]+ghost.real,real[1]+ghost.imag,real[2]
            await sleep(0)
        with patch.multiple(server,ble=b,rx=rx,run=r,MOTORS=True,PIVOT_MAX=200,clock=lambda:now),patch.object(asyncio,'sleep',tick):
            r.start(dict(mode='live',owner='owner',id='L',confirm=True)); await r.task
        self.assertEqual(r.state,'completed',r.reason)
        self.assertGreater(abs(ghost),.8)
        self.assertLess(math.dist(real[:2],(.6,.6)),.25)

    async def test_late_commands_continue(self):
        r,b,esp = await self.slow_run([0,0,.6,0,0,0,.6,0,0,.3])
        self.assertEqual((r.state,b.latched),('completed',False),r.reason)
        self.assertEqual(esp.log.count('A'),4)
        # Every restart follows a stop that the ESP32 has answered.
        for i,c in enumerate(esp.log):
            if c == 'A' and i:
                self.assertEqual(esp.log[i-1],'S')
        self.assertEqual(esp.log[-1],'S')

    async def test_dead_slow_link_gives_up(self):
        r,b,esp = await self.slow_run([.6]*50)
        self.assertEqual(r.state,'fault')
        self.assertIn('BLE write timeout',r.reason)
        self.assertEqual(esp.log.count('A'),1+server.LINK_RETRIES)
        self.assertFalse(b.latched or esp.armed)

    def test_routes(self):
        for side in [0,-1,1]:
            path = [0j,1.2j] + ([1.2j+side*1.2] if side else [])
            for h in [0,3.13,-3.13]:
                p = (2,3,h)
                c = Tracker(path,p)
                turns = []
                for i in range(600):
                    cmd = c.step(p,i*.1)
                    if cmd is None:
                        break
                    if cmd[0]==0 and cmd[1]:
                        turns.append(cmd[1])
                    p = advance(p,cmd)
                self.assertEqual(c.progress,100)
                self.assertLessEqual(abs(complex(*c.position)-path[-1]),.101)
                if side:
                    self.assertTrue(turns and turns[0]*side>0)

    def test_stall(self):
        # The tracker reports a stuck pivot and never alters the command.
        c = Tracker([0j,.6j,.6+.6j],(0,0,0))
        c.step((0,.1,0),0)
        seen = {c.step((0,.6,0),n*.1) for n in range(1,41)}
        self.assertEqual(seen,{(0,.5)})
        self.assertEqual(c.stalls,3)

    async def stuck_run(self, limit, needed):
        """Live right L on a robot whose pivot needs a minimum PWM."""
        from unittest.mock import patch
        b=BLE(); fake=b.client=FakeClient(); b.pivot=b.confirmed=80
        rx=server.Receiver(); r=server.Runner()
        r.plan,r.plan_id=[0j,.6j,.6+.6j],'L'
        now=5.; pose=(0,0,0)
        rx.good,rx.last,rx.pose,rx.stamp=20,now,pose,1
        sleep=asyncio.sleep
        async def tick(dt):
            nonlocal now,pose
            now+=dt
            cmd=fake.commands[-1]
            if cmd.startswith('V,'):
                v,w=map(float,cmd.split(',')[1:])
                pose=advance(pose,(v,0 if v==0 and w and b.confirmed<needed else w),dt)
            rx.last=r.beat=now; rx.stamp+=1; rx.pose=pose
            await sleep(0)
        with patch.multiple(server,ble=b,rx=rx,run=r,MOTORS=True,PIVOT_MAX=limit,clock=lambda:now),patch.object(asyncio,'sleep',tick):
            r.start(dict(mode='live',owner='owner',id='L',confirm=True))
            await r.task
        return r,b,fake.commands

    async def test_stuck_pivot_gets_more_pwm(self):
        r,b,commands=await self.stuck_run(110,100)
        self.assertEqual(r.state,'completed',r.reason)
        self.assertEqual([c for c in commands if c[0]!='V'],['A','S','P,100','A','S'])
        self.assertEqual(b.pivot,100)
        r,b,commands=await self.stuck_run(200,190)
        self.assertEqual(r.state,'completed',r.reason)
        self.assertEqual(b.confirmed,200)

    async def test_pivot_pwm_never_passes_the_limit(self):
        r,b,commands=await self.stuck_run(95,200)
        self.assertEqual(r.state,'fault')
        self.assertIn('Pivot stalled at PWM 95',r.reason)
        self.assertEqual([c for c in commands if c[0]=='P'],['P,95'])
        self.assertIn('3 rolling restarts',r.reason)
        self.assertEqual(commands[-1],'S')
        r,b,commands=await self.stuck_run(0,200)
        self.assertIn('Pivot stalled at PWM 80',r.reason)
        self.assertEqual([c for c in commands if c[0]=='P'],[])

    def test_any_path(self):
        """Bends of every size, both ways, any phone heading at the start."""
        shapes = [[0j,.5j,.35+.85j,.85+.85j],            # 45 degree bends
                  [0j,.6+.6j,-.1+1.2j,.5+1.7j],          # zigzag
                  [0j,.4j,.05+.8j,.15+1.2j],             # shallow curve
                  [0j,1j,1+1j,1+0j,.1+0j],               # square
                  [0j,.8j,.15+.1j]]                      # hairpin
        for shape in shapes:
            for mirror in (1,-1):
                route = [complex(mirror*q.real,q.imag) for q in shape]
                for h in (0,2.,-3.1):
                    c = Tracker(route,(2,3,h)); p = (2,3,h); before = None
                    for n in range(1200):
                        cmd = c.step(p,n*.1)
                        if cmd is None: break
                        # A pivot must come to a stop before driving on.
                        if before and before[0]==0 and before[1]:
                            self.assertTrue(cmd[0]==0,(route,cmd))
                        before = cmd
                        p = advance(p,cmd)
                    self.assertEqual(c.progress,100)
                    self.assertLess(abs(complex(*c.position)-route[-1]),.16)

    def test_input(self):
        with self.assertRaises(ValueError):
            validate([dict(x=0,y=0)]*2)
        r = server.Receiver()
        pkt = dict(timestamp_ns=1,latitude=13,longitude=80,heading_deg=359,speed_mps=0)
        for i in range(12):
            pkt['timestamp_ns'] += 50000000
            raw = json.dumps(pkt).encode()
            r.datagram_received(raw,('127.0.0.1',1234))
            r.datagram_received(raw,('127.0.0.1',1234))
        self.assertEqual(r.count,12)
        self.assertTrue(r.ready())
        r.last -= .5
        self.assertFalse(r.ready())

    async def test_live_L(self):
        # Virtual clock and simulated drive. No physical BLE client exists.
        from unittest.mock import patch
        old = server.ble,server.MOTORS,server.rx
        real_sleep = asyncio.sleep
        try:
            server.ble,server.MOTORS,server.rx = BLE(),True,server.Receiver()
            fake = server.ble.client = FakeClient(); server.ble.confirmed = 25
            r = server.Runner()
            r.plan, r.plan_id = [0j,.5j,.5+.5j],'leg'
            now = 5.0
            server.rx.good,server.rx.last,server.rx.pose=20,now,(0,0,0)
            async def tick(dt):
                nonlocal now
                now += dt
                r.beat = server.rx.last = now
                cmd = fake.commands[-1]
                if cmd.startswith('V,'):
                    server.rx.pose = advance(server.rx.pose,tuple(map(float,cmd.split(',')[1:])),dt)
                await real_sleep(0)
            with patch.object(server,'clock',lambda:now), patch.object(asyncio,'sleep',tick):
                r.start(dict(owner='test',mode='live',confirm=True,id='leg'))
                await r.task
            self.assertEqual(r.state,'completed')
            self.assertIn('V,0.000,0.500',fake.commands)
            self.assertEqual(fake.commands[0],'A')
            self.assertEqual(fake.commands[-1],'S')
        finally:
            server.ble,server.MOTORS,server.rx = old

    async def test_all_controls(self):
        from unittest.mock import patch
        fake = FakeClient()
        b = BLE(); b.client = fake; b.confirmed = 25
        rx = server.Receiver()
        r = server.Runner()
        now = 5.
        rx.good,rx.last,rx.pose = 20,now,(0,0,0)
        r.plan,r.plan_id = [0j,.5j,.5+.5j],'leg'
        real_sleep = asyncio.sleep
        async def tick(dt):
            nonlocal now
            now += dt
            r.beat = rx.last = now
            cmd = fake.commands[-1]
            if r.mode == 'live' and cmd.startswith('V,'):
                rx.pose = advance(rx.pose,tuple(map(float,cmd.split(',')[1:])),dt)
            await real_sleep(0)
        with patch.multiple(server,ble=b,rx=rx,MOTORS=True,BENCH=True,ALL_CONTROLS=True,clock=lambda:now), patch.object(asyncio,'sleep',tick):
            r.start(dict(owner='test',mode='straight',confirm=True))
            with self.assertRaisesRegex(ValueError,'Busy'):
                r.start(dict(owner='test',mode='live',confirm=True,id='leg'))
            await r.task
            self.assertEqual(r.state,'completed')
            r.start(dict(owner='test',mode='live',confirm=True,id='leg'))
            await r.task
            self.assertEqual(r.state,'completed')
            self.assertEqual(rx.speed,0)
            self.assertIn('V,0.000,0.500',fake.commands)
            self.assertEqual(fake.commands[-1],'S')

    def test_coordinate_speed(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        r=server.Receiver()
        now=1.
        stamp=1_000_000_000
        data=dict(latitude=13.,longitude=80.,heading_deg=0,speed_mps=0.)
        def packet():
            nonlocal now,stamp
            now+=.05;stamp+=50_000_000
            data['timestamp_ns']=stamp
            r.datagram_received(json.dumps(data).encode(),('127.0.0.1',1234))
        with patch.multiple(server,clock=lambda:now,run=SimpleNamespace(active=False,mode='idle',state='stored')):
            for _ in range(30):
                data['latitude']+=.015/110574
                packet()
            self.assertTrue(r.ready())
            self.assertAlmostEqual(r.motion_metrics()['position_speed_mps'],.3,places=2)
            self.assertEqual(r.motion_metrics()['raw_pose'],r.pose)
            for _ in range(40):packet()
            self.assertTrue(r.ready())
            self.assertEqual(r.motion_metrics()['position_speed_mps'],0)
            self.assertGreater(r.motion_metrics()['position_unchanged_s'],1.)
            data['latitude']+=.0001
            packet()
            self.assertNotEqual(r.motion_metrics()['raw_pose'],r.pose)
            self.assertEqual(r.rejection,'Isolated pose jump')

    async def test_ble(self):
        b = BLE()
        b.client = FakeClient(); b.confirmed = 25
        await b.send('A')
        await b.send((0,-.5))
        with self.assertRaises(ValueError):
            await b.send((0,.8))
        await b.send('E')
        self.assertTrue(b.latched)
        with self.assertRaises(RuntimeError):
            await b.send('A')
        self.assertEqual(b.client.commands,['A','V,0.000,-0.500','E'])

    async def test_execution(self):
        old = server.ble,server.MOTORS,server.rx
        try:
            server.ble,server.MOTORS,server.rx = BLE(),True,server.Receiver()
            fake = server.ble.client = FakeClient(); server.ble.confirmed = 25
            r = server.Runner()
            server.BENCH=True
            r.start(dict(owner='test',mode='right',confirm=True))
            server.BENCH=False
            await r.task
            self.assertEqual(r.state,'completed')
            self.assertEqual(fake.commands[-1],'S')
            self.assertIn('V,0.000,0.500',fake.commands)
            r.plan = [0j,.5j]
            r.plan_id='abc'
            server.rx.good,server.rx.last,server.rx.pose=20,server.clock(),(0,0,0)
            r.start(dict(owner='test',mode='live',confirm=True,id='abc'))
            for _ in range(13):
                r.beat = server.clock()
                await asyncio.sleep(.1)
            r.beat = server.clock()
            self.assertEqual(r.state,'paused')
            self.assertIn('Phone stale',r.reason)
            self.assertEqual(fake.commands[-1],'S')
            r.abort = 'Operator stop'
            await r.task
            r.start(dict(owner='test',mode='sim',id='abc'))
            r.beat -= 1
            await r.task
            self.assertIn('heartbeat',r.reason)
        finally:
            server.ble,server.MOTORS,server.rx = old


    async def test_pivot_ack(self):
        b=BLE()
        b.client=FakeClient()
        b.pivot=25
        async def read(uuid,**kw):
            return b"P,25"
        b.client.read_gatt_char=read
        with self.assertRaises(RuntimeError):
            await b.configure()
        self.assertIsNone(b.confirmed)
        async def ok(uuid,**kw):
            return b"OK,P,25"
        b.client.read_gatt_char=ok
        await b.configure()
        self.assertEqual(b.confirmed,25)

    async def test_reverse(self):
        from unittest.mock import patch
        b=BLE()
        fake=b.client=FakeClient()
        with self.assertRaises(ValueError):
            await b.send((-.3,0))
        r=server.Runner()
        t=1.0
        real_sleep=asyncio.sleep
        async def tick(dt):
            nonlocal t
            t+=dt
            r.beat=t
            await real_sleep(0)
        with patch.multiple(server,ble=b,BENCH=True,MOTORS=True,clock=lambda:t),patch.object(asyncio,'sleep',tick):
            r.start(dict(mode='backward',owner='test',confirm=True))
            await r.task
        self.assertAlmostEqual(t,6)
        self.assertEqual(r.state,'completed')
        self.assertEqual(fake.commands[-1],'S')
        self.assertIn('V,-0.300,0.000',fake.commands)

    def test_diagnostics(self):
        from unittest.mock import patch
        r=server.Receiver()
        with patch.object(server,'PHONE','10.1.2.3'):
            r.datagram_received(b'{}',('10.1.2.4',0))
            self.assertEqual(r.wrong,1)
            r.datagram_received(b'{}',('10.1.2.3',0))
            self.assertEqual(r.dropped,1)
            self.assertFalse(r.ready())

    def test_no_forward(self):
        c=Tracker([0j,.5j],(0,0,0))
        c.step((0,0,0),1)
        for now in (3,10,30,100):
            self.assertEqual(c.step((0,0,0),now),(.3,0))

    async def test_missing_stop_ack(self):
        b=BLE()
        fake=b.client=FakeClient()
        async def wrong(*a,**k):
            return b"OK,A"
        fake.read_gatt_char=wrong
        with self.assertRaisesRegex(RuntimeError,"Disarm not confirmed"):
            await b.send("S")
        self.assertTrue(b.latched)
        self.assertEqual(set(fake.commands),{"S"})
        with self.assertRaises(RuntimeError):
            await b.send("A")

    async def test_pause_resume(self):
        from unittest.mock import patch
        r=server.Runner()
        r.plan,r.plan_id=[0j,.5j],"same"
        d=dict(mode="live",owner="owner",id="same",confirm=True)
        b=BLE()
        fake=b.client=FakeClient()
        b.confirmed=25
        rx=server.Receiver()
        rx.good,rx.pose,rx.last,rx.stamp=20,(0,0,0),5.,1
        now=5.
        held=[]
        sleep=asyncio.sleep
        async def tick(dt):
            nonlocal now
            now+=dt
            rx.stamp+=1
            r.beat=rx.last=now
            if now>15: raise RuntimeError("test timeout")
            if r.state=="paused":
                held.append(r.detail['progress'])
                if len(held)==50:
                    with self.assertRaises(ValueError):
                        r.resume(dict(d,ticket="wrong"))
                    r.resume(dict(d,ticket=r.ticket))
            elif fake.commands[-1].startswith("V,"):
                rx.pose=advance(rx.pose,tuple(map(float,fake.commands[-1].split(",")[1:])),dt)
                if not held and rx.pose[1]>.1: r.pause_requested=True
            await sleep(0)
        with patch.multiple(server,ble=b,rx=rx,MOTORS=True,clock=lambda:now),patch.object(asyncio,"sleep",tick):
            r.start(d)
            await r.task
        self.assertEqual(r.state,"completed",r.reason)
        self.assertEqual(len(set(held)),1)
        self.assertGreater(held[0],0)
        self.assertEqual([x for x in fake.commands if x in ("A","S")],["A","S","A","S"])
        self.assertLessEqual(rx.pose[1],.51)

    def test_corner_replay(self):
        # Overshot corner. Turn at once, while still rolling.
        c=Tracker([0j,1.2j,1.2+1.2j],(0,0,0))
        c.step((0,0,0),0)
        p=(-.01,1.32,math.radians(-14.8))
        cmd=c.step(p,4)
        self.assertEqual(c.i,1)
        self.assertEqual(cmd,(0,.5))
        for i in range(1,600):
            p=advance(p,cmd)
            cmd=c.step(p,4+i*.1)
            if cmd is None:break
        self.assertEqual(c.progress,100)

    def test_variants(self):
        c=Tracker([0j,1.2j],(0,0,0))
        if server.VARIANT=="A":
            with self.assertRaisesRegex(RuntimeError,"overshoot"):
                c.step((0,1.45,0),1)
        else:
            self.assertIsNone(c.step((0,1.45,0),1))
        c=Tracker([0j,1.2j],(0,0,0))
        with self.assertRaisesRegex(RuntimeError,"Off path"):
            c.step((1.01,.5,0),1)

    def test_packet_filter(self):
        from unittest.mock import patch
        r=server.Receiver()
        d=dict(timestamp_ns=1000000000,latitude=13,longitude=80,heading_deg=0,speed_mps=0)
        with patch.object(server,"clock",lambda:1):
            r.datagram_received(json.dumps(d).encode(),("127.0.0.1",1234))
            p=r.pose
            d["timestamp_ns"]+=50000000
            d["latitude"]+=.001
            r.datagram_received(json.dumps(d).encode(),("127.0.0.1",1234))
            self.assertEqual(r.pose,p)
            self.assertEqual(r.count,1)
            self.assertEqual(r.dropped,1)

    async def test_phone_recovery(self):
        from unittest.mock import patch
        r=server.Runner()
        r.plan,r.plan_id=[0j,1.2j],"same"
        d=dict(mode="live",owner="owner",id="same",confirm=True)
        b=BLE()
        fake=b.client=FakeClient()
        b.confirmed=25
        rx=server.Receiver()
        rx.good,rx.pose,rx.last,rx.stamp=20,(0,0,0),5.,1
        now=5.
        sleep=asyncio.sleep
        outage=False
        resumed=False
        pause_cycles=0
        async def tick(dt):
            nonlocal now,outage,resumed,pause_cycles
            now+=dt
            r.beat=now
            if now>25: raise RuntimeError("test timeout")
            if r.state=="paused":
                pause_cycles+=1
                self.assertEqual(fake.commands[-1],"S")
                if pause_cycles>=3:
                    rx.last=now
                    rx.stamp+=1
                    r.resume(dict(d,ticket=r.ticket))
                    resumed=True
            elif fake.commands[-1].startswith("V,"):
                cmd=tuple(map(float,fake.commands[-1].split(",")[1:]))
                rx.pose=advance(rx.pose,cmd,dt)
                if rx.pose[1]>.2 and not resumed:
                    outage=True
                if not outage or resumed:
                    rx.last=now
                    rx.stamp+=1
                # Keep the simulated phone pose stationary once disarmed.
            await sleep(0)
        with patch.multiple(server,ble=b,rx=rx,MOTORS=True,clock=lambda:now),patch.object(asyncio,"sleep",tick):
            r.start(d)
            await r.task
        self.assertTrue(outage and resumed)
        self.assertEqual(r.state,"completed",r.reason)
        self.assertEqual([x for x in fake.commands if x in ("A","S")],["A","S","A","S"])

    def test_reacquire_after_large_shift(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        r=server.Receiver()
        data=dict(latitude=13.0,longitude=80.0,heading_deg=0,speed_mps=.0)
        now=1.
        stamp=1000000000
        def packet():
            nonlocal now,stamp
            now+=.05;stamp+=50000000
            data['timestamp_ns']=stamp
            r.datagram_received(json.dumps(data).encode(),('127.0.0.1',1234))
        idle=SimpleNamespace(active=False,mode='idle',state='stored')
        with patch.multiple(server,clock=lambda:now,run=idle):
            for _ in range(10):packet()
            self.assertTrue(r.ready())
            old=r.pose
            data['latitude']+=.00001
            data['heading_deg']=90
            for _ in range(6):packet()
            self.assertEqual(r.pose,old)
            now+=154
            for _ in range(9):packet()
            self.assertEqual(r.pose,old)
            self.assertFalse(r.ready())
            packet()
            self.assertTrue(r.ready())
            self.assertEqual(r.reacquisitions,1)
            self.assertGreater(math.dist(r.pose[:2],old[:2]),1)
            data['speed_mps']=.70
            packet()
            self.assertTrue(r.ready())
            self.assertEqual(r.speed,.70)

    def test_reacquire_waits_for_pause(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        r=server.Receiver()
        data=dict(latitude=13.,longitude=80.,heading_deg=0,speed_mps=0.)
        now=1.
        stamp=1000000000
        run=SimpleNamespace(active=False,mode='idle',state='stored')
        def packet():
            nonlocal now,stamp
            now+=.05;stamp+=50000000
            data['timestamp_ns']=stamp
            r.datagram_received(json.dumps(data).encode(),('127.0.0.1',1234))
        with patch.multiple(server,clock=lambda:now,run=run):
            for _ in range(10):packet()
            old=r.pose
            run.active=True;run.mode='live';run.state='running'
            data['heading_deg']=40
            now+=1
            for _ in range(20):packet()
            self.assertEqual(r.pose,old)
            self.assertEqual(r.candidate_count,0)
            run.state='paused'
            for _ in range(10):packet()
            self.assertTrue(r.ready())
            self.assertEqual(r.reacquisitions,1)
            self.assertAlmostEqual(r.pose[2],math.radians(40))

    def test_phone_timestamp_restart_idle(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        r=server.Receiver()
        data=dict(latitude=13.,longitude=80.,heading_deg=0,speed_mps=0.)
        now=1.
        stamp=10000000000
        run=SimpleNamespace(active=False,mode='idle',state='stored')
        def packet():
            nonlocal now,stamp
            now+=.05;stamp+=50000000
            data['timestamp_ns']=stamp
            r.datagram_received(json.dumps(data).encode(),('127.0.0.1',1234))
        with patch.multiple(server,clock=lambda:now,run=run):
            for _ in range(10):packet()
            now+=3
            stamp=0
            for _ in range(10):packet()
            self.assertTrue(r.ready())
            self.assertEqual(r.reacquisitions,1)

    def test_pause_pose_shift_blocks_resume_without_fault(self):
        from unittest.mock import patch
        r=server.Runner()
        r.mode='shadow';r.state='paused';r.feedback_hold=True
        r.ticket='ticket';r.owner='owner';r.plan_id='plan'
        now=1.
        r.beat=now;r.paused_pose=(0,0,0);r.pause_stamp=1
        rx=server.Receiver();rx.last=now;rx.good=10;rx.pose=(1.,0.,0.);rx.stamp=2
        with patch.multiple(server,rx=rx,clock=lambda:now):
            r.verify_pause()
            with self.assertRaisesRegex(RuntimeError,'Phone moved'):
                r.resume(dict(owner='owner',id='plan',ticket='ticket',confirm=True))
            self.assertEqual(r.state,'paused')

    async def delayed_run(self, delay, at, plan=(0j,1.2j,-1.2+1.2j), frozen=False):
        """Live left L. Every phone packet is delivered, one group arrives late."""
        from unittest.mock import patch
        b=BLE(); fake=b.client=FakeClient(); b.confirmed=55
        rx=server.Receiver(); r=server.Runner()
        r.plan,r.plan_id=list(plan),'L'
        now=5.; pose=(0,0,0); held=[]; began=None; stopped=None
        sleep=asyncio.sleep
        def packet():
            data=dict(timestamp_ns=int(now*1e9),latitude=13.,longitude=80.,speed_mps=0,
                      heading_deg=math.degrees(pose[2])%360,engine='R5',session='s',
                      motion='rolling',east_m=pose[0],north_m=pose[1])
            return json.dumps(data).encode()
        async def tick(dt):
            nonlocal now,pose,began,stopped
            while dt>1e-9:
                d=min(.05,dt); dt-=d; now+=d
                cmd=fake.commands[-1] if fake.commands else 'S'
                if cmd.startswith('V,') and not frozen:
                    pose=advance(pose,tuple(map(float,cmd.split(',')[1:])),d)
                if began is None and at(r,pose): began=now
                held.append(packet())
                if began is None or now-began>=delay:
                    for raw in held: rx.datagram_received(raw,('127.0.0.1',1))
                    held.clear()
            r.beat=now
            if now>90: raise RuntimeError('test timeout')
            if r.state=='paused':
                stopped=stopped or now-began
                r.abort='Operator stop'
            await sleep(0)
        with patch.multiple(server,ble=b,rx=rx,run=r,MOTORS=True,clock=lambda:now),patch.object(asyncio,'sleep',tick):
            await tick(1.)
            r.start(dict(mode='live',owner='owner',id='L',confirm=True))
            await r.task
        return r,fake.commands,stopped,pose

    async def test_short_wifi_delay_keeps_driving(self):
        for at in (lambda r,p:r.active and north(p)>.3, lambda r,p:r.active and p[2]<-.2):
            r,commands,stopped,pose=await self.delayed_run(.55,at)
            self.assertEqual(r.state,'completed',r.reason)
            self.assertIsNone(stopped)
            self.assertEqual([c for c in commands if c in ('A','S')],['A','S'])
            self.assertLess(math.dist(pose[:2],(-1.2,1.2)),.15)

    async def test_long_wifi_loss_still_stops(self):
        r,commands,stopped,pose=await self.delayed_run(3.,lambda r,p:r.active and north(p)>.3)
        self.assertEqual(r.state,'stopped')
        self.assertLessEqual(stopped,server.COAST_MAX+.25)
        self.assertEqual(commands[-1],'S')

    async def test_loss_near_finish_stops_sooner(self):
        r,commands,stopped,pose=await self.delayed_run(3.,lambda r,p:r.active and north(p)>1.,plan=(0j,1.2j))
        self.assertLess(stopped,server.COAST_MAX-.05)
        self.assertLess(pose[1],1.3)

    async def test_resume_after_loss_during_turn(self):
        """The robot turns on unseen while stopping. Resume from there."""
        from unittest.mock import patch
        for moved,allowed in (((.02,.55,.9),True),((.9,.5,.9),False)):
            r=server.Runner(); r.plan,r.plan_id=[0j,.6j,.6+.6j],'L'
            r.mode='shadow'; r.owner='owner'; r.state='running'
            r.pause_requested=r.feedback_hold=True; r.detail={}
            rx=server.Receiver(); now=5.
            rx.good,rx.last,rx.pose,rx.stamp=20,now-2,(0,.55,.2),1
            sleep=asyncio.sleep; n=0
            async def tick(dt):
                nonlocal now,n
                now+=dt; n+=1; r.beat=now
                if n>5: rx.last=now; rx.stamp+=1; rx.pose=moved
                if n==10:
                    d=dict(owner='owner',id='L',ticket=r.ticket,confirm=True)
                    if allowed: r.resume(d); r.pause_requested=False
                    else:
                        with self.assertRaisesRegex(RuntimeError,'Phone moved'): r.resume(d)
                        r.abort='Operator stop'
                await sleep(0)
            r.beat=now
            with patch.multiple(server,rx=rx,clock=lambda:now),patch.object(asyncio,'sleep',tick):
                if allowed:
                    await r.hold(False); self.assertEqual(r.state,'running')
                else:
                    with self.assertRaisesRegex(RuntimeError,'Operator stop'): await r.hold(False)

    def packet(self, stamp, engine='R5', session='s', **more):
        d=dict(timestamp_ns=stamp,latitude=13.,longitude=80.,heading_deg=0,speed_mps=0,engine=engine,
               session=session,motion='gps' if engine=='GPS' else 'still',east_m=0.,north_m=0.)
        d.update(more)
        return json.dumps(d).encode()

    def test_two_modes(self):
        from unittest.mock import patch
        now=5.
        with patch.multiple(server,PHONE=None,clock=lambda:now):
            rx=server.Receiver(); send=lambda *a,**k: rx.datagram_received(self.packet(*a,**k),('127.0.0.1',1))
            gps=dict(east_m=3.,north_m=4.,accuracy_m=4.1,age_ms=900,source='Fused')
            # Mode 2: INS drives, GPS rides along and may jump freely.
            for i in range(12):
                now+=.05; send(i+1,north_m=.01*i,gps=dict(gps,east_m=3.+5*i))
            self.assertTrue(rx.ready()); self.assertEqual(rx.mode,'INS'); self.assertEqual(rx.dropped,0)
            self.assertAlmostEqual(rx.pose[1],.11); self.assertEqual(rx.tracks['gps'],(58.,4.))
            # INS keeps its jump filter.
            now+=.05; send(20,north_m=2.); self.assertEqual(rx.dropped,1)
            # Broken GPS data never costs an INS packet.
            for bad in (None,[],{},dict(east_m='x',north_m=1),dict(east_m=float('inf'),north_m=1),dict(gps,accuracy_m='?',age_ms=[])):
                now+=.05; n=rx.count; send(int(now*1e9),north_m=.11,gps=bad); self.assertEqual(rx.count,n+1)
            # Mode 1 is a new recording. Metre jumps are shown, not rejected.
            dropped=rx.dropped
            for i in range(12):
                now+=.05; send(int(now*1e9),'GPS','g',east_m=6.*(i%2),gps=gps)
            self.assertTrue(rx.ready()); self.assertEqual(rx.mode,'GPS'); self.assertEqual(rx.dropped,dropped)
            self.assertIsNone(rx.tracks['ins'])
            now+=.05; send(int(now*1e9),'GPS','g',ins=dict(east_m=.5,north_m=1.),gps=gps)
            self.assertEqual(rx.tracks['ins'],(.5,1.))
            json.dumps(rx.motion_metrics())

    def test_phone_address_can_change(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        now=5.; idle=SimpleNamespace(active=False,state='idle',mode='idle')
        live=SimpleNamespace(active=True,state='running',mode='live')
        with patch.multiple(server,PHONE=None,run=idle,clock=lambda:now):
            rx=server.Receiver(); n=0
            def send(ip,session='s',count=12,raw=None):
                nonlocal now,n
                for _ in range(count):
                    now+=.05; n+=1
                    rx.datagram_received(raw or self.packet(n*50_000_000,session=session),(ip,1))
            send('192.168.0.4'); self.assertTrue(rx.ready()); self.assertEqual(rx.source,'192.168.0.4')
            # A second device cannot take over while the phone is streaming.
            for _ in range(5): send('192.168.0.9','x',1); send('192.168.0.4',count=1)
            self.assertEqual((rx.source,rx.wrong),('192.168.0.4',5))
            # Hotspot: same recording, new address.
            now+=3; send('10.89.17.24'); self.assertTrue(rx.ready()); self.assertEqual(rx.source,'10.89.17.24')
            # Another phone, new recording.
            now+=3; send('172.20.10.3','t'); self.assertTrue(rx.ready()); self.assertEqual(rx.source,'172.20.10.3')
            # Junk from elsewhere does not steal the link.
            now+=3; send('10.0.0.7',raw=b'hello'); self.assertEqual(rx.source,'172.20.10.3')
            # Never during a run, even after silence.
            server.run=live; now+=3; wrong=rx.wrong; send('10.0.0.8','t'); self.assertEqual(rx.source,'172.20.10.3')
            self.assertEqual(rx.wrong,wrong+12)
            server.run=idle
        with patch.multiple(server,PHONE='10.1.1.1',run=idle):
            rx=server.Receiver(); rx.datagram_received(self.packet(1),('10.2.2.2',1))
            self.assertEqual(rx.wrong,1); self.assertIn('10.2.2.2',rx.diagnostic())

    def test_accuracy_test(self):
        import tempfile, pathlib
        from types import SimpleNamespace
        from accuracy import AccuracyTest
        path=pathlib.Path(tempfile.mkdtemp())/'logs'/'a.csv'; t=AccuracyTest(path)
        rx=SimpleNamespace(tracks=dict(ins=(1.,1.),gps=None),session='s',mode='INS',gps_info=dict(accuracy_m=4.),ready=lambda:True)
        with self.assertRaisesRegex(ValueError,'Both INS and GPS'): t.start(rx,0)
        rx.tracks=dict(ins=(1.,1.),gps=(9.,9.)); t.start(rx,0)
        rx.tracks=dict(ins=(1.,2.1),gps=(12.,13.))
        for bad in (None,-1,float('nan'),'1',True):
            with self.assertRaises(ValueError): t.finish(rx,5,bad,'')
        t.finish(rx,5,1.2,'straight')
        r=t.rows[0]; self.assertEqual((r['ins_error_m'],r['gps_error_m']),(.1,3.8))
        # A test that GPS wins is kept and counted as such.
        t.start(rx,6); rx.tracks=dict(ins=(1.,4.1),gps=(13.,13.)); t.finish(rx,9,1.,'')
        s=t.status(rx)['summary']; self.assertEqual((s['tests'],s['ins_better']),(2,1))
        self.assertEqual(AccuracyTest(path).rows,t.rows)
        t.start(rx,10); rx.session='other'
        self.assertIn('cancelled',t.status(rx)['note']); self.assertIsNone(t.zero)

    def test_run_tracks_share_the_drawing_frame(self):
        from types import SimpleNamespace
        h=.7; rx=SimpleNamespace(pose=(2.,3.,h),stamp=1,tracks=dict(ins=(2.,3.),gps=(50.,60.)),run_measurement=None)
        r=server.RunMeasurement(Tracker([0j,1j],rx.pose),rx)
        d=math.sin(h),math.cos(h)
        rx.tracks=dict(ins=(2+d[0],3+d[1]),gps=(50+2*d[0],60+2*d[1]))
        r.observe((2+d[0],3+d[1],h),2)
        for k,y in (('ins',1),('gps',2)):
            self.assertAlmostEqual(r.tracks[k][0],0); self.assertAlmostEqual(r.tracks[k][1],y)

    async def test_gps_mode_cannot_run_away(self):
        """GPS that sits still, or jumps sideways, ends a live run by itself."""
        from unittest.mock import patch
        for east,reason in ((0.,'No measured forward progress'),(4.,'Off path')):
            b=BLE(); fake=b.client=FakeClient(); b.confirmed=55
            rx=server.Receiver(); r=server.Runner(); r.plan,r.plan_id=[0j,1.2j,-1.2+1.2j],'L'
            now=5.; sleep=asyncio.sleep; start=None
            async def tick(dt):
                nonlocal now
                while dt>1e-9:
                    dt-=.05; now+=.05
                    e=east if r.active and now-start>1 else 0.
                    rx.datagram_received(self.packet(int(now*1e9),'GPS','g',east_m=e),('127.0.0.1',1))
                r.beat=now; await sleep(0)
            with patch.multiple(server,ble=b,rx=rx,run=r,MOTORS=True,PHONE=None,clock=lambda:now),patch.object(asyncio,'sleep',tick):
                start=now; await tick(1.); start=now
                r.start(dict(mode='live',owner='owner',id='L',confirm=True)); await r.task
            self.assertEqual(r.state,'fault'); self.assertIn(reason,r.reason)
            self.assertLess(now-start,4); self.assertEqual(fake.commands[-1],'S')

    async def test_frozen_pose_still_faults(self):
        r,commands,stopped,pose=await self.delayed_run(0.,lambda r,p:False,frozen=True)
        self.assertEqual(r.state,'fault')
        self.assertIn('No measured forward progress',r.reason)
        self.assertEqual(commands[-1],'S')


def north(pose):
    return pose[1]


if __name__=='__main__':
    unittest.main(verbosity=2)
