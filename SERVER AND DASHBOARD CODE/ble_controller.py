"""Laptop BLE link. Only the explicit bench reverse action permits negative v."""
import asyncio
import math
import time

UUID = "12345678-1234-1234-1234-1234567890AC"


HELD = ("The ESP32 is holding an emergency stop, motors off. Press its EN (reset) button "
        "or switch its power off and on, then press Connect ESP32.")
STOP_TRIES = 3.0    # s. The ESP32 stops by itself 0.4 s after the last command
OLD_LIMIT = 120     # Highest pivot PWM the firmware before R6.3 accepts
NEW_LIMIT = 200     # MAX_PIVOT_PWM in SbotDrive.ino
SILENCE = .35       # s between commands, just inside the ESP32 watchdog


class LinkDelay(RuntimeError):
    """A drive command came too late. The link itself is still up."""


class BLE:
    def __init__(self):
        self.client = None
        self.lock = asyncio.Lock()
        self.last = ""
        self.armed = False
        self.emergency = False      # Emergency stop pressed. Needs an ESP32 reset
        self.emergency_held = False # The ESP32 has confirmed that it holds it
        self.unconfirmed = False    # A stop went unanswered. Connect checks again
        self.fed = 0
        self.old_firmware = False
        self.pivot = self.confirmed = None

    @property
    def limit(self):
        return OLD_LIMIT if self.old_firmware else NEW_LIMIT

    @property
    def latched(self):
        return self.emergency or self.unconfirmed

    @property
    def advice(self):
        if self.emergency:
            return (HELD if self.emergency_held else
                    "Emergency stop. Cut motor power if a wheel turns, then press Connect ESP32.")
        if self.unconfirmed:
            return ("Bluetooth failed while stopping. The ESP32 should stop by itself within 0.4 s. "
                    "Cut motor power if a wheel turns, then press Connect ESP32.")
        return ""

    @property
    def connected(self):
        return bool(self.client and self.client.is_connected)

    def lost(self, client):
        if client is self.client:
            self.armed = False
            self.confirmed = None

    async def connect(self):
        async with self.lock:
            if self.connected:
                if not self.latched:
                    return
                try:
                    return await self.verify()
                except Exception:
                    if self.connected and self.emergency_held:
                        raise
                    await self.drop()
            await self.drop()
            from bleak import BleakClient, BleakScanner
            device = await BleakScanner.find_device_by_name("ROBOT_ESP32", timeout=12)
            if device is None:
                raise RuntimeError("ROBOT_ESP32 not found. Check its power and close other BLE clients.")
            self.client = BleakClient(device, disconnected_callback=self.lost, timeout=10)
            try:
                await self.client.connect()
                await self.verify()
            except BaseException:
                await self.drop()
                raise

    async def drop(self):
        client, self.client = self.client, None
        self.armed = False
        self.confirmed = None
        if client is not None:
            try:
                await client.disconnect()
            except Exception:
                pass    # Already gone

    async def verify(self):
        """Clear a stop only when the ESP32 itself answers that it is disarmed.

        An emergency stop is kept in the ESP32 until it is reset. An answer of
        OK,S after it was held therefore proves that somebody reset the robot.
        """
        if self.emergency and not self.emergency_held:
            await self.halt()
        if not await self.stop("S"):
            self.emergency = self.emergency_held = True
            raise RuntimeError(HELD)
        self.emergency = self.emergency_held = self.unconfirmed = False
        self.old_firmware = False   # it may have been updated since
        if self.pivot is not None:
            await self.configure()

    async def stop(self, code):
        """Repeat a stop until the ESP32 answers. True if it answers OK,S."""
        end = time.monotonic()+STOP_TRIES
        while True:
            if self.emergency and not self.emergency_held:
                code = "E"
            try:
                await self.write(code, .4)
                raw = bytes(await asyncio.wait_for(
                    self.client.read_gatt_char(UUID, use_cached=False), .35))
                if raw == b"OK,E":
                    self.emergency_held = True
                    return False
                if raw == b"OK,S" and code == "S":
                    return True
                raise RuntimeError(f"ESP32 answered {raw.decode('ascii','replace')} to {code}")
            except Exception as exc:
                if not self.connected or time.monotonic() >= end:
                    raise RuntimeError(f"Disarm not confirmed: {exc or type(exc).__name__}") from exc
            await asyncio.sleep(.05)

    async def halt(self):
        # Caller holds lock. Retry disarm only, never a velocity or arm.
        self.armed = False
        try:
            if not await self.stop("E" if self.emergency else "S"):
                self.emergency = True
        except Exception:
            self.unconfirmed = True
            raise

    async def recover(self):
        """After a late command: confirmed stop first, then arm again."""
        for attempt in range(3):
            async with self.lock:
                await self.halt()
            try:
                return await self.send('A')
            except LinkDelay:
                if attempt == 2:
                    raise

    async def configure(self):
        if self.armed or not 1 <= self.pivot <= NEW_LIMIT:
            raise ValueError("Invalid or armed PWM configuration")
        pwm = min(self.pivot, self.limit)
        await self.write(f"P,{pwm}", 2)
        try:
            await self.expect(f"OK,P,{pwm}", 2)
        except RuntimeError:
            if pwm <= OLD_LIMIT or self.old_firmware:
                raise
            # Older firmware refuses anything above 120 and stays disarmed.
            pwm = OLD_LIMIT
            await self.write(f"P,{pwm}", 2)
            await self.expect(f"OK,P,{pwm}", 2)
            self.old_firmware = True
        self.confirmed = pwm

    async def raise_pivot(self, pwm):
        """Stop, confirm a new pivot PWM while disarmed, then arm again."""
        async with self.lock:
            await self.halt()
            self.confirmed = None
            self.pivot = pwm
            await self.configure()
        await self.send('A')

    async def expect(self, expected, timeout):
        raw = await asyncio.wait_for(self.client.read_gatt_char(UUID, use_cached=False), timeout)
        if bytes(raw) != expected.encode("ascii"):
            raise RuntimeError(f"ESP32 did not confirm {expected}. Check SbotDrive firmware.")

    async def write(self, text, timeout=.19):
        if not self.connected:
            raise RuntimeError("BLE disconnected")
        if self.latched and text not in ("S", "E"):
            raise RuntimeError(self.advice)
        try:
            await asyncio.wait_for(self.client.write_gatt_char(
                UUID, text.encode("ascii"), response=True), timeout)
        except asyncio.TimeoutError as exc:
            raise LinkDelay("BLE write timeout " + text) from exc
        self.last = text

    async def send(self, command, *, reverse_test=False):
        if command == "E":
            self.emergency = True
        async with self.lock:
            if command in ("S","E"):
                return await self.halt()
            if isinstance(command, tuple):
                v, w = command
                if not (math.isfinite(v) and math.isfinite(w) and abs(v)<=.30 and abs(w)<=.50):
                    raise ValueError("Command out of bounds")
                if v < 0 and not (reverse_test and w == 0):
                    raise ValueError("Reverse is limited to the bench pulse")
                if v == 0 and w and not self.confirmed:
                    raise RuntimeError("Pivot PWM unconfirmed")
                if not self.armed:
                    raise RuntimeError("Disarmed")
                command = f"V,{v:.3f},{w:.3f}"
            elif command not in ("A", "S", "E"):
                raise ValueError("Invalid command")
            if command in ("S", "E", "A"):
                self.armed = False
            try:
                await self.write(command, .25 if command.startswith('V,') else .19)
                if command == "A":
                    try:
                        await self.expect("OK,A", .19)
                    except asyncio.TimeoutError as exc:
                        raise LinkDelay("ESP32 did not confirm arming in time") from exc
                    self.armed = not self.latched and self.connected
                elif time.monotonic()-self.fed > SILENCE:
                    # The ESP32 watchdog may have disarmed without telling us.
                    raise LinkDelay("Bluetooth command late")
                self.fed = time.monotonic()
            except BaseException:
                self.armed = False
                raise

    async def disconnect(self):
        async with self.lock:
            self.armed = False
            self.confirmed = None
            if self.connected:
                try:
                    await self.halt()
                finally:
                    await self.client.disconnect()


ble = BLE()
