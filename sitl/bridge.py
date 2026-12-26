"""Lockstep bridge: ArduPilot SITL (`--model JSON`, servo packets to UDP 9002) <-> Kart (CARLA, kinematic CartBody).

Each servo packet from ArduPilot advances the cart's bicycle model by DT (200 Hz physics) and is answered with one JSON
state line; every TICK_DT of sim time the CARLA world is ticked once (sensors render) and the rig drains its queues.
ArduPilot does not advance its clock until it gets the reply, so CARLA, the rig and the firmware stay in lockstep.

Frames: CARLA x fwd / y right / z up (yaw clockwise from +x)  ->  NED (n=x, e=y, d=-z), yaw numerically equal.
NED origin = cart centre at episode start = SITL --home. Servo map (rover.parm sets SERVOn_MIN/MAX/TRIM 1000/2000/1500):
SERVO1 = steering (-1..1 = full lock), SERVO3 = throttle; negative throttle becomes brake (the cart has no reverse).
"""
import json, math, socket, struct
from cart_body import CartBody

DT = 0.005           # physics step per servo packet (ArduPilot adapts its frame rate to it); Rover's loop is 50 Hz
MAGIC16, MAGIC32 = 18458, 29569
G = 9.80665


def pwm_to_unit(p):
    return 0.0 if p < 900 else max(-1.0, min(1.0, (p - 1500) / 500.0))  # pwm 0 = channel not yet output


class Bridge:
    def __init__(self, kart, rig=None, tick_dt=0.05, port=9002):
        self.k, self.car, self.rig, self.tick_dt = kart, kart.car, rig, tick_dt
        self.car._place = lambda: None  # sub-steps only move the model; the CARLA anchor is placed once per world tick
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); self.sock.bind(("127.0.0.1", port))
        self.x0, self.y0 = self.car.centre(); self.z0 = self.car._ground(self.x0, self.y0)
        self.t, self.since_tick, self.ticks, self.frame_count, self.reply = 0.0, 0.0, 0, -1, None
        self.prev_v, self.prev_th, self.collisions, self.peak_ms = self.car.v, self.car.th, 0, 0.0
        self.cmd, self.frame, self.live = (0.0, 0.0, 0.0), None, True
        self.park = False  # parking brake: full brake whatever ArduPilot asks (LOITER alone creeps up to 1 m)

    def step(self, timeout=10.0):
        """Serve one servo packet. Returns False if ArduPilot sent nothing for `timeout` wall seconds."""
        self.sock.settimeout(timeout)
        try: data, addr = self.sock.recvfrom(512)
        except socket.timeout: return False
        magic, _rate, fc = struct.unpack_from("<HHI", data)
        if magic == MAGIC16: pwm = struct.unpack_from("<16H", data, 8)
        elif magic == MAGIC32: pwm = struct.unpack_from("<32H", data, 8)
        else: return True
        if fc != self.frame_count or self.reply is None:  # a repeated frame_count is ArduPilot resending: answer again, no step
            self.frame_count = fc; self._physics(pwm_to_unit(pwm[0]), pwm_to_unit(pwm[2]))
            self.reply = self._state()
        self.sock.sendto(self.reply, addr)
        return True

    def _physics(self, steer, thr):
        self.cmd = (0.0, steer, 1.0) if self.park else (max(thr, 0.0), steer, max(-thr, 0.0))
        was = self.car.collided
        self.car.apply_control(*self.cmd); self.car.advance(DT)
        if self.car.collided and not was: self.collisions += 1
        self.peak_ms = max(self.peak_ms, self.car.v)
        self.t += DT; self.since_tick += DT
        if self.since_tick >= self.tick_dt - 1e-9:
            self.since_tick -= self.tick_dt
            if not (self.live or self.car.v > 0): return  # pre-AUTO setup: cart parked, skip the 50 ms CARLA render
            CartBody._place(self.car); self.frame = self.k.world.tick(); self.ticks += 1
            if self.rig is not None: self.rig.on_tick(self.frame)

    def tick_idle(self):
        """Advance the world without ArduPilot (control run): neutral controls, one CARLA tick."""
        for _ in range(round(self.tick_dt / DT)): self._physics(0.0, 0.0)

    def _state(self):
        c = self.car; th, v = c.th, c.v
        r = ((th - self.prev_th + math.pi) % (2 * math.pi) - math.pi) / DT
        ax = (v - self.prev_v) / DT
        self.prev_th, self.prev_v = th, v
        cx, cy = c.centre()
        msg = {"timestamp": self.t,
               "imu": {"gyro": [0.0, 0.0, r], "accel_body": [ax, v * r, -G]},  # FRD; level ground so specific force z = -g
               "position": [cx - self.x0, cy - self.y0, 0.0],                     # flat campus (CartBody has no pitch/roll)
               "attitude": [0.0, 0.0, th],
               "velocity": [v * math.cos(th), v * math.sin(th), 0.0],
               "rc": {"rc_1": 1500, "rc_2": 1500, "rc_3": 1500, "rc_4": 1500}}   # sticks centred so RC is present/neutral
        return ("\n" + json.dumps(msg, separators=(", ", ":")) + "\n").encode()  # SIM_JSON sscanf needs "key":[a, b, c]

    def pose(self):
        """(x, y, yaw_deg) of the cart centre in CARLA coordinates."""
        cx, cy = self.car.centre(); return cx, cy, math.degrees(self.car.th)

    def close(self):
        self.sock.close()
