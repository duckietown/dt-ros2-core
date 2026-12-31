"""Safety checks of the controller on a 1-D vertical drone, ROS stubbed."""

import sys
import types
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

for m in (
    "rclpy",
    "rclpy.clock",
    "rclpy.qos",
    "rclpy.signals",
    "rclpy.time",
    "geometry_msgs",
    "geometry_msgs.msg",
    "mavros_msgs",
    "mavros_msgs.msg",
    "mavros_msgs.srv",
    "sensor_msgs",
    "sensor_msgs.msg",
    "std_msgs",
    "std_msgs.msg",
    "std_srvs",
    "std_srvs.srv",
):
    sys.modules[m] = MagicMock()


class Node:
    """Stand-in for rclpy.node.Node."""

    def __init__(self, name: str) -> None:
        """Do nothing."""

    def declare_parameter(self, name: str, value: object) -> NS:
        """Return the default."""
        return NS(value=value)

    def get_parameter(self, name: str) -> NS:
        """use_sim_time is off."""
        return NS(value=False)

    def __getattr__(self, name: str) -> MagicMock:
        """Any other ROS call."""
        return MagicMock()


sys.modules["rclpy.node"] = types.SimpleNamespace(Node=Node)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pid_controller import pid_controller_node as H  # noqa: E402

HOVER, G, DT = 0.47, 9.81, 0.001
OK = NS(armed=True, mode="OFFBOARD", system_status=4)


class Sim:
    """1-D drone: thrust HOVER holds it, height seen 34 ms late."""

    def __init__(self, clock: list) -> None:
        """Create the node on the floor, disarmed."""
        self.clock = clock
        clock[0] = 1000.0
        self.n = H.PIDControllerNode()
        self.n.age = lambda m: getattr(m, "age", 0.0)
        self.z = self.v = self.t = self.nxt = 0.0
        self.hist = [0.0]
        self.pin = None
        self.lost = False
        self.flow = False
        self.n.state = NS(armed=False, mode="STABILIZED", system_status=3)

    def feed(self) -> None:
        """Height (unless lost) and flow heartbeat into the node."""
        if not self.lost:
            self.n.on_alt(NS(range=self.hist[max(0, len(self.hist) - 34)]))
        self.n.hb_t = self.clock[0]
        if self.flow:
            self.n.v, self.n.v_t = (0.0, 0.0), self.clock[0]

    def ready(self) -> tuple[bool, str]:
        """Arm in OFFBOARD and take off."""
        self.step(2.0)
        self.n.act("arm")
        self.n.state = OK
        return self.n.act("takeoff")

    def step(self, secs: float) -> None:
        """Run the drone and the node for secs."""
        end = self.t + secs
        while self.t < end:
            if self.t >= self.nxt:
                self.nxt += 1 / H.RATE
                self.feed()
                self.n.loop()
            a = G * (self.n.thr / HOVER - 1) - 0.3 * self.v
            if self.z <= 0 and a < 0:
                a, self.v = 0.0, 0.0
            self.v += a * DT
            self.z = max(0.0, self.z + self.v * DT)
            if self.pin is not None and self.z >= self.pin:
                self.z, self.v = self.pin, min(self.v, 0.0)
            self.hist.append(self.z)
            self.t += DT
            self.clock[0] = 1000 + self.t


@pytest.fixture
def sim(monkeypatch: pytest.MonkeyPatch):  # noqa: ANN201
    """Factory of Sims on a fake clock."""
    clock = [1000.0]
    monkeypatch.setattr(H.time, "monotonic", lambda: clock[0])
    return lambda: Sim(clock)


def test_sim_time_drives_timeouts(sim) -> None:  # noqa: ANN001
    """With use_sim_time the height goes stale on /clock, not the wall."""
    s = sim()
    s.n.sim = True
    t = [500.0]
    s.n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(t[0] * 1e9)))
    s.n.on_alt(NS(range=0.01))
    s.clock[0] += 10.0
    assert s.n.now() - s.n.h_t < H.H_STALE
    t[0] += 1.0
    assert s.n.now() - s.n.h_t > H.H_STALE


def test_takeoff_guards(sim) -> None:  # noqa: ANN001
    """Takeoff only in OFFBOARD, fresh height, on the floor, with flow."""
    s = sim()
    s.step(2.0)
    s.n.state = NS(armed=True, mode="POSCTL", system_status=4)
    s.n.phase = "armed"
    assert not s.n.act("takeoff")[0]
    s.n.state = OK
    s.clock[0] += 1.0
    assert not s.n.act("takeoff")[0], "stale height"
    s.n.on_alt(NS(range=0.2))
    s.n.hb_t = s.clock[0]
    assert not s.n.act("takeoff")[0], "off the floor"
    s.n.on_alt(NS(range=0.01))
    s.n.hb_t = None
    assert not s.n.act("takeoff")[0], "no flow heartbeats"
    s.n.hb_t = s.clock[0]
    assert s.n.act("takeoff")[0]


def test_climb_holds_hover_height(sim) -> None:  # noqa: ANN001
    """A normal takeoff settles at hover_height."""
    s = sim()
    assert s.ready()[0]
    s.step(15.0)
    assert abs(s.z - s.n.target) < 0.03, f"z {s.z:.3f}"


@pytest.mark.parametrize(
    "state",
    [
        NS(armed=True, mode="CMODE(655360)", system_status=8),
        NS(armed=True, mode="AUTO.LAND", system_status=4),
    ],
)
def test_px4_leaves_offboard(sim, state) -> None:  # noqa: ANN001
    """PX4 termination or mode change: idle, thrust 0, no jump back."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.n.state = state
    s.step(0.2)
    assert s.n.phase == "idle"
    assert s.n.thr == 0.0
    s.n.state = OK
    s.step(1.0)
    assert s.n.thr == 0.0


def test_failsafe_left_on_disarm(sim) -> None:  # noqa: ANN001
    """The failsafe descent ends when PX4 disarms."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.n.phase, s.n.fs_since = "failsafe", s.clock[0]
    s.n.state = NS(armed=False, mode="OFFBOARD", system_status=4)
    s.step(0.2)
    assert s.n.phase == "idle"
    assert s.n.thr == 0.0


def test_land_cannot_delay_failsafe_kill(sim) -> None:  # noqa: ANN001
    """LAND while the height is lost keeps the 6 s kill timer."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.lost = True
    s.step(0.5)
    assert s.n.phase == "failsafe"
    fs_since = s.n.fs_since
    for _ in range(4):
        assert not s.n.act("land")[0]
        s.step(1.5)
    assert s.n.fs_since == fs_since
    assert s.n.phase == "idle"
    assert s.n.thr == 0.0


def test_land_after_height_returns_goes_down(sim) -> None:  # noqa: ANN001
    """LAND after the height returns goes down, not up first."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.lost = True
    s.step(0.7)
    s.lost = False
    s.step(0.2)
    assert s.n.phase == "failsafe"
    z0 = s.z
    assert s.n.act("land")[0]
    z_max = z0
    for _ in range(40):
        s.step(0.05)
        z_max = max(z_max, s.z)
    assert z_max < z0 + 0.05, f"climbed {z_max - z0:.3f} m"


def test_integral_bounded_when_pinned(sim) -> None:  # noqa: ANN001
    """Held at 15 cm for 60 s, the integral stays bounded; it then lands."""
    s = sim()
    s.pin = 0.15
    s.ready()
    s.step(60.0)
    assert abs(s.n.iz) <= (s.n.cap - s.n.K) / s.n.ki + 1e-9
    s.pin = None
    s.n.act("land")
    s.step(15.0)
    assert s.n.phase == "armed"
    assert s.z < 0.01


def test_nan_flow_dropped_and_d_reset(sim) -> None:  # noqa: ANN001
    """Non-finite flow is ignored; the D filter resets on stale flow."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.n.on_flow(NS(twist=NS(twist=NS(linear=NS(x=0.1, y=0.0)))))
    s.n.on_flow(NS(twist=NS(twist=NS(linear=NS(x=float("nan"), y=0.0)))))
    assert s.n.v == (0.1, 0.0)
    s.n.xy(s.clock[0])
    s.n.on_flow(NS(twist=NS(twist=NS(linear=NS(x=0.3, y=0.0)))))
    s.n.xy(s.clock[0] + 0.05)
    assert s.n.dx != 0.0
    s.n.xy(s.clock[0] + 1.0)
    assert s.n.dx == 0.0


def test_old_readings_ignored(sim) -> None:  # noqa: ANN001
    """Height and flow measured too long ago are ignored."""
    s = sim()
    s.step(2.0)
    s.n.on_alt(NS(range=0.2, age=H.H_STALE + 0.1))
    assert s.n.h != 0.2
    v = NS(linear=NS(x=0.5, y=0.0))
    s.n.on_flow(NS(twist=NS(twist=v), age=H.FLOW_STALE + 0.1))
    assert s.n.v != (0.5, 0.0)
    s.n.on_alt(NS(range=0.2, age=0.25))
    assert s.n.h == 0.2
    assert s.n.h_t == pytest.approx(s.clock[0] - 0.25)


def test_xy_on_needs_heartbeats(sim) -> None:  # noqa: ANN001
    """XY on is refused without flow heartbeats, XY off always works."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.n.hb_t = s.clock[0] - 1.0
    assert not s.n.act("xy_on")[0]
    assert s.n.act("xy_off")[0]


def test_exit_in_flight_lands(sim, monkeypatch) -> None:  # noqa: ANN001
    """Shutdown while flying lands before returning."""
    s = sim()
    s.ready()
    s.step(10.0)
    monkeypatch.setattr(H.rclpy, "ok", lambda: True)
    monkeypatch.setattr(H.rclpy, "spin_once", lambda *_, **__: s.step(0.05))
    H.land_before_exit(s.n)
    assert s.n.phase == "armed"
    assert s.z < 0.01


def test_exit_lands_in_slow_simulator(sim, monkeypatch) -> None:  # noqa: ANN001
    """At 0.44x real time the landing still ends before the exit."""
    s = sim()
    s.ready()
    s.step(10.0)
    wall = [0.0]
    s.n.sim = True
    s.n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=s.clock[0] * 1e9))
    monkeypatch.setattr(H.time, "monotonic", lambda: wall[0])

    def spin(_: object, timeout_sec: float) -> None:
        wall[0] += timeout_sec
        s.step(0.44 * timeout_sec)

    monkeypatch.setattr(H.rclpy, "ok", lambda: True)
    monkeypatch.setattr(H.rclpy, "spin_once", spin)
    H.land_before_exit(s.n)
    assert s.n.phase == "armed", f"still {s.n.phase} at {s.z:.2f} m"
    assert s.z < 0.02


def test_clock_back_goes_idle(sim) -> None:  # noqa: ANN001
    """A clock that jumps back ends the flight and drops old times."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    assert s.n.act("nudge_left")[0]
    s.clock[0] = 1.5
    s.n.loop()
    assert s.n.phase == "idle"
    assert s.n.thr == 0.0
    assert s.n.nudge_speed(s.clock[0]) == (0.0, 0.0)
    assert s.n.h_t is None


def test_exit_leaves_px4_takeover_alone(sim) -> None:  # noqa: ANN001
    """On exit, force-disarm only while PX4 is in OFFBOARD."""
    s = sim()
    s.ready()
    s.step(10.0)
    s.n.state = NS(armed=True, mode="AUTO.LAND", system_status=4)
    s.step(0.2)
    s.n.cli_cmd = MagicMock()
    H.kill_on_exit(s.n)
    s.n.cli_cmd.call_async.assert_not_called()
    s.n.state = OK
    H.kill_on_exit(s.n)
    s.n.cli_cmd.call_async.assert_called_once()


def test_link_loss(sim) -> None:  # noqa: ANN001
    """No link ever: keeps flying; gap 1.5 s: flying; over 2 s: lands."""
    s = sim()
    s.ready()
    s.step(10.0)
    assert s.n.phase == "fly"
    s = sim()
    s.ready()
    for _ in range(200):
        s.n.link_t = s.clock[0]
        s.step(0.05)
    s.step(1.5)
    assert s.n.phase == "fly"
    s.step(1.0)
    assert s.n.phase == "land"
    s.step(15.0)
    assert s.n.phase == "armed"
    assert s.z < 0.01


def test_battery(sim) -> None:  # noqa: ANN001
    """Off by default; set, a short dip flies on, 1 s under it lands."""
    s = sim()
    s.n.land_v = 14.3
    s.ready()
    s.step(10.0)
    s.n.vbat = 14.2
    s.step(0.5)
    assert s.n.phase == "fly"
    s.n.vbat = 14.5
    s.step(0.5)
    s.n.vbat = 14.2
    s.step(1.2)
    assert s.n.phase == "land"
    s = sim()
    assert s.n.land_v == 0.0
    s.ready()
    s.step(10.0)
    s.n.vbat = 13.0
    s.step(2.0)
    assert s.n.phase == "fly"


def test_nudge_guards(sim) -> None:  # noqa: ANN001
    """Nudges only in the air, after the climb, one at a time."""
    s = sim()
    s.flow = True
    s.step(2.0)
    assert not s.n.act("nudge_forward")[0], "on the floor"
    ok, text = s.ready()
    assert ok
    assert text.endswith(" s"), text
    assert not s.n.act("nudge_forward")[0], "still climbing"
    s.step(10.0)
    assert s.n.act("nudge_forward")[0]
    assert not s.n.act("nudge_up")[0], "busy"
    s.step(H.NUDGE_T + H.NUDGE_SETTLE + 0.1)
    assert s.n.act("nudge_left")[0]


def test_nudge_speed_pulse(sim) -> None:  # noqa: ANN001
    """The speed target is a 15 cm pulse in the pressed direction."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    s.n.act("nudge_right")
    t0, dist = s.clock[0], 0.0
    for i in range(int(H.NUDGE_T * H.RATE) + 5):
        vx, vy = s.n.nudge_speed(t0 + i / H.RATE)
        assert vx == 0.0
        assert vy <= 0.0
        assert abs(vy) <= H.NUDGE_V
        dist += -vy / H.RATE
    assert dist == pytest.approx(0.15, abs=0.01)
    assert s.n.nudge is None


def test_nudge_freezes_integrators(sim) -> None:  # noqa: ANN001
    """The velocity integrators do not learn during a nudge."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    s.n.ix = 0.1
    s.n.act("nudge_forward")
    for _ in range(20):
        s.n.on_flow(NS(twist=NS(twist=NS(linear=NS(x=0.0, y=0.0)))))
        s.step(0.05)
    assert s.n.ix == 0.1


def test_nudge_height_limits(sim) -> None:  # noqa: ANN001
    """Height nudges move 10 cm, stay in 0.4-0.7 m, reset at takeoff."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    wait = H.NUDGE_DH / H.CLIMB_RATE + H.NUDGE_SETTLE + 0.1
    assert s.n.act("nudge_up")[0]
    assert s.n.target == pytest.approx(0.7)
    s.step(wait)
    ok, text = s.n.act("nudge_up")
    assert not ok
    assert text.startswith("top")
    s.step(4.0)
    assert abs(s.z - 0.7) < 0.03, f"z {s.z:.3f}"
    for _ in range(3):
        assert s.n.act("nudge_down")[0]
        s.step(wait)
    ok, text = s.n.act("nudge_down")
    assert not ok
    assert text.startswith("bottom")
    s.n.act("land")
    s.step(15.0)
    s.n.act("takeoff")
    assert s.n.target == s.n.hover


def test_land_cancels_nudge(sim) -> None:  # noqa: ANN001
    """LAND during a nudge drops the speed target."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    s.n.act("nudge_back")
    s.step(0.3)
    s.n.act("land")
    assert s.n.nudge_speed(s.clock[0]) == (0.0, 0.0)


def test_nudge_needs_fresh_flow(sim) -> None:  # noqa: ANN001
    """A sideways nudge is refused without a fresh flow speed."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    s.flow = False
    s.step(H.FLOW_STALE + 0.1)
    ok, text = s.n.act("nudge_left")
    assert not ok
    assert text.startswith("no flow")
    assert s.n.act("nudge_up")[0], "height nudges need no flow"


def test_nudge_waits_for_slow_ramp(sim) -> None:  # noqa: ANN001
    """With a late loop, a nudge waits until the setpoint has arrived."""
    s = sim()
    s.flow = True
    s.ready()
    s.step(10.0)
    assert s.n.act("nudge_up")[0]
    s.n.sp = s.n.target - 0.05
    s.clock[0] += H.NUDGE_DH / H.CLIMB_RATE + H.NUDGE_SETTLE + 1.0
    ok, text = s.n.act("nudge_down")
    assert not ok
    assert text.startswith("busy: still moving")


def test_height_nudge_keeps_xy_without_xy_auto(sim) -> None:  # noqa: ANN001
    """With xy_at_takeoff off, a height nudge does not drop XY control."""
    s = sim()
    s.flow = True
    s.n.xy_auto = False
    s.ready()
    s.step(10.0)
    assert s.n.act("xy_on")[0]
    s.step(1.0)
    assert s.n.alpha == 1.0
    assert s.n.act("nudge_up")[0]
    s.step(0.5)
    assert s.n.alpha == 1.0


def test_nudge_up_stays_under_max_height(sim) -> None:  # noqa: ANN001
    """UP stops 10 cm under max_height when that is below 0.7 m."""
    s = sim()
    s.flow = True
    s.n.h_max = 0.75
    s.ready()
    s.step(10.0)
    ok, text = s.n.act("nudge_up")
    assert not ok
    assert text.startswith("top")
