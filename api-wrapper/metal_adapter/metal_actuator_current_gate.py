"""Per-actuator current limits for the two MakerMods Metal arms."""

import math
import queue
import threading
import time
from dataclasses import dataclass
from metal_settings import DEFAULTS


ACTUATOR_NAMES = ('J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'Gripper')
# Provisional datasheet families, grouped by the disabled register readback.
# Each row is (rated phase A, peak phase A, measured reduction).
J4340 = (2.5, 8.0, 40)
J6248 = (11.3, 38.7, 48)
J4310 = (2.5, 7.5, 10)
ACTUATOR_SPECS = (J4340, J6248, J4340, J4340, J4310, J4310, J4310)
SDK_REDUCTION = (40, 48, 40, 10, 10, 10, 10)
SDK_FLUX_WB = (.005055572, .003540293, .005062674, .005062674,
               .00494409, .005202444, .005249193)
REGISTER_FLUX_WB = {
    'can0': (.00439312, .00367552, .00444837, .00450694, .00444503, .00438332, .00451941),
    'can1': (.00445057, .00364163, .00443665, .00445834, .00446041, .00443208, .00442769),
}
# Both arms reported 14 pole pairs and KT_Value=0. Both factors cancel in
# live/SDK conversion; the SDK uses a gear coefficient of 1 for each joint.


@dataclass(frozen=True)
class ActuatorLimit:
    name: str
    timed_a: float
    instant_a: float
    sdk_per_phase_amp: float

    @property
    def timed_sdk(self):
        return self.timed_a * self.sdk_per_phase_amp

    @property
    def instant_sdk(self):
        return self.instant_a * self.sdk_per_phase_amp


def actuator_limits(bus, settings=DEFAULTS):
    # The two existing profile values are gripper-reference amperes. Keeping
    # these keys preserves saved profiles and applies the same ratios to J1–J6.
    timed_ratio = settings['gripper_rated_a'] / J4310[0]
    instant_ratio = settings['gripper_instant_a'] / J4310[1]
    return tuple(
        ActuatorLimit(name, rated * timed_ratio, peak * instant_ratio,
                      live_flux * reduction / (sdk_flux * sdk_reduction))
        for name, (rated, peak, reduction), live_flux, sdk_flux, sdk_reduction
        in zip(ACTUATOR_NAMES, ACTUATOR_SPECS, REGISTER_FLUX_WB[bus],
               SDK_FLUX_WB, SDK_REDUCTION)
    )


class ActuatorCurrentGate:
    def __init__(self, limit, max_temp_c=None):
        self.limit = limit
        self.max_temp_c = max_temp_c
        self.over_since = None
        self.warnings_sent = 0
        self.temp_warned = False
        self.fault = None

    def observe(self, current_sdk, now, temp_c=None):
        if self.fault is not None:
            return None
        name = self.limit.name
        magnitude = abs(current_sdk)
        if not math.isfinite(magnitude):
            self.fault = f'Invalid {name} current feedback'
        elif magnitude >= self.limit.instant_sdk:
            inferred_a = magnitude / self.limit.sdk_per_phase_amp
            self.fault = f'{name} current {inferred_a:.2f} A inferred reached instant limit'
        elif self.max_temp_c is not None:
            if type(temp_c) not in (int, float) or not math.isfinite(temp_c):
                self.fault = f'Invalid {name} temperature feedback'
            elif temp_c >= self.max_temp_c:
                self.fault = f'{name} temperature {temp_c:.0f} C reached limit ({self.max_temp_c:.0f} C)'
            elif temp_c >= self.max_temp_c - 5.0:
                if not self.temp_warned:
                    self.temp_warned = True
                    return 'temperature_high', f'{name} temperature {temp_c:.0f} C approaching limit ({self.max_temp_c:.0f} C).'
            elif temp_c <= self.max_temp_c - 7.0:
                self.temp_warned = False
        elif magnitude <= self.limit.timed_sdk:
            self.over_since = None
            self.warnings_sent = 0
        else:
            if self.over_since is None:
                self.over_since = now
            elapsed = now - self.over_since
            if elapsed >= 180:
                self.fault = f'{name} current above timed threshold for 180 seconds'
            elif elapsed >= 150 and self.warnings_sent < 2:
                self.warnings_sent = 2
                return 'current_timeout_soon', f'{name} current elevated. Thirty seconds until fault.'
            elif elapsed >= 10 and self.warnings_sent == 0:
                self.warnings_sent = 1
                return 'current_over_rated', f'{name} current above timed threshold for ten seconds.'
        if self.fault is not None:
            return 'fault', self.fault
        return None


class JointCurrentPrelimit(RuntimeError):
    pass


class ActuatorCurrentMonitor:
    """Keep sampling at idle and serialize the fault latch with motion writes."""

    def __init__(self, bus, read_current, read_rx_packets, notify, settings=DEFAULTS,
                 is_moving=lambda: False, read_temperature=None):
        self.limits = actuator_limits(bus, settings)
        gripper_max_temp_c = settings.get('gripper_max_temp_c', DEFAULTS['gripper_max_temp_c'])
        self.gates = [
            ActuatorCurrentGate(
                limit,
                max_temp_c=gripper_max_temp_c if (read_temperature is not None and limit.name == 'Gripper') else None,
            )
            for limit in self.limits
        ]
        self.latched_fault = None
        self.prelimit = None
        self.prelimit_fraction = settings.get('joint_prelimit_fraction', .8)
        self.is_moving = is_moving
        self.read_current = read_current
        self.read_temperature = read_temperature
        self.read_rx_packets = read_rx_packets
        self.notify = notify
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.notices = queue.SimpleQueue()
        self.notifier = threading.Thread(target=self._deliver, daemon=True)
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.notifier.start()
        self.thread.start()

    def stop(self):
        self.stopped.set()
        self.thread.join(timeout=2)
        self.notices.put(None)
        self.notifier.join(timeout=2)

    @property
    def fault(self):
        with self.lock:
            return self.latched_fault

    @property
    def soft_trip(self):
        with self.lock:
            return self.prelimit

    def clear_prelimit(self):
        with self.lock:
            if self.latched_fault:
                raise RuntimeError(self.latched_fault)
            currents = self.read_current()
            if len(currents) != 7 or any(
                    not math.isfinite(value) or abs(value) > limit.timed_sdk
                    for value, limit in zip(currents[:6], self.limits[:6])):
                raise RuntimeError('Joint current has not returned below timed thresholds')
            self.prelimit = None

    def command(self, write, *args):
        with self.lock:
            if self.latched_fault is not None:
                raise RuntimeError(self.latched_fault)
            if self.prelimit is not None:
                raise JointCurrentPrelimit(self.prelimit)
            return write(*args)

    def _deliver(self):
        while (event := self.notices.get()) is not None:
            try:
                self.notify(*event)
            except Exception as exc:
                print(f'Actuator current notification failed: {exc}', flush=True)

    def _run(self):
        last_rx = None
        fresh_at = time.monotonic()
        while not self.stopped.is_set():
            now = time.monotonic()
            with self.lock:
                try:
                    rx = self.read_rx_packets()
                    if rx != last_rx:
                        last_rx, fresh_at = rx, now
                    if now - fresh_at > .5:
                        raise RuntimeError('No fresh CAN feedback for the current gate')
                    currents = self.read_current()
                    if len(currents) != len(self.gates):
                        raise ValueError('SDK did not report all seven actuator currents')
                    temps = None
                    if self.read_temperature is not None:
                        temps = self.read_temperature()
                        if len(temps) != len(self.gates):
                            raise ValueError('SDK did not report all seven actuator temperatures')
                    events = [
                        gate.observe(current, now, None if temps is None else temps[index])
                        for index, (gate, current) in enumerate(zip(self.gates, currents))
                    ]
                    trip = next((event for event in events if event and event[0] == 'fault'), None)
                    if trip is None and self.prelimit is None and self.is_moving():
                        for gate, current in zip(self.gates[:6], currents[:6]):
                            if abs(current) >= gate.limit.instant_sdk * self.prelimit_fraction:
                                self.prelimit = (f'{gate.limit.name} current reached '
                                                 f'{self.prelimit_fraction:.0%} of instant limit')
                                self.notices.put(('prelimit', self.prelimit))
                                break
                except (OSError, RuntimeError, TypeError, IndexError, ValueError) as exc:
                    trip = 'fault', f'Actuator current monitoring failed: {exc}'
                if trip:
                    self.latched_fault = trip[1]
            if trip:
                self.notices.put(trip)
                return
            for event in events:
                if event is not None:
                    self.notices.put(event)
            self.stopped.wait(max(0, .05 - (time.monotonic() - now)))


def report_current_notice(audio, recording, kind, message):
    print(message, flush=True)
    if kind == 'fault':
        audio.fault()
        print('Motion locked out. Support the arm and any load before DISABLE.', flush=True)
    else:
        audio.warn(kind)
    recording.event(f'actuator_{kind}: {message}')
