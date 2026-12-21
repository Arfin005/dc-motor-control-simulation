"""DC motor speed control with a saturated digital PI regulator."""
from dataclasses import dataclass
import argparse
import csv
import sys
@dataclass(frozen=True)
class Motor:
    resistance: float = 0.5
    inductance: float = 0.01
    inertia: float = 0.02
    damping: float = 0.02
    torque_constant: float = 0.1
    back_emf: float = 0.1
def derivative(state, voltage, load, p):
    current, speed = state
    return ((voltage - p.resistance * current - p.back_emf * speed) / p.inductance,
            (p.torque_constant * current - p.damping * speed - load) / p.inertia)
def rk4(state, voltage, load, dt, p):
    """Integrate the held input over one sample."""
    def add(x, dx, scale):
        return tuple(a + scale*b for a, b in zip(x, dx))
    k1 = derivative(state, voltage, load, p)
    k2 = derivative(add(state, k1, dt/2), voltage, load, p)
    k3 = derivative(add(state, k2, dt/2), voltage, load, p)
    k4 = derivative(add(state, k3, dt), voltage, load, p)
    return tuple(x + dt*(a+2*b+2*c+d)/6 for x,a,b,c,d in zip(state,k1,k2,k3,k4))
def simulate(duration=3.0, dt=0.001, reference=20.0, load=0.5,
             disturbance=1.0, kp=0.8, ki=4.0, limit=24.0, motor=Motor()):
    """Yield time, current, speed, applied voltage and load torque."""
    if duration <= 0 or dt <= 0 or limit <= 0:
        raise ValueError("duration, dt and voltage limit must be positive")
    current = speed = integral = 0.0
    for n in range(int(duration/dt) + 1):
        t = n * dt
        error = reference - speed
        trial = integral + ki * error * dt
        raw = kp * error + trial
        if abs(raw) <= limit or (raw > limit and error < 0) or (raw < -limit and error > 0):
            integral = trial
        voltage = max(-limit, min(limit, kp*error + integral))
        torque = load if t >= disturbance else 0.0
        yield (t, current, speed, voltage, torque)
        current, speed = rk4((current, speed), voltage, torque, dt, motor)
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--dt", type=float, default=0.001)
    parser.add_argument("--reference", type=float, default=20.0)
    parser.add_argument("--load", type=float, default=0.5)
    parser.add_argument("--disturbance", type=float, default=1.0)
    args = parser.parse_args()
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("time_s", "current_A", "speed_rad_s", "voltage_V", "load_Nm"))
    writer.writerows(simulate(args.duration, args.dt, args.reference, args.load, args.disturbance))
