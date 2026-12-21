# Sampled DC motor speed control
A numerical study of a permanent-magnet DC motor driven by a saturated digital PI speed controller. The model includes a step load disturbance and conditional anti-windup.
## Model
The states are armature current i and angular speed w. The equations are L di/dt = V - R i - Ke w and J dw/dt = Kt i - b w - load. Voltage and load are held over each sample and the plant is integrated with RK4.
Defaults: R=0.5 ohm, L=0.01 H, J=0.02 kg m^2, b=0.02 N m s/rad, Kt=Ke=0.1 in SI units. PI gains are Kp=0.8 and Ki=4.0; the voltage limit is +/-24 V.
## Run
Requires Python 3 and only its standard library. From this folder:
```powershell
python motor.py --duration 3 --dt 0.001 --reference 20 --load 0.5 --disturbance 1 > trace.csv
python -m unittest -v
```
The CLI emits CSV: time in seconds, current in amperes, speed in rad/s, voltage in volts, and load torque in N m. The load starts at zero and steps to the requested value at the disturbance time.
## Verification and scope
Tests check an analytical equilibrium, zero state, closed-loop tracking and voltage limits, and invalid time steps. This is an idealized educational simulation, not a hardware controller; it omits measurement noise, inductance saturation, thermal effects and converter switching.
