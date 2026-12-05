# Friction & Wheel Slip Simulation Reference

This document summarizes the friction, traction, and wheel slip physics configured in the `drive_simulation` Gazebo Sim environment for the 4WIS swerve rover.

---

## 1. Rover Simulation Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Gravity ($g$)** | `9.81 m/s²` | Explicitly set via `<gravity>0 0 -9.81</gravity>` in world SDFs |
| **Total Mass ($m$)** | `75.0 kg` | `51 kg` chassis + `4 × 2 kg` steering + `4 × 4 kg` wheels |
| **Static Normal Force per Wheel ($F_n$)** | `183.9375 N` | $F_n = \frac{m g}{4} = \frac{75 \times 9.81}{4}$ |
| **True Wheel Radius ($r$)** | `0.30 m` (`300 mm`) | Matched in both URDF and `swerve_controller.yaml` |
| **Coefficient of Friction ($\mu$)** | `0.6` | Applied to both wheels (`mu1`, `mu2`) and terrain (`mu`, `mu2`) |
| **Max Slope Steepness ($\theta_{\max}$)** | `30°` | Tested using the existing `30°` ramp in `ramps.sdf` |
| **Wheel Slip Ratio ($s$)** | `0.5` | Calibrated to reach `0.50` slip at peak traction ($\mu = 0.6$) |

### Slope vs. Friction Physics Check
The theoretical maximum climbable slope for a 4WD rover with Coulomb friction $\mu = 0.6$ is:

$$\theta_{\max,\text{theory}} = \arctan(\mu) = \arctan(0.6) \approx 30.96^\circ$$

At $\theta = 30^\circ$:
- Required traction ratio: $\tan(30^\circ) \approx 0.5774 < 0.6$
- Downslope gravity force: $F_\parallel = m g \sin(30^\circ) = 367.88\text{ N}$
- Normal force: $F_\perp = m g \cos(30^\circ) = 637.18\text{ N}$
- Maximum available traction: $F_{\text{traction,max}} = \mu F_\perp = 382.31\text{ N}$

This places the `30°` max slope right near the rover's traction limit.

---

## 2. Surface Friction in Gazebo Sim (`gz-sim` / DART)

- **`<mu>` / `<mu2>` (SDF) and `<mu1>` / `<mu2>` (URDF `<gazebo>`):** Define the Coulomb friction coefficients along the primary and secondary contact tangent directions.
- **Friction combination in DART:** Gazebo Sim's default DART physics backend combines contacting surface coefficients using $\mu_{\text{eff}} = \min(\mu_{\text{wheel}}, \mu_{\text{surface}})$. Setting `0.6` explicitly on **both** the robot wheels and the world surfaces (`flat.sdf` ground plane, `ramps.sdf` ground plane and ramps) guarantees $\mu_{\text{eff}} = 0.6$.
- **`<fdir1>` alignment:** The `gz-sim-wheel-slip-system` plugin expects `<fdir1>` to be aligned with the wheel's spin axis. In `swervebot.urdf`, each wheel's collision cylinder is rotated by `rpy="${pi/2} 0 0"`, so its local cylinder Z-axis (`0 0 1`) aligns with the wheel joint axis (`0 1 0` in the wheel link frame), giving `<fdir1>0 0 1</fdir1>`.

---

## 3. How Wheel Slip Works in Gazebo Sim

### Wheel Slip Ratio Definition
Wheel slip ratio $s$ measures how much faster the wheel tread spins compared to actual forward ground speed:

$$s = 1 - \frac{v_{\text{ground}}}{\omega r}$$

- **$s = 0.0$:** Pure rolling / no slip (wheel spins at `1.0 m/s` → rover moves at `1.0 m/s`)
- **$s = 0.5$:** 50% slip (wheel spins at `1.0 m/s` → rover moves at `0.5 m/s`)
- **$s = 1.0$:** Full slip / spinning in place

### Gazebo `WheelSlip` Plugin (`gz-sim-wheel-slip-system`)
Gazebo does not take a constant slip ratio directly because physically a wheel slips *more* under high tractive load (accelerating or climbing a slope) and barely slips while coasting on flat ground. Instead, `gz::sim::systems::WheelSlip` uses a unitless **slip compliance** ($\varepsilon$):

$$s = \varepsilon \cdot \frac{F_t}{F_n}, \qquad \text{bounded by } \frac{F_t}{F_n} \le \mu$$

At every simulation step, the plugin converts $\varepsilon$ into the physics engine's force-dependent slip parameter ($\text{m/(s}\cdot\text{N)}$):

$$\text{slip}_{\text{internal}} = \frac{\varepsilon \cdot (\omega r)}{F_n}$$

Because $\text{slip}_{\text{internal}}$ scales with wheel rim speed $\omega r$, the resulting slip ratio $s$ remains **speed-independent**.

To hit a slip ratio of $s = 0.5$ at peak traction ($F_t / F_n = \mu = 0.6$):

$$\varepsilon = \frac{s}{\mu} = \frac{0.5}{0.6} \approx 0.8333$$

---

## 4. Comparison of Available Wheel Slip Modeling Options

For the `75 kg` rover ($g = 9.81\text{ m/s}^2$, $F_n \approx 183.94\text{ N/wheel}$, $\mu = 0.6$, max slope $30^\circ$):

| Option | Mechanism & Values | Slip Ratio (Flat / 15° / 30°) | Advantages | Disadvantages |
| :--- | :--- | :--- | :--- | :--- |
| **A. Calibrated Isotropic `WheelSlip`** *(Selected)* | `gz-sim-wheel-slip-system`<br>`longitudinal = 0.8333`<br>`lateral = 0.8333` | ~0% / ~22% / **~48–50%** | • Accurately hits **0.50 slip** at peak traction ($\mu = 0.6$, ~30° slope)<br>• Speed-independent slip ratio<br>• Realistic loose-terrain/regolith behavior (forward spin & sideways drift on turns/side-slopes) | • Sideways drift during tight turns or cross-slopes makes manual driving harder<br>• Higher slip on 30° makes climbing noticeably slower (~half of commanded wheel speed) |
| **B. Calibrated Longitudinal-Only `WheelSlip`** | `gz-sim-wheel-slip-system`<br>`longitudinal = 0.8333`<br>`lateral = 0.0` | ~0% / ~22% / **~48–50%** (forward/back only) | • Hits **0.50 longitudinal slip** at 30° / $\mu = 0.6$<br>• Crisp steering and turning (no lateral drift)<br>• Easier to isolate swerve steering kinematics vs. drive traction | • Less realistic on loose soil (ignores gradual sideways drift)<br>• Lateral sliding only occurs abruptly once lateral force exceeds $\mu F_n$ |
| **C. Direct Compliance `0.5` (`WheelSlip`)** | `gz-sim-wheel-slip-system`<br>`longitudinal = 0.5`<br>`lateral = 0.5` *(or `0.0`)* | ~0% / ~13% / **~29–30%** | • Moderate, predictable slip behavior<br>• Easier to climb 30° ramps without feeling overly sluggish<br>• Still speed-independent via `WheelSlip` | • Never reaches a **0.50 slip ratio** before hitting $\mu = 0.6$ (caps at $0.5 \times 0.6 = 0.30$) |
| **D. Static SDF `<slip1>` / `<slip2>` (No Plugin)** | URDF `<gazebo>` tags:<br>`slip1` / `slip2` in $\text{m/(s}\cdot\text{N)}$<br>*(e.g. `~0.0045` for 1 m/s)* | Speed-dependent (only accurate at one wheel speed) | • No extra Gazebo plugin required | • **Not speed-independent**: $v_{\text{slip}} = \text{slip} \cdot F_t$ is fixed regardless of throttle — at low speed on a ramp the rover can slide backward even while commanded forward<br>• Harder to tune and maintain |
| **E. Coulomb Friction Only (No Slip Model)** | `mu = 0.6`, `mu2 = 0.6`<br>*(no `WheelSlip` plugin, compliance = `0`)* | 0% until $\tan\theta > 0.6$ (~31°), then sudden slide | • Simplest physics, fastest solver, zero drift on $\le 30^\circ$ slopes<br>• Still enforces the exact $\mu = 0.6$ (~31° max climbable slope) limit | • **Does not model the 0.5 wheel slip ratio at all** — binary "full grip or total slide" behavior (acts like dry concrete instead of loose soil) |

> **Future terrain-varying slip:** Gazebo also supports `gz-sim-lookup-wheel-slip-system`, which can be layered on top of `WheelSlip` to vary slip compliance spatially across heightmaps/terrain patches (e.g., rock vs. sand).

---

## 5. Implemented Configuration (Option A)

| File | Applied Changes |
| :--- | :--- |
| `simulation/worlds/flat.sdf` | `<gravity>0 0 -9.81</gravity>`, ground plane `<mu>0.6</mu><mu2>0.6</mu2>` |
| `simulation/worlds/ramps.sdf` | `<gravity>0 0 -9.81</gravity>`, ground plane & all ramps `<mu>0.6</mu><mu2>0.6</mu2>` (all existing ramps preserved) |
| `simulation/urdf/swervebot.urdf` | `wheel_radius = 0.30`, `total_mass = 75.0 kg` with analytical inertias, wheel `mu1 = mu2 = 0.6` & `fdir1 = 0 0 1`, `gz-sim-wheel-slip-system` with `slip_compliance_lateral = slip_compliance_longitudinal = 0.5 / 0.6 ≈ 0.8333` and `wheel_normal_force = 183.9375 N` |
| `simulation/config/swerve_controller.yaml` | `wheel_radius: 0.30` |
| `simulation/launch/sim.launch.py` | Spawn height `z="0.6"` to clear the `300 mm` wheels (`0.575 m` from `base_link` center to wheel bottom) |
