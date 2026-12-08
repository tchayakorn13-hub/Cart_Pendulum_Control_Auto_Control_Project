# Self-Balancing Cart-Pendulum

A motor-driven cart swings a pendulum up from hanging and balances it upright. The controllers were designed in MATLAB/Simulink, then run on real hardware and on two simulations.

Course project: 2103304 Automatic Control I, Semester 1/2026, Group 15.

## See it working

| Real hardware | Simscape simulation, same controller |
|:---:|:---:|
| <img src="videos/preview/hardware_swingup.gif" width="240" alt="Real cart swinging the pendulum up and balancing it upright"> | <img src="videos/preview/simscape_swingup.gif" width="420" alt="Simscape model swinging the pendulum up and balancing it upright"> |
| [Full video (29 s)](videos/upright_hw_group_15.mp4) | [Swing-up (12 s)](videos/uprightU4_sim_mech_group_15.mp4) · [Balance hold (27 s)](videos/uprightU1_sim_mech_group_15.mp4) |

## Results on the real hardware

| Test | Result |
|---|---|
| Swing up from hanging and catch upright | Caught after 2.25 s, then balanced until the recording ended (24 s) |
| Balance from near upright | 30 s without falling, pole angle 0.47° RMS |
| Tap the pole by hand | Stayed balanced for the whole 17 s run |
| Move the cart 50 mm | Reaches the target in 0.22 s with no overshoot |
| Follow a fast back-and-forth path | Feedforward cut tracking error from 27.5 mm to 6.7 mm (−76%) |
| Move with the pendulum hanging, like a crane | Input shaping cut the leftover swing from 17.8° to 1.4° (−92%) |

Every controller ran unchanged on three plants: the hardware, an equation-based Simulink model and a Simscape Multibody model.

![Swing-up and balance: hardware compared with both simulations](report/figures/M3_swingup_hw_vs_sim.png)

## How it was built

**Milestone 1: System identification.** We modeled the cart (motor response, friction dead zone, 5 ms delay) and the pendulum (natural frequency, damping, effective length) from lab experiments. Then we checked the model by playing the same input on the hardware and on both simulations.

**Milestone 2: Cart position control.** A PD controller moves the cart. A feedforward term predicts the motor command the path needs. A zero-vibration (ZV) input shaper splits each move into two halves, half a swing period apart, so the swings they cause cancel.

**Milestone 3: Upright control.** We linearized the model about the upright position and designed full-state feedback by pole placement. It uses cart position, cart speed, pole angle and pole speed together. The poles were chosen so that catching the pole at 10° never asks for more than the motor's 8 m/s² acceleration limit. An energy-pumping swing-up brings the pole up from hanging, and the balancing controller catches it.

Why all four signals: a controller that looks only at the pole angle keeps the pole up for a moment, but the cart drifts into the end stop within 1.6 s.

<details>
<summary>More plots</summary>

**M1: model compared with the hardware, same input**
![M1 validation](report/figures/M1_sim2real.png)

**M2 T1: 50 mm step**
![M2 step](report/figures/M2_T1_step.png)

**M2 T2: feedforward off compared with on**
![M2 feedforward](report/figures/M2_T2_feedforward.png)

**M2 T3: crane move without and with input shaping**
![M2 input shaping](report/figures/M2_T3_input_shaping.png)

</details>

## Repository layout

```
Cart_Pendulum_Control/
  M1_System_Identification/   model, identification scripts and test data
  M2_Inner_Loop/              cart PD, feedforward, input shaping and T1–T3 data
  M3_Upright_Control/         final model: balance, swing-up and U-test data
report/
  M1_System_Identification_Report.pdf
  M2_Inner_Loop_Report.pdf
  figures/                    plots used in this README
videos/
  upright_hw_group_15.mp4         real hardware: swing-up and balance
  uprightU4_sim_mech_group_15.mp4 Simscape: swing-up
  uprightU1_sim_mech_group_15.mp4 Simscape: balance hold
  preview/                        GIFs used in this README
```

## Run it

Needs MATLAB with Simulink, Simscape Multibody and the System Identification Toolbox.

1. Open `Cart_Pendulum_Control/M3_Upright_Control/cart_pendulum_control.slx`. Its InitFcn runs `control_design.m`, which holds every identified parameter and gain.
2. Choose the plant (1 hardware, 2 equation model, 3 Simscape) and press Run.
3. Recreate the comparisons from the saved runs, from inside that folder:

```matlab
compare_upright('swingup')   % swing-up and balance: hardware and both simulations
compare_upright('pp_hold')   % balance hold
compare_upright('pd_hold')   % angle-only controller: the cart drifts into the end stop
```

In `M2_Inner_Loop`, `compare_servo('swing')` and `compare_servo('crane')` do the same for the cart tests.
