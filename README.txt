# Unactuated Kneed Walker

This repository contains the final technical project for the **Field and Service Robotics**
course: a complete **MATLAB implementation of an unactuated kneed walker**, modelled as
a hybrid dynamic system with knee locking/unlocking, heelstrike and kneestrike events.

The goal is to study **passive dynamic walking** on a slope, analyse the **limit cycle
stability** via Poincaré maps, explore the **basin of attraction** and investigate the
effect of key parameters such as **hip mass**, **mass ratio** and **slope angle**.

---

## 1. Project overview

The kneed walker is a passive biped model with:
- two legs (thigh + shank),
- a point mass at the hip,
- a passive knee joint on the swing leg,
- walking on a planar slope with no actuation.

The dynamics alternate between:
1. **Unlocked knee (3 DOFs)** – swing leg is a two-link pendulum;
2. **Locked knee (2 DOFs)** – after kneestrike, the swing leg behaves as a single link;
3. **Impact events** – **kneestrike** and **heelstrike** are modelled as instantaneous
   velocity resets, switching between the two continuous models.

The implementation includes:
- numerical simulation of multiple steps,
- trajectory visualisation and video animation,
- Poincaré return map and eigenvalue analysis,
- basin-of-attraction computation for perturbed initial conditions,
- parameter sweeps on hip mass, mass ratio and slope.

---

## 2. Repository structure

```text
unactuated-kneed-walker/
├─ FINAL_PROJECT.pdf                  # Full technical report
├─ README.txt                         # Original short README (authors' split)
├─ MAIN.m                             # Main simulation script (multi-step gait + animation)
├─ Heeljump.m                         # Heel-strike impact map
├─ Kneejump.m                         # Knee-strike impact map
├─ state_3Dof.m                       # 3-DOF (unlocked knee) dynamics
├─ state_2Dof.m                       # 2-DOF (locked knee) dynamics
├─ event_kneestrike.m                 # Event function for kneestrike
├─ event_heelstrike.m                 # Event function for heelstrike
├─ position1.m, position2.m           # Position kinematics
├─ velocity.m                         # Hip velocity computation
├─ plot_trajectory.m, plot_velocity.m # Plot utilities
├─ animateWalker.m                    # Walker animation & optional video export
├─ basins_of_attraction.m             # Basin of attraction computation
├─ analyze_poincare_map.m             # Poincaré map & eigenvalue analysis
├─ analyze_mH_variation.m             # Hip-mass sweep
├─ analyze_mass_ratio_variation.m     # Mass-ratio sweep
├─ map.mat, map_q1_q3.mat, ...        # Example data for analysis
└─ kneed walker IODICE  GUGLIELMO.pptx# Presentation slides
