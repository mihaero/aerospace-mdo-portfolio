# 04 · KESTREL-A1: Agile Hand-Launched UAV

Conceptual design of a small, electric, hand-launched UAV built for **agility**: inspection or tactical flying where quick roll and pitch response matters more than endurance. The script turns mission requirements into a parametric OpenVSP model and records the reasoning behind each configuration choice.

<p align="center">
  <img src="KESTREL_A1_3view.png" width="640" alt="KESTREL-A1 three-view">
</p>

## Requirements → configuration

| Requirement | Value |
|---|---|
| Payload + avionics | 0.7 kg + 0.3 kg |
| Stall / cruise speed | 12 m/s / 20 m/s |
| Limit load factor | 6 g |
| Static thrust-to-weight | 1.2 |
| Roll helix target (pb/2V) | 0.12 |
| Static margin target | 7 % MAC (relaxed for agility, still stable) |

The main design decisions, each explained in the header of [`kestrel_uav.py`](kestrel_uav.py):
- **Conventional tail, mid wing, tractor motor:** gives the widest pitch-control authority with well-understood stability behaviour.
- **Aspect ratio 6, taper 0.5:** low roll inertia and roll damping, while keeping good span efficiency.
- **Small, solved dihedral:** near-neutral roll stability (Cl_β ≈ −0.04/rad), so the aircraft rolls crisply.
- **2° washout and NACA 24xx camber:** the root stalls first, which protects against tip stall in hard turns.
- **Large control surfaces:** ailerons sized by strip theory to meet the roll-helix target, and a 40 %-chord elevator and rudder.

Resulting wing span: about 1.28 m. Full design data is in [`KESTREL_A1_design.json`](KESTREL_A1_design.json), and the model is in `KESTREL_A1.vsp3`.

## Also in this folder
- `make_wing.py`, `my_first_wing.vsp3`: my first OpenVSP wing.
- `first_openvsp_experiments/`: my earliest OpenVSP API tests.
- `aero_practice_scripts/`: small aerodynamics exercises (lift curve, NACA wing, wing area).

## Running it
```
python kestrel_uav.py
```
Needs the OpenVSP 3.56 Python API.

## How I worked

I wanted to understand how design requirements turn into an aircraft configuration. I defined the mission (a hand-launched, highly agile inspection UAV) and used AI to write a parametric OpenVSP model whose header explains each configuration choice. Working through those trade-offs taught me why each design decision matters for handling and stability. The early scripts in `first_openvsp_experiments/` and `aero_practice_scripts/` are my own first steps.

*[add: one trade-off you can explain in your own words]*
