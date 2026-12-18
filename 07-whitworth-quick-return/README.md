# 07 · Whitworth Quick-Return Mechanism: Kinematic Model & Interactive Simulator

Mechanisms of Machinery course project at AAiT. The Whitworth quick-return mechanism turns uniform rotation into a reciprocating stroke whose cutting stroke is slower than its return stroke. That's why shaping and slotting machines use it.

## What's here

| Item | Description |
|---|---|
| [`code/Mechanism project 2.py`](code/Mechanism%20project%202.py) | **Interactive simulator (v5).** Sliders for the link lengths and crank speed. Live animation of the mechanism with displacement, velocity and acceleration plots. Quick-return ratio. A noise and error-statistics panel comparing theory against numerical results. Play, pause, reset and save buttons. |
| `code/Slider-crank mechanism animation.ipynb` | Slider-crank animation, my first kinematics simulation |
| `code/Slider displacement, velocity and acceleration.ipynb` | Slider-crank displacement, velocity and acceleration analysis |
| [`mechanism report (2).pdf`](mechanism%20report%20(2).pdf) | Group report: theory, mathematical model, simulation method, results, error analysis, discussion |
| `Advanced Whitworth QRM Analysis.pdf` / `.pptx`, `Whitworth quick return mechanism final.pptx` | Presentation slides |

## Running the simulator
```
pip install numpy matplotlib
python "code/Mechanism project 2.py"
```

## How I worked

This was a three-person team project. *[add: your role]*. I first wrote small notebooks to animate a slider-crank and plot its kinematics. I then developed the interactive Whitworth simulator with AI help on the code, iterating to version 5, and used it to support our analysis and presentation.
