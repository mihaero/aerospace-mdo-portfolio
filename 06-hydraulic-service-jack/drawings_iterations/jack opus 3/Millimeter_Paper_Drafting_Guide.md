# Millimetre-paper drafting guide - JACK-00 general assembly, SECTION A-A

Addis Ababa University - CTBE (SMiE) | Machine Design Project II  
Project: MDP II - Hydraulic service jack 20.5 kN, 100-480 mm  
Prepared by Miheret Zelalem and Samuel Birhanu; checked by Mr. Tollossa D.; December 3, 2026.

## How to use this guide

* Sheet: **820 x 580 mm** millimetre graph paper, landscape. Scale **1:2** (1 paper mm = 2 mm on the jack).
* Draw the frame first: **20 mm margin on all four sides**, so the inner working frame is **780 x 560 mm**.
* **Origin for every coordinate below = bottom-left corner of the inner frame** (20 mm in from the paper's left and bottom edges). X to the right, Y upwards, paper millimetres, rounded to 0.1 mm (plot to the nearest 0.5 mm square).
* Radii are paper radii (already halved) - set the compass to that value.
* Line work: thick 0.5 mm for visible outlines and section boundaries; thin 0.25 mm for hatching, dimensions and the spring; blue dashed (long-short-short) for the maximum-lift phantom; thin chain for centre lines; thin chain with thick ends for the cutting plane A-A.

## Step 0 - What gets hatched (ISO 128 section rules)

Hatching = thin parallel lines at 45° (or 135°), **2 mm apart on the paper** unless noted; adjacent cut parts get the opposite direction or a different pitch.

| Component | Item | Hatch? | Rule |
|---|---|---|---|
| Cylinder barrel wall, end cap, piston, gland | 8 | YES - 45°/135° alternating | cut hollow / structural walls |
| Reservoir wall | 7 | YES - 45°, 3 mm pitch | cut hollow wall |
| Cup base plate (saddle cup) | 2 | YES - 135° | cut structural wall |
| Saddle pad + stem | 1 | YES - 45° | structural body (adjacent to cup: opposite direction) |
| Lift-arm cross tubes 3d* | 3 | YES - 45° | cut hollow tubes |
| Rear cross plate, anchor cross tube | 13 | YES - 45° / 135° | chassis cross-members |
| Pump body, gland, base block; lever; handle walls | 9, 10 | YES | cut walls / plates |
| Pins 1, 2, 3, 4, ram base pin | 6, 5, 15, 16, 18 | NO | solid pins / shafts |
| Piston rod and rod eye | 8 | NO | solid shaft cut lengthwise |
| Pump plunger, release-valve screw* | 9 | NO | shaft / fastener |
| Return spring | 14 | NO | helical spring |

## Step 1 - Frame, tables, title block and view datums

| Item | X | Y | Instruction |
|---|---|---|---|
| Inner frame | 0.0 to 780.0 | 0.0 to 560.0 | rectangle, thick line |
| Title block | 600.0 to 780.0 | 0.0 to 46.0 | 180 x 46; rows at Y = 7, 13, 19, 25, 31, 37 (copy from the PDF) |
| Parts list (18 items) | 590.0 to 778.0 | 50.0 to 202.0 | 19 rows x 8.0 mm; columns 12 / 102 / 62 / 12 |
| Notes block | 590.0 to 778.0 | 216.8 to 239.0 | 5 lines, 3 mm text, 4.8 mm pitch |
| Section A-A: floor line | 15.0 to 565.0 | 232.0 | thick line, short 45° hatch below every 4 mm |
| Section A-A: pin 2 datum | 340.0 | 232.0 up | thin construction line |
| Plan view: symmetry axis = cutting plane A-A | 8.5 to 535.0 | 107.0 | thin chain, thick 10 mm ends, arrows 12 mm long pointing **up**, letter A at each end |

## Step 2 - Pin and wheel centres (lowest position, h = 100)

| Point | Jack (x, y) mm | Paper X | Paper Y | Radius to draw | In section |
|---|---|---|---|---|---|
| Pin 2 - lift-arm pivot | (0.000, 182.711) | 340.0 | 323.4 | R 9.0 | cut, unhatched circle |
| Pin 5 - link pivot (inner end, beyond) | (44.000, 138.711) | 362.0 | 301.4 | R 5.0 | visible circle |
| Pin 1 - ram / bell crank | (-62.967, 69.115) | 308.5 | 266.6 | R 8.2 | cut, unhatched |
| Pin 3 - lift arm / cup | (264.384, 65.000) | 472.2 | 264.5 | R 6.0 | cut, unhatched |
| Pin 4 - bracket / link | (308.384, 21.000) | 494.2 | 242.5 | R 4.5 | cut, unhatched |
| Ram base pin | (-362.967, 69.115) | 158.5 | 266.6 | R 8.2 | cut, unhatched |
| Front wheel centre (far wheel) | (330.000, 35.000) | 505.0 | 249.5 | R 17.5 | visible below / ahead of frame plate |
| Rear castor wheel centre | (-445.000, 25.000) | 117.5 | 244.5 | R 12.5 | visible |
| Spring anchor cross tube | (200.000, 30.000) | 440.0 | 247.0 | R 5.0 | cut, hatched ring (inner R 3.5) |
| Cross tube 1 (lift arm) | (79.217, 213.120) | 379.6 | 338.6 | R 7.5 | cut, hatched ring (inner R 5.5) |
| Cross tube 2 (lift arm) | (166.504, 163.310) | 423.3 | 313.7 | R 7.5 | cut, hatched ring (inner R 5.5) |
| Pump lever pivot O | (-458.000, 228.000) | 111.0 | 346.0 | R 2.0 | pin in hatched lever |

Check: pin 2 to pin 3 = 144.7 mm on paper (l1 / 2), pin 2 to pin 1 = 64.9 mm (l2 / 2), ram base pin to pin 1 = 150.0 mm horizontal (Lc / 2).

## Step 3 - Cut faces of SECTION A-A (draw outline thick, then hatch where marked)

| # | Component | Item | Hatch | Corner points on paper (X, Y) in order |
|---|---|---|---|---|
| 1 | ram end cap + base eye | 8 | 45°, pitch 2.0 | circle / arc outline (43 pts) |
| 2 | cylinder barrel wall | 8 | 135°, pitch 2.0 | (171.0, 282.3) -> (290.0, 282.3) -> (290.0, 284.8) -> (171.0, 284.8) |
| 3 | reservoir wall | 7 | 45°, pitch 3.0 | (171.0, 290.6) -> (288.0, 290.6) -> (288.0, 284.8) -> (290.0, 284.8) -> (290.0, 292.6) -> (171.0, 292.6) |
| 4 | gland | 8 | 45°, pitch 1.4 | (272.5, 275.1) -> (290.0, 275.1) -> (290.0, 282.3) -> (272.5, 282.3) |
| 5 | cylinder barrel wall | 8 | 135°, pitch 2.0 | (171.0, 250.8) -> (290.0, 250.8) -> (290.0, 248.3) -> (171.0, 248.3) |
| 6 | reservoir wall | 7 | 45°, pitch 3.0 | (171.0, 242.6) -> (288.0, 242.6) -> (288.0, 248.3) -> (290.0, 248.3) -> (290.0, 240.6) -> (171.0, 240.6) |
| 7 | gland | 8 | 45°, pitch 1.4 | (272.5, 258.1) -> (290.0, 258.1) -> (290.0, 250.8) -> (272.5, 250.8) |
| 8 | piston | 8 | 45°, pitch 1.2 | (171.0, 250.8) -> (183.5, 250.8) -> (183.5, 282.3) -> (171.0, 282.3) |
| 9 | piston rod + rod eye (unhatched) | 8 | no | (183.5, 258.1) -> (290.0, 258.1) -> (294.2, 271.2) -> (293.7, 268.9) -> (293.5, 266.6) -> (293.7, 264.2) -> (294.2, 262.0) -> (290.0, 275.1) -> (183.5, 275.1) |
| 10 | pump base block | 9 | 135°, pitch 2.0 | (117.5, 269.5) -> (142.5, 269.5) -> (142.5, 282.0) -> (117.5, 282.0) |
| 11 | release valve screw* (unhatched) | 9 | no | (110.0, 274.0) -> (126.0, 274.0) -> (126.0, 277.5) -> (110.0, 277.5) |
| 12 | pump cylinder wall | 9 | 45°, pitch 1.5 | (136.0, 282.0) -> (137.8, 282.0) -> (137.8, 332.0) -> (136.0, 332.0) |
| 13 | pump gland | 9 | 135°, pitch 1.2 | (134.0, 327.0) -> (136.0, 327.0) -> (136.0, 332.0) -> (134.0, 332.0) |
| 14 | pump cylinder wall | 9 | 45°, pitch 1.5 | (126.0, 282.0) -> (124.2, 282.0) -> (124.2, 332.0) -> (126.0, 332.0) |
| 15 | pump gland | 9 | 135°, pitch 1.2 | (128.0, 327.0) -> (126.0, 327.0) -> (126.0, 332.0) -> (128.0, 332.0) |
| 16 | pump plunger (unhatched) | 9 | no | (126.0, 312.0) -> (136.0, 312.0) -> (136.0, 318.0) -> (134.0, 318.0) -> (134.0, 346.0) -> (128.0, 346.0) -> (128.0, 318.0) -> (126.0, 318.0) |
| 17 | pump lever | 10 | 135°, pitch 1.5 | circle / arc outline (39 pts) |
| 18 | handle socket wall | 10 | 45°, pitch 1.5 | (102.6, 344.5) -> (62.5, 372.6) -> (61.6, 371.4) -> (101.8, 343.3) |
| 19 | handle tube wall | 10 | 135°, pitch 1.5 | (63.1, 373.5) -> (18.0, 405.0) -> (17.3, 404.0) -> (62.4, 372.4) |
| 20 | handle socket wall | 10 | 45°, pitch 1.5 | (109.5, 354.4) -> (69.4, 382.5) -> (70.2, 383.7) -> (110.4, 355.6) |
| 21 | handle tube wall | 10 | 135°, pitch 1.5 | (68.8, 381.6) -> (23.8, 413.2) -> (24.5, 414.2) -> (69.5, 382.7) |
| 22 | saddle (pad + stem) | 1 | 45°, pitch 2.0 | (454.7, 279.0) -> (462.2, 279.0) -> (462.2, 274.0) -> (482.2, 274.0) -> (482.2, 279.0) -> (489.7, 279.0) -> (489.7, 282.0) -> (454.7, 282.0) |
| 23 | cup base plate | 2 | 135°, pitch 2.0 | (454.7, 271.0) -> (489.7, 271.0) -> (489.7, 279.0) -> (482.2, 279.0) -> (482.2, 274.0) -> (462.2, 274.0) -> (462.2, 279.0) -> (454.7, 279.0) |
| 24 | lift-arm cross tube* | 3 | 45°, pitch 1.5 | circle / arc outline (37 pts) |
| 25 | lift-arm cross tube* | 3 | 45°, pitch 1.5 | circle / arc outline (37 pts) |
| 26 | rear cross plate* | 13 | 45°, pitch 2.0 | (105.0, 264.5) -> (142.5, 264.5) -> (142.5, 269.5) -> (105.0, 269.5) |
| 27 | spring anchor cross tube* | 13 | 135°, pitch 1.2 | circle / arc outline (37 pts) |
| 28 | pin 2 (unhatched) | 5 | no | circle / arc outline (37 pts) |
| 29 | pin 1 (unhatched) | 6 | no | circle / arc outline (37 pts) |
| 30 | pin 3 (unhatched) | 15 | no | circle / arc outline (37 pts) |
| 31 | pin 4 (unhatched) | 16 | no | circle / arc outline (37 pts) |
| 32 | ram base pin (unhatched) | 18 | no | circle / arc outline (37 pts) |

Circles / curved cut parts (tubes, pins, rod eye, base eye, lever) are given with their compass data below.

**ram end cap + base eye (item 8)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (165.0, 240.6) | (171.0, 240.6) | | |
| 2 | line | (171.0, 240.6) | (171.0, 292.6) | | |
| 3 | line | (171.0, 292.6) | (165.0, 292.6) | | |
| 4 | line | (165.0, 292.6) | (165.0, 279.1) | | |
| 5 | line | (165.0, 279.1) | (158.5, 279.1) | | |
| 6 | line | (158.5, 279.1) | (157.4, 279.0) | | |
| 7 | line | (157.4, 279.0) | (156.3, 278.9) | | |
| 8 | line | (156.3, 278.9) | (155.3, 278.6) | | |
| 9 | line | (155.3, 278.6) | (154.2, 278.3) | | |
| 10 | line | (154.2, 278.3) | (153.2, 277.9) | | |
| 11 | line | (153.2, 277.9) | (152.3, 277.4) | | |
| 12 | line | (152.3, 277.4) | (151.3, 276.8) | | |
| 13 | line | (151.3, 276.8) | (150.5, 276.1) | | |
| 14 | line | (150.5, 276.1) | (149.7, 275.4) | | |
| 15 | line | (149.7, 275.4) | (148.9, 274.6) | | |
| 16 | line | (148.9, 274.6) | (148.3, 273.7) | | |
| 17 | line | (148.3, 273.7) | (147.7, 272.8) | | |
| 18 | line | (147.7, 272.8) | (147.2, 271.8) | | |
| 19 | line | (147.2, 271.8) | (146.8, 270.8) | | |
| 20 | line | (146.8, 270.8) | (146.4, 269.8) | | |
| 21 | line | (146.4, 269.8) | (146.2, 268.7) | | |
| 22 | line | (146.2, 268.7) | (146.1, 267.6) | | |
| 23 | line | (146.1, 267.6) | (146.0, 266.6) | | |
| 24 | line | (146.0, 266.6) | (146.1, 265.5) | | |
| 25 | line | (146.1, 265.5) | (146.2, 264.4) | | |
| 26 | line | (146.2, 264.4) | (146.4, 263.3) | | |
| 27 | line | (146.4, 263.3) | (146.8, 262.3) | | |
| 28 | line | (146.8, 262.3) | (147.2, 261.3) | | |
| 29 | line | (147.2, 261.3) | (147.7, 260.3) | | |
| 30 | line | (147.7, 260.3) | (148.3, 259.4) | | |
| 31 | line | (148.3, 259.4) | (148.9, 258.5) | | |
| 32 | line | (148.9, 258.5) | (149.7, 257.7) | | |
| 33 | line | (149.7, 257.7) | (150.5, 257.0) | | |
| 34 | line | (150.5, 257.0) | (151.3, 256.3) | | |
| 35 | line | (151.3, 256.3) | (152.3, 255.7) | | |
| 36 | line | (152.3, 255.7) | (153.2, 255.2) | | |
| 37 | line | (153.2, 255.2) | (154.2, 254.8) | | |
| 38 | line | (154.2, 254.8) | (155.3, 254.5) | | |
| 39 | line | (155.3, 254.5) | (156.3, 254.2) | | |
| 40 | line | (156.3, 254.2) | (157.4, 254.1) | | |
| 41 | line | (157.4, 254.1) | (158.5, 254.1) | | |
| 42 | line | (158.5, 254.1) | (165.0, 254.1) | | |
| 43 | line | (165.0, 254.1) | (165.0, 240.6) | | |

**pump lever (item 10)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (111.2, 341.5) | (131.2, 342.5) | | |
| 2 | arc (anticlockwise) | (131.2, 342.5) | (131.2, 349.5) | (131.0, 346.0) | R 3.5 |
| 3 | line | (131.2, 349.5) | (111.2, 350.5) | | |
| 4 | arc (anticlockwise) | (111.2, 350.5) | (111.2, 341.5) | (111.0, 346.0) | R 4.5 |

**lift-arm cross tube* (item 3)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (387.1, 338.6) | (387.1, 338.6) | (379.6, 338.6) | R 7.5 |

**lift-arm cross tube* (item 3)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (430.8, 313.7) | (430.8, 313.7) | (423.3, 313.7) | R 7.5 |

**spring anchor cross tube* (item 13)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (445.0, 247.0) | (445.0, 247.0) | (440.0, 247.0) | R 5.0 |

**pin 2 (unhatched) (item 5)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (349.0, 323.4) | (349.0, 323.4) | (340.0, 323.4) | R 9.0 |

**pin 1 (unhatched) (item 6)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (316.8, 266.6) | (316.8, 266.6) | (308.5, 266.6) | R 8.2 |

**pin 3 (unhatched) (item 15)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (478.2, 264.5) | (478.2, 264.5) | (472.2, 264.5) | R 6.0 |

**pin 4 (unhatched) (item 16)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (498.7, 242.5) | (498.7, 242.5) | (494.2, 242.5) | R 4.5 |

**ram base pin (unhatched) (item 18)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | arc (anticlockwise) | (166.8, 266.6) | (166.8, 266.6) | (158.5, 266.6) | R 8.2 |

## Step 4 - Parts beyond the cutting plane (solid outlines, draw only the visible parts)

Draw in this order and stop each line where a nearer part already covers it: bell crank -> cup wall -> arm plate -> saddle bracket -> link bar -> frame boss -> far frame plate -> far front wheel.

**bell crank 3b**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (326.7, 330.3) | (296.6, 272.8) | | |
| 2 | arc (anticlockwise) | (296.6, 272.8) | (320.2, 259.7) | (308.5, 266.6) | R 13.5 |
| 3 | line | (320.2, 259.7) | (352.9, 315.8) | | |
| 4 | arc (anticlockwise) | (352.9, 315.8) | (326.7, 330.3) | (340.0, 323.4) | R 15.0 |

**cup wall**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (454.7, 279.0) | (489.7, 279.0) | | |
| 2 | line | (489.7, 279.0) | (489.7, 267.0) | | |
| 3 | line | (489.7, 267.0) | (480.2, 256.9) | | |
| 4 | arc (clockwise) | (480.2, 256.9) | (464.2, 256.9) | (472.2, 264.5) | R 11.0 |
| 5 | line | (464.2, 256.9) | (454.7, 267.0) | | |
| 6 | line | (454.7, 267.0) | (454.7, 279.0) | | |

**arm plate 3a**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (339.7, 308.4) | (364.9, 307.9) | | |
| 2 | line | (364.9, 307.9) | (387.8, 295.5) | | |
| 3 | line | (387.8, 295.5) | (467.2, 254.7) | | |
| 4 | arc (anticlockwise) | (467.2, 254.7) | (479.3, 272.9) | (472.2, 264.5) | R 11.0 |
| 5 | line | (479.3, 272.9) | (453.2, 294.9) | | |
| 6 | line | (453.2, 294.9) | (425.8, 331.7) | | |
| 7 | line | (425.8, 331.7) | (380.9, 359.9) | | |
| 8 | line | (380.9, 359.9) | (333.4, 336.8) | | |
| 9 | arc (anticlockwise) | (333.4, 336.8) | (339.7, 308.4) | (340.0, 323.4) | R 15.0 |

**saddle bracket**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (485.2, 279.0) | (497.2, 279.0) | | |
| 2 | line | (497.2, 279.0) | (501.6, 243.4) | | |
| 3 | arc (clockwise) | (501.6, 243.4) | (486.8, 241.3) | (494.2, 242.5) | R 7.5 |
| 4 | line | (486.8, 241.3) | (484.0, 259.0) | | |
| 5 | line | (484.0, 259.0) | (485.2, 260.5) | | |
| 6 | line | (485.2, 260.5) | (485.2, 279.0) | | |

**link bar**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (358.9, 294.5) | (491.1, 235.6) | | |
| 2 | arc (anticlockwise) | (491.1, 235.6) | (497.2, 249.4) | (494.2, 242.5) | R 7.5 |
| 3 | line | (497.2, 249.4) | (365.1, 308.2) | | |
| 4 | arc (anticlockwise) | (365.1, 308.2) | (358.9, 294.5) | (362.0, 301.4) | R 7.5 |

**frame plate 13 (far)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (105.0, 237.0) | (505.0, 237.0) | | |
| 2 | arc (anticlockwise) | (505.0, 237.0) | (505.0, 262.0) | (505.0, 249.5) | R 12.5 |
| 3 | line | (505.0, 262.0) | (445.0, 262.0) | | |
| 4 | line | (445.0, 262.0) | (370.0, 339.5) | | |
| 5 | line | (370.0, 339.5) | (317.5, 339.5) | | |
| 6 | line | (317.5, 339.5) | (275.0, 302.0) | | |
| 7 | line | (275.0, 302.0) | (105.0, 302.0) | | |
| 8 | line | (105.0, 302.0) | (105.0, 237.0) | | |

## Step 5 - Return spring and maximum-lift phantom

| Item | From | To | Note |
|---|---|---|---|
| Return spring (item 14) | pin 4 (494.2, 242.5) | anchor (440.0, 247.0) | thin zig-zag, 9 coils, 2.5 mm amplitude, NOT hatched |

| Point at maximum lift | Paper X | Paper Y |
|---|---|---|
| Pin 3 | 401.2 | 454.5 |
| Pin 4 | 423.2 | 432.5 |
| Pin 1 | 396.2 | 290.9 |
| Saddle top centre (h = 480) | 401.2 | 472.0 |

**Lift-arm plate at max (phantom)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (355.0, 322.8) | (355.9, 347.9) | | |
| 2 | line | (355.9, 347.9) | (368.7, 370.7) | | |
| 3 | line | (368.7, 370.7) | (410.8, 449.3) | | |
| 4 | arc (anticlockwise) | (410.8, 449.3) | (392.9, 461.7) | (401.2, 454.5) | R 11.0 |
| 5 | line | (392.9, 461.7) | (370.5, 436.0) | | |
| 6 | line | (370.5, 436.0) | (333.2, 409.3) | | |
| 7 | line | (333.2, 409.3) | (304.2, 364.9) | | |
| 8 | line | (304.2, 364.9) | (326.4, 317.0) | | |
| 9 | arc (anticlockwise) | (326.4, 317.0) | (355.0, 322.8) | (340.0, 323.4) | R 15.0 |

**Link bar at max (phantom)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (368.8, 298.2) | (430.0, 429.3) | | |
| 2 | arc (anticlockwise) | (430.0, 429.3) | (416.4, 435.7) | (423.2, 432.5) | R 7.5 |
| 3 | line | (416.4, 435.7) | (355.2, 304.5) | | |
| 4 | arc (anticlockwise) | (355.2, 304.5) | (368.8, 298.2) | (362.0, 301.4) | R 7.5 |

## Step 6 - Plan view (not sectioned; near side at the bottom - first-angle projection)

| Part | X left | X right | Y bottom | Y top |
|---|---|---|---|---|
| frame | 105.0 | 517.5 | 73.5 | 77.5 |
| frame | 105.0 | 517.5 | 136.5 | 140.5 |
| boss | 325.0 | 355.0 | 77.5 | 83.0 |
| boss | 325.0 | 355.0 | 131.0 | 136.5 |
| arm | 325.0 | 483.2 | 83.5 | 88.5 |
| arm | 325.0 | 483.2 | 125.5 | 130.5 |
| bell | 295.0 | 355.0 | 93.0 | 98.0 |
| bell | 295.0 | 355.0 | 116.0 | 121.0 |
| hub | 325.0 | 355.0 | 88.5 | 93.0 |
| hub | 325.0 | 355.0 | 121.0 | 125.5 |
| link | 354.5 | 501.7 | 78.0 | 83.0 |
| link | 354.5 | 501.7 | 131.0 | 136.0 |
| bracket | 484.0 | 501.7 | 83.5 | 86.5 |
| bracket | 484.0 | 501.7 | 127.5 | 130.5 |
| cup_wall | 454.7 | 489.7 | 89.0 | 92.0 |
| cup_wall | 454.7 | 489.7 | 122.0 | 125.0 |
| cup_base | 454.7 | 489.7 | 92.0 | 107.0 |
| cup_base | 454.7 | 489.7 | 107.0 | 122.0 |
| wheel | 487.5 | 522.5 | 60.5 | 73.0 |
| wheel | 487.5 | 522.5 | 141.0 | 153.5 |
| stub | 501.0 | 509.0 | 57.5 | 73.5 |
| stub | 501.0 | 509.0 | 140.5 | 156.5 |
| pin2 | 331.0 | 349.0 | 73.5 | 148.5 |
| pin2h | 327.5 | 352.5 | 69.5 | 73.5 |
| basepin | 150.3 | 166.8 | 73.5 | 148.5 |
| basepinh | 146.8 | 170.3 | 69.5 | 73.5 |
| pin1 | 300.3 | 316.8 | 93.0 | 130.5 |
| pin1h | 296.8 | 320.3 | 89.0 | 93.0 |
| pin5 | 357.0 | 367.0 | 72.5 | 92.5 |
| pin5 | 357.0 | 367.0 | 121.5 | 141.5 |
| pin5h | 354.5 | 369.5 | 70.0 | 72.5 |
| pin5h | 354.5 | 369.5 | 141.5 | 144.0 |
| pin4 | 489.7 | 498.7 | 78.0 | 136.0 |
| anchor | 435.0 | 445.0 | 73.0 | 141.0 |
| reservoir | 170.0 | 290.0 | 81.0 | 107.0 |
| reservoir | 170.0 | 290.0 | 107.0 | 133.0 |
| base_lug | 146.0 | 170.0 | 97.0 | 107.0 |
| base_lug | 146.0 | 170.0 | 107.0 | 117.0 |
| rod_eye | 290.0 | 323.5 | 99.5 | 107.0 |
| rod_eye | 290.0 | 323.5 | 107.0 | 114.5 |
| cross_plate | 105.0 | 142.5 | 77.5 | 107.0 |
| cross_plate | 105.0 | 142.5 | 107.0 | 136.5 |
| pump_base | 117.5 | 142.5 | 94.5 | 107.0 |
| pump_base | 117.5 | 142.5 | 107.0 | 119.5 |
| lever | 106.5 | 134.5 | 102.0 | 107.0 |
| lever | 106.5 | 134.5 | 107.0 | 112.0 |
| socket | 65.9 | 106.0 | 99.5 | 107.0 |
| socket | 65.9 | 106.0 | 107.0 | 114.5 |
| handle | 20.9 | 65.9 | 100.8 | 107.0 |
| handle | 20.9 | 65.9 | 107.0 | 113.2 |
| saddle pad Ø70 (circle) | centre X 472.2 | | centre Y 107.0 | R 17.5 |
| pump Ø27 (circle) | centre X 131.0 | | centre Y 107.0 | R 6.8 |

## Step 7 - Dimensions

| Dimension | Dimension line | Text |
|---|---|---|
| h min 100 | vertical at X 540.0, Y 232.0 to 282.0 | 100 (h min) |
| h max 480 | vertical at X 560.0, Y 232.0 to 472.0 | 480 (h max) |
| C1 142.076 | horizontal at Y 494.5, X 401.2 to 472.2 | 142.076 (C1) |
| Ram closed Lc 300 | horizontal at Y 216.0, X 158.5 to 308.5 | 300 |
| Overall length 835 | horizontal at Y 198.0, X 105.0 to 522.5 | 835 |
| beta 24° | arc R 55.0 about pin 2, from -24° to 0° | 24° |
| gamma 65° | arc R 115.0 about pin 2, from 0° to 65° | 65° |
| Plan widths | 186 (wheels), 134 (frame outer), 118 (frame inner) | see PDF |

## Step 8 - Balloons (circle R 5, number 4 mm high) - all 18 parts-list items

| Item | View | Leader start (dot) X, Y | Balloon centre X, Y |
|---|---|---|---|
| 1 | section A-A | (483.2, 281.0) | (485.0, 312.0) |
| 2 | section A-A | (485.7, 274.5) | (505.0, 312.0) |
| 3 | section A-A | (423.3, 320.2) | (415.0, 382.0) |
| 4 | section A-A | (415.0, 276.5) | (395.0, 252.0) |
| 5 | section A-A | (335.8, 327.6) | (285.0, 377.0) |
| 6 | section A-A | (313.7, 263.6) | (345.0, 246.0) |
| 7 | section A-A | (230.0, 291.6) | (215.0, 332.0) |
| 8 | section A-A | (275.0, 283.6) | (292.5, 308.0) |
| 9 | section A-A | (137.0, 307.0) | (152.5, 357.0) |
| 10 | section A-A | (34.1, 393.1) | (67.5, 357.0) |
| 11 | section A-A | (515.3, 261.8) | (525.0, 312.0) |
| 12 | section A-A | (112.5, 241.0) | (80.0, 252.0) |
| 13 | section A-A | (110.0, 267.0) | (80.0, 292.0) |
| 14 | section A-A | (469.9, 247.0) | (455.0, 214.5) |
| 15 | section A-A | (472.2, 268.5) | (435.0, 357.0) |
| 16 | plan | (494.2, 92.0) | (490.0, 44.5) |
| 17 | plan | (362.0, 71.5) | (350.0, 44.5) |
| 18 | section A-A | (155.5, 261.4) | (142.5, 239.5) |

## Step 9 - Lettering

* `SECTION A-A` 7 mm high starting at (40.0, 509.5); plan-view title 5 mm high at (40.0, 32.0); notes 3 mm high from (590.0, 236.0) downwards, 4.8 mm line pitch.
* Finish the notes, parts list and title block exactly as on `Assembly_JACK-00_SectionAA_820x580_1to2.pdf`.
