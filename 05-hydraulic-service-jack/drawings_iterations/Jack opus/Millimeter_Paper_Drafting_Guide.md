# Millimetre-paper drafting guide - JACK-00 general assembly

Machine Design Project II - MDP II - Hydraulic service jack 20.5 kN, 100-480 mm  
Addis Ababa University - CTBE (SMiE) | Machine Design Project II  
Prepared by Miheret Zelalem and Samuel Birhanu; checked by Mr. Tollossa D.; December 3, 2026.

## How to use this guide

* Sheet: 800 x 600 mm graph paper, landscape. Scale **1:2** (every paper mm = 2 mm on the jack).
* Draw the frame first: 20 mm margin on the left, 10 mm on the top, right and bottom. The inner border is then 770 x 580 mm.
* **Origin for every coordinate below = bottom-left corner of the inner border.** X is measured to the right, Y upwards, both in paper millimetres, rounded to 0.1 mm (plot to the nearest 0.5 mm square).
* Radii are paper radii (already halved) - set the compass to that value.
* Line types: thick (0.5 mm) for visible outlines, thin for dimensions, dashed blue for the maximum-lift phantom, chain (long-short) red/thin for centre lines, grey chain for the frame plate.

## Step 1 - Frame, title block and view datums

| Item | X | Y | Instruction |
|---|---|---|---|
| Inner border | 0.0 to 770.0 | 0.0 to 580.0 | rectangle, thick line |
| Title block | 590.0 to 770.0 | 0.0 to 46.0 | 180 x 46 block, rows at Y = 7, 13, 19, 25, 31, 37 (see printed PDF) |
| Parts list (18 items) | 580.0 to 768.0 | 55.5 to 198.0 | 19 rows x 7.5 mm; columns 12 / 102 / 62 / 12 |
| Design data table | 580.0 to 768.0 | 478.0 to 569.0 | 13 rows x 7.0 mm; columns 84 / 104 |
| Side view: floor line | 10.0 to 560.0 | 290.0 | thick line, short 45° hatch below every 4 mm |
| Side view: pin 2 vertical datum | 335.0 | 290.0 up | thin construction line; all side-view X values are relative to the sheet, not to this line |
| Plan view: jack centre line | 10.0 to 525.0 | 140.0 | chain line |

## Step 2 - Pivot pins and wheel centres (lowest position, h = 100)

Mark every centre with a small cross first; everything else is drawn from these points.

| Point | Jack coordinates (x, y) mm | Paper X | Paper Y | Hole radius | Head / wheel radius |
|---|---|---|---|---|---|
| Pin 2 - lift-arm pivot (fixed) | (0.000, 182.711) | 335.0 | 381.4 | R 9.0 | R 12.5 |
| Pin 5 - link pivot on frame (fixed) | (44.000, 138.711) | 357.0 | 359.4 | R 5.0 | R 7.5 |
| Pin 1 - ram / bell crank | (-62.967, 69.115) | 303.5 | 324.6 | R 8.2 | R 11.8 |
| Pin 3 - lift arm / cup | (264.384, 65.000) | 467.2 | 322.5 | R 6.0 | - |
| Pin 4 - bracket / link (hidden behind wheel) | (308.384, 21.000) | 489.2 | 300.5 | R 4.5 | - |
| Ram base pin (fixed) | (-362.967, 69.115) | 153.5 | 324.6 | R 8.2 | R 11.8 |
| Front wheel centre (Ø70) | (330.000, 35.000) | 500.0 | 307.5 | R 4.0 | R 17.5 |
| Rear castor wheel centre (Ø50) | (-445.000, 25.000) | 112.5 | 302.5 | R 2.0 | R 12.5 |
| Spring anchor rod | (200.000, 30.000) | 435.0 | 305.0 | R 2.5 | - |
| Pump lever pivot O | (-458.000, 228.000) | 106.0 | 404.0 | R 2.0 | R 4.5 |

Check: pin 3 to pin 2 must measure l1 / 2 = 144.7 mm on paper, pin 1 to pin 2 l2 / 2 = 64.9 mm, pin 1 to ram base pin Lc / 2 = 150.0 mm (horizontal).

## Step 3 - Frame side plate (grey chain line, drawn see-through)

**Frame plate outline**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (100.0, 295.0) | (500.0, 295.0) | | |
| 2 | arc (anticlockwise) | (500.0, 295.0) | (500.0, 320.0) | (500.0, 307.5) | R 12.5 |
| 3 | line | (500.0, 320.0) | (440.0, 320.0) | | |
| 4 | line | (440.0, 320.0) | (365.0, 397.5) | | |
| 5 | line | (365.0, 397.5) | (312.5, 397.5) | | |
| 6 | line | (312.5, 397.5) | (270.0, 360.0) | | |
| 7 | line | (270.0, 360.0) | (100.0, 360.0) | | |
| 8 | line | (100.0, 360.0) | (100.0, 295.0) | | |

## Step 4 - Ram, reservoir and pump (lowest position, ram horizontal)

**Reservoir Ø104 x 240 (outer tube, hides the cylinder)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (165.0, 298.6) | (285.0, 298.6) | | |
| 2 | line | (285.0, 298.6) | (285.0, 350.6) | | |
| 3 | line | (285.0, 350.6) | (165.0, 350.6) | | |
| 4 | line | (165.0, 350.6) | (165.0, 298.6) | | |

**Ram base eye (R 25 around the base pin)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (165.0, 312.1) | (165.0, 337.1) | | |
| 2 | line | (165.0, 337.1) | (153.5, 337.1) | | |
| 3 | arc (anticlockwise) | (153.5, 337.1) | (153.5, 312.1) | (153.5, 324.6) | R 12.5 |
| 4 | line | (153.5, 312.1) | (165.0, 312.1) | | |

**Piston rod Ø34 and rod eye R 30 around pin 1**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (285.0, 316.1) | (289.2, 329.2) | | |
| 2 | arc (anticlockwise) | (289.2, 329.2) | (289.2, 320.0) | (303.5, 324.6) | R 15.0 |
| 3 | line | (289.2, 320.0) | (285.0, 333.1) | | |
| 4 | line | (285.0, 333.1) | (285.0, 316.1) | | |

**Pump base block**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (112.5, 327.5) | (137.5, 327.5) | | |
| 2 | line | (137.5, 327.5) | (137.5, 340.0) | | |
| 3 | line | (137.5, 340.0) | (112.5, 340.0) | | |
| 4 | line | (112.5, 340.0) | (112.5, 327.5) | | |

**Pump cylinder Ø27**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (119.2, 340.0) | (132.8, 340.0) | | |
| 2 | line | (132.8, 340.0) | (132.8, 390.0) | | |
| 3 | line | (132.8, 390.0) | (119.2, 390.0) | | |
| 4 | line | (119.2, 390.0) | (119.2, 340.0) | | |

**Plunger Ø12**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (123.0, 390.0) | (129.0, 390.0) | | |
| 2 | line | (129.0, 390.0) | (129.0, 404.0) | | |
| 3 | line | (129.0, 404.0) | (123.0, 404.0) | | |
| 4 | line | (123.0, 404.0) | (123.0, 390.0) | | |

**Lever post**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (103.0, 340.0) | (109.0, 340.0) | | |
| 2 | line | (109.0, 340.0) | (109.0, 404.0) | | |
| 3 | line | (109.0, 404.0) | (103.0, 404.0) | | |
| 4 | line | (103.0, 404.0) | (103.0, 340.0) | | |

**Pump lever (l2 = 40)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (106.2, 399.5) | (126.2, 400.5) | | |
| 2 | arc (anticlockwise) | (126.2, 400.5) | (126.2, 407.5) | (126.0, 404.0) | R 3.5 |
| 3 | line | (126.2, 407.5) | (106.2, 408.5) | | |
| 4 | arc (anticlockwise) | (106.2, 408.5) | (106.2, 399.5) | (106.0, 404.0) | R 4.5 |

**Handle socket**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (96.8, 401.3) | (56.6, 429.4) | | |
| 2 | line | (56.6, 429.4) | (65.2, 441.7) | | |
| 3 | line | (65.2, 441.7) | (105.4, 413.6) | | |
| 4 | line | (105.4, 413.6) | (96.8, 401.3) | | |

**Handle (drawn shortened, break line at the end)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (57.4, 430.4) | (12.3, 462.0) | | |
| 2 | line | (12.3, 462.0) | (19.5, 472.2) | | |
| 3 | line | (19.5, 472.2) | (64.5, 440.7) | | |
| 4 | line | (64.5, 440.7) | (57.4, 430.4) | | |

**Rear cross plate**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (100.0, 322.5) | (137.5, 322.5) | | |
| 2 | line | (137.5, 322.5) | (137.5, 327.5) | | |
| 3 | line | (137.5, 327.5) | (100.0, 327.5) | | |
| 4 | line | (100.0, 327.5) | (100.0, 322.5) | | |

**Castor fork**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (105.0, 322.5) | (120.0, 322.5) | | |
| 2 | line | (120.0, 322.5) | (120.0, 319.0) | | |
| 3 | line | (120.0, 319.0) | (116.0, 319.0) | | |
| 4 | line | (116.0, 319.0) | (116.0, 302.5) | | |
| 5 | line | (116.0, 302.5) | (109.0, 302.5) | | |
| 6 | line | (109.0, 302.5) | (109.0, 319.0) | | |
| 7 | line | (109.0, 319.0) | (105.0, 319.0) | | |
| 8 | line | (105.0, 319.0) | (105.0, 322.5) | | |

## Step 5 - Lift arm, bell crank and parallel link (lowest position)

Draw the near-side link bar completely, then only the visible parts of the arm plate (the link bar hides the arm's lower edge), then the visible parts of the bell crank.

**Lift-arm side plate (item 3a)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (334.7, 366.4) | (359.9, 365.9) | | |
| 2 | line | (359.9, 365.9) | (382.8, 353.5) | | |
| 3 | line | (382.8, 353.5) | (462.2, 312.7) | | |
| 4 | arc (anticlockwise) | (462.2, 312.7) | (474.3, 330.9) | (467.2, 322.5) | R 11.0 |
| 5 | line | (474.3, 330.9) | (448.2, 352.9) | | |
| 6 | line | (448.2, 352.9) | (420.8, 389.7) | | |
| 7 | line | (420.8, 389.7) | (375.9, 417.9) | | |
| 8 | line | (375.9, 417.9) | (328.4, 394.8) | | |
| 9 | arc (anticlockwise) | (328.4, 394.8) | (334.7, 366.4) | (335.0, 381.4) | R 15.0 |

**Bell-crank plate (item 3b)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (321.7, 388.3) | (291.6, 330.8) | | |
| 2 | arc (anticlockwise) | (291.6, 330.8) | (315.2, 317.7) | (303.5, 324.6) | R 13.5 |
| 3 | line | (315.2, 317.7) | (347.9, 373.8) | | |
| 4 | arc (anticlockwise) | (347.9, 373.8) | (321.7, 388.3) | (335.0, 381.4) | R 15.0 |

**Parallel link bar (item 4)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (353.9, 352.5) | (486.1, 293.6) | | |
| 2 | arc (anticlockwise) | (486.1, 293.6) | (492.2, 307.4) | (489.2, 300.5) | R 7.5 |
| 3 | line | (492.2, 307.4) | (360.1, 366.2) | | |
| 4 | arc (anticlockwise) | (360.1, 366.2) | (353.9, 352.5) | (357.0, 359.4) | R 7.5 |

## Step 6 - Cup, saddle bracket and saddle (lowest position)

**Saddle-bracket outer plate (item 2)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (480.2, 337.0) | (492.2, 337.0) | | |
| 2 | line | (492.2, 337.0) | (496.6, 301.4) | | |
| 3 | arc (clockwise) | (496.6, 301.4) | (481.8, 299.3) | (489.2, 300.5) | R 7.5 |
| 4 | line | (481.8, 299.3) | (479.0, 317.0) | | |
| 5 | line | (479.0, 317.0) | (480.2, 318.5) | | |
| 6 | line | (480.2, 318.5) | (480.2, 337.0) | | |

**Cup side wall (item 2)**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (449.7, 337.0) | (484.7, 337.0) | | |
| 2 | line | (484.7, 337.0) | (484.7, 325.0) | | |
| 3 | line | (484.7, 325.0) | (475.2, 314.9) | | |
| 4 | arc (clockwise) | (475.2, 314.9) | (459.2, 314.9) | (467.2, 322.5) | R 11.0 |
| 5 | line | (459.2, 314.9) | (449.7, 325.0) | | |
| 6 | line | (449.7, 325.0) | (449.7, 337.0) | | |

**Saddle pad (item 1), top = h min = 100**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (449.7, 337.0) | (484.7, 337.0) | | |
| 2 | line | (484.7, 337.0) | (484.7, 340.0) | | |
| 3 | line | (484.7, 340.0) | (449.7, 340.0) | | |
| 4 | line | (449.7, 340.0) | (449.7, 337.0) | | |

| Item | From | To | Note |
|---|---|---|---|
| Return spring (item 14) | pin 4 (489.2, 300.5) | anchor (435.0, 305.0) | zig-zag, 9 coils, amplitude 2.5 mm |

## Step 7 - Maximum-lift position h = 480 (blue dashed phantom)

| Point | Paper X | Paper Y |
|---|---|---|
| Pin 3 at max | 396.2 | 512.5 |
| Pin 4 at max | 418.2 | 490.5 |
| Pin 1 at max | 391.2 | 348.9 |
| Saddle top centre at max (h = 480) | 396.2 | 530.0 |

**Lift-arm plate at max**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (350.0, 380.8) | (350.9, 405.9) | | |
| 2 | line | (350.9, 405.9) | (363.7, 428.7) | | |
| 3 | line | (363.7, 428.7) | (405.8, 507.3) | | |
| 4 | arc (anticlockwise) | (405.8, 507.3) | (387.9, 519.7) | (396.2, 512.5) | R 11.0 |
| 5 | line | (387.9, 519.7) | (365.5, 494.0) | | |
| 6 | line | (365.5, 494.0) | (328.2, 467.3) | | |
| 7 | line | (328.2, 467.3) | (299.2, 422.9) | | |
| 8 | line | (299.2, 422.9) | (321.4, 375.0) | | |
| 9 | arc (anticlockwise) | (321.4, 375.0) | (350.0, 380.8) | (335.0, 381.4) | R 15.0 |

**Link bar at max**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (363.8, 356.2) | (425.0, 487.3) | | |
| 2 | arc (anticlockwise) | (425.0, 487.3) | (411.4, 493.7) | (418.2, 490.5) | R 7.5 |
| 3 | line | (411.4, 493.7) | (350.2, 362.5) | | |
| 4 | arc (anticlockwise) | (350.2, 362.5) | (363.8, 356.2) | (357.0, 359.4) | R 7.5 |

**Cup wall at max**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (378.7, 527.0) | (413.7, 527.0) | | |
| 2 | line | (413.7, 527.0) | (413.7, 515.0) | | |
| 3 | line | (413.7, 515.0) | (404.1, 504.9) | | |
| 4 | arc (clockwise) | (404.1, 504.9) | (388.2, 504.9) | (396.2, 512.5) | R 11.0 |
| 5 | line | (388.2, 504.9) | (378.7, 515.0) | | |
| 6 | line | (378.7, 515.0) | (378.7, 527.0) | | |

**Saddle pad at max**

| # | Segment | From (X, Y) | To (X, Y) | Compass centre (X, Y) | Radius on paper |
|---|---|---|---|---|---|
| 1 | line | (378.7, 527.0) | (413.7, 527.0) | | |
| 2 | line | (413.7, 527.0) | (413.7, 530.0) | | |
| 3 | line | (413.7, 530.0) | (378.7, 530.0) | | |
| 4 | line | (378.7, 530.0) | (378.7, 527.0) | | |

## Step 8 - Plan view (lowest position, near side at the bottom - first-angle projection)

All plan items are rectangles except the saddle pad and pump (circles).

| Part | X left | X right | Y bottom | Y top |
|---|---|---|---|---|
| frame | 100.0 | 512.5 | 106.5 | 110.5 |
| frame | 100.0 | 512.5 | 169.5 | 173.5 |
| boss | 320.0 | 350.0 | 110.5 | 116.0 |
| boss | 320.0 | 350.0 | 164.0 | 169.5 |
| arm | 320.0 | 478.2 | 116.5 | 121.5 |
| arm | 320.0 | 478.2 | 158.5 | 163.5 |
| bell | 290.0 | 350.0 | 126.0 | 131.0 |
| bell | 290.0 | 350.0 | 149.0 | 154.0 |
| hub | 320.0 | 350.0 | 121.5 | 126.0 |
| hub | 320.0 | 350.0 | 154.0 | 158.5 |
| link | 349.5 | 496.7 | 111.0 | 116.0 |
| link | 349.5 | 496.7 | 164.0 | 169.0 |
| bracket | 479.0 | 496.7 | 116.5 | 119.5 |
| bracket | 479.0 | 496.7 | 160.5 | 163.5 |
| cup_wall | 449.7 | 484.7 | 122.0 | 125.0 |
| cup_wall | 449.7 | 484.7 | 155.0 | 158.0 |
| cup_base | 449.7 | 484.7 | 125.0 | 140.0 |
| cup_base | 449.7 | 484.7 | 140.0 | 155.0 |
| wheel | 482.5 | 517.5 | 93.5 | 106.0 |
| wheel | 482.5 | 517.5 | 174.0 | 186.5 |
| stub | 496.0 | 504.0 | 90.5 | 106.5 |
| stub | 496.0 | 504.0 | 173.5 | 189.5 |
| pin2 | 326.0 | 344.0 | 106.5 | 181.5 |
| pin2h | 322.5 | 347.5 | 102.5 | 106.5 |
| basepin | 145.3 | 161.8 | 106.5 | 181.5 |
| basepinh | 141.8 | 165.3 | 102.5 | 106.5 |
| pin1 | 295.3 | 311.8 | 126.0 | 163.5 |
| pin1h | 291.8 | 315.3 | 122.0 | 126.0 |
| pin5 | 352.0 | 362.0 | 105.5 | 125.5 |
| pin5 | 352.0 | 362.0 | 154.5 | 174.5 |
| pin5h | 349.5 | 364.5 | 103.0 | 105.5 |
| pin5h | 349.5 | 364.5 | 174.5 | 177.0 |
| pin4 | 484.7 | 493.7 | 111.0 | 169.0 |
| anchor | 432.5 | 437.5 | 106.0 | 174.0 |
| reservoir | 165.0 | 285.0 | 114.0 | 140.0 |
| reservoir | 165.0 | 285.0 | 140.0 | 166.0 |
| base_lug | 141.0 | 165.0 | 130.0 | 140.0 |
| base_lug | 141.0 | 165.0 | 140.0 | 150.0 |
| rod_eye | 285.0 | 318.5 | 132.5 | 140.0 |
| rod_eye | 285.0 | 318.5 | 140.0 | 147.5 |
| cross_plate | 100.0 | 137.5 | 110.5 | 140.0 |
| cross_plate | 100.0 | 137.5 | 140.0 | 169.5 |
| pump_base | 112.5 | 137.5 | 127.5 | 140.0 |
| pump_base | 112.5 | 137.5 | 140.0 | 152.5 |
| lever | 101.5 | 129.5 | 135.0 | 140.0 |
| lever | 101.5 | 129.5 | 140.0 | 145.0 |
| socket | 60.9 | 101.0 | 132.5 | 140.0 |
| socket | 60.9 | 101.0 | 140.0 | 147.5 |
| handle | 15.9 | 60.9 | 133.8 | 140.0 |
| handle | 15.9 | 60.9 | 140.0 | 146.2 |
| saddle pad Ø70 (circle) | centre X 467.2 | | centre Y 140.0 | R 17.5 |
| pump Ø27 (circle) | centre X 126.0 | | centre Y 140.0 | R 6.8 |

## Step 9 - Dimensions

| Dimension | Dimension line | Text |
|---|---|---|
| h min 100 | vertical at X 535.0, Y 290.0 to 340.0 | 100 (h min) |
| h max 480 | vertical at X 555.0, Y 290.0 to 530.0 | 480 (h max) |
| C1 142.076 | horizontal at Y 552.5, X 396.2 to 467.2 | 142.076 (C1) |
| Ram closed Lc 300 | horizontal at Y 274.0, X 153.5 to 303.5 | 300 |
| Overall length 835 | horizontal at Y 256.0, X 100.0 to 517.5 | 835 |
| beta 24° | arc R 55.0 about pin 2, from -24° to 0° | 24° |
| gamma 65° | arc R 115.0 about pin 2, from 0° to 65° | 65° |
| Plan widths | 186 (wheels), 134 (frame outer), 118 (frame inner) | see PDF |

## Step 10 - Balloons (circle R 5, number 4 mm high) - all 18 parts-list items

| Item | View | Leader start (dot) X, Y | Balloon centre X, Y |
|---|---|---|---|
| 1 | side | (478.2, 339.0) | (480.0, 370.0) |
| 2 | side | (483.7, 332.5) | (500.0, 370.0) |
| 3 | side | (400.0, 385.0) | (410.0, 440.0) |
| 4 | side | (410.0, 334.5) | (390.0, 310.0) |
| 5 | side | (327.2, 389.1) | (280.0, 435.0) |
| 6 | side | (312.4, 319.4) | (340.0, 304.0) |
| 7 | side | (225.0, 347.6) | (210.0, 390.0) |
| 8 | side | (294.0, 337.6) | (287.5, 366.0) |
| 9 | side | (129.0, 370.0) | (147.5, 415.0) |
| 10 | side | (32.3, 455.6) | (62.5, 415.0) |
| 11 | side | (510.3, 319.8) | (520.0, 370.0) |
| 12 | side | (107.5, 299.0) | (75.0, 310.0) |
| 13 | side | (185.0, 360.0) | (170.0, 382.5) |
| 14 | side | (464.9, 305.0) | (450.0, 272.5) |
| 15 | side | (467.2, 327.7) | (430.0, 415.0) |
| 16 | plan | (489.2, 125.0) | (485.0, 77.5) |
| 17 | plan | (357.0, 104.5) | (345.0, 77.5) |
| 18 | side | (148.4, 315.7) | (137.5, 297.5) |

Finish with the notes (bottom left, 3.5 mm lettering), parts list, design-data table and title block exactly as on the printed PDF `Assembly_JACK-00_800x600_1to2.pdf`.
