LTP-537 KiCad library package

Files:
- LTP-537.kicad_sym : KiCad symbol
- LTP-537.kicad_mod : KiCad through-hole footprint
- LTP-537.wrl       : simplified KiCad 3D VRML model

Based on the supplied mechanical drawing and the LTP-537JD datasheet.
Mechanical assumptions:
- 0.5 inch (12.7 mm) character height
- Body envelope approximately 16.00 x 25.00 mm
- Package depth approximately 9.50 mm
- 18 through-hole pins
- 2.54 mm pin pitch
- 12.70 mm pin-row spacing
- 0.50 mm nominal lead width/diameter
- Common cathode

Pinout:
1 B
2 A
3 M
4 K
5 H
6 G
7 T
8 F
9 E
10 DP
11 S
12 R
13 D
14 U
15 P
16 C
17 N
18 COMMON CATHODE

The exact electrical pinout above is for LTP-537JD and is documented in the
Lite-On datasheet. Other LTP-537 suffixes should be checked before production.

Footprint pad choice: 0.9 mm drill, 1.8 mm pad. This is an engineering choice,
not a dimension stated in the mechanical drawing; adjust if your PCB fabricator
or actual lead fit requires it.

The 3D model is intentionally simplified for PCB visualization/clearance checking.
It is not intended as a manufacturing-accurate optical/mechanical replica.
