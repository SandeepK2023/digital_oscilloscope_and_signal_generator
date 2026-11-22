import cadquery as cq

# Switch Parameters (in mm)
BODY_XY = 12.0
BODY_H = 3.5
PLUNGER_DIA = 6.8
PLUNGER_H = 3.8
PIN_SPAN_X = 12.5
PIN_PITCH_Y = 5.0
PIN_LEN = 3.5

# 1. Base Housing
body = (
    cq.Workplane("XY")
    .box(BODY_XY, BODY_XY, BODY_H)
    .translate((0, 0, BODY_H / 2.0))
)

# 2. Metal Bracket
bracket = (
    cq.Workplane("XY")
    .workplane(offset=BODY_H)
    .box(BODY_XY - 0.1, BODY_XY - 0.1, 0.3)
    .translate((0, 0, 0.15))
)

# 3. Round Plunger
plunger = (
    cq.Workplane("XY")
    .workplane(offset=BODY_H + 0.3)
    .circle(PLUNGER_DIA / 2.0)
    .extrude(PLUNGER_H)
)

# 4. Four Solder Pins
pins = None
for x in [-PIN_SPAN_X / 2.0, PIN_SPAN_X / 2.0]:
    for y in [-PIN_PITCH_Y / 2.0, PIN_PITCH_Y / 2.0]:
        pin = (
            cq.Workplane("XY")
            .workplane(offset=-PIN_LEN)
            .rect(0.7, 0.3)
            .extrude(PIN_LEN + 1.5)
            .translate((x, y, 0))
        )
        pins = pin if pins is None else pins.union(pin)

# Combine and export
switch = body.union(bracket).union(plunger).union(pins)
cq.exporters.export(switch, "tact_switch_12x12mm.step")
print("Saved tact_switch_12x12mm.step successfully.")