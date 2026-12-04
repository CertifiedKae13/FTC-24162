import itertools
from xml.sax.saxutils import escape
_n = itertools.count(1)
class B:
    def __init__(s, t, fields=None, values=None, stmts=None, mut=None):
        s.id = "b%d" % next(_n); s.t = t; s.f = fields or {}; s.v = values or {}; s.s = stmts or {}; s.m = mut; s.next = None
    def r(s, top=None):
        a = ' id="%s"' % s.id + (' x="%d" y="%d"' % top if top else '')
        o = '<block type="%s"%s>' % (s.t, a)
        if s.m is not None: o += s.m
        for k, v in s.f.items(): o += '<field name="%s">%s</field>' % (k, escape(str(v)))
        for k, v in s.v.items(): o += '<value name="%s">%s</value>' % (k, v.r())
        for k, v in s.s.items(): o += '<statement name="%s">%s</statement>' % (k, v.r() if v else '')
        if s.next: o += '<next>%s</next>' % s.next.r()
        return o + '</block>'
def chain(*bl):
    bl = [b for b in bl if b]
    def tail(x):
        while x.next: x = x.next
        return x
    for a, b in zip(bl, bl[1:]): tail(a).next = b   # splice after the END of a (a may already be a chain)
    return bl[0] if bl else None
num = lambda x: B("math_number", {"NUM": x})
txt = lambda x: B("text", {"TEXT": x})
gv = lambda n: B("variables_get", {"VAR": n})
sv = lambda n, v: B("variables_set", {"VAR": n}, {"VALUE": v})
ar = lambda op, a, b: B("math_arithmetic", {"OP": op}, {"A": a, "B": b})
cmp_ = lambda op, a, b: B("logic_compare", {"OP": op}, {"A": a, "B": b})
land = lambda a, b: B("logic_operation", {"OP": "AND"}, {"A": a, "B": b})
neg = lambda a: B("logic_negate", {}, {"BOOL": a})
gp = lambda p: B("gamepad_getProperty_Boolean", {"IDENTIFIER": "gamepad1", "PROP": p})
iff = lambda c, body: B("controls_if", {}, {"IF0": c}, {"DO0": body})
def motor_num(m, p, v): return B("dcMotor_setProperty_Number", {"IDENTIFIER": m, "PROP": p}, {"VALUE": v})
def motor_dir(m, d): return B("dcMotor_setProperty_Direction", {"IDENTIFIER": m, "PROP": "Direction"}, {"VALUE": B("dcMotor_typedEnum_direction", {"DIRECTION": d})})
def motor_mode(m): return B("dcMotor_setProperty_RunMode", {"IDENTIFIER": m, "PROP": "Mode"}, {"VALUE": B("dcMotor_typedEnum_runMode", {"RUN_MODE": "RUN_WITHOUT_ENCODER"})})
def motor_zero(m): return B("dcMotor_setProperty_ZeroPowerBehavior", {"IDENTIFIER": m, "PROP": "ZeroPowerBehavior"}, {"VALUE": B("dcMotor_typedEnum_zeroPowerBehavior", {"ZERO_POWER_BEHAVIOR": "FLOAT"})})
def clamp(v, lo, hi):
    return chain(iff(cmp_("LT", gv(v), num(lo)), sv(v, num(lo))), iff(cmp_("GT", gv(v), num(hi)), sv(v, num(hi))))
def edge(prop, prev, body): return iff(land(gp(prop), neg(gv(prev))), body)
def rnd(v, k): return ar("DIVIDE", B("math_round", {"OP": "ROUND"}, {"NUM": ar("MULTIPLY", gv(v), num(k))}), num(k))

# My Block: fire(firePower, fireSeconds). +power = launch: launch1 counter-clockwise, launch2 clockwise (set by direction).
def ramp_proc(name, pw, sec, sign, taper=False):
    # lower (taper=False): soft start, +0.04 per 20 ms step = 2.0 power per second (0 -> 1 in 0.5 s), never above `pw`.
    # fire / raise (taper=True): strongest at the start, falling in a straight line to 0 at the end of the time.
    out = lambda: ar("MULTIPLY", gv("cur"), num(sign))
    if taper:
        step = sv("cur", ar("MULTIPLY", gv(pw), ar("MINUS", num(1), ar("DIVIDE", gv("ms"), ar("MULTIPLY", gv(sec), num(1000))))))
        steps = [step]
    else:
        steps = [sv("cur", ar("ADD", gv("cur"), num(0.04))), iff(cmp_("GT", gv("cur"), gv(pw)), sv("cur", gv(pw)))]
    return B("procedures_defnoreturn", {"NAME": name}, {}, {"STACK": chain(
        sv("ms", num(0)),
        # Start from a DECIMAL expression: the Blocks-to-Java converter types a variable from its first value, and a
        # plain 0 made `cur` an int, so every "cur + 0.04" was cut back to 0 and the motors never got power.
        sv("cur", ar("MULTIPLY", num(0.04), num(0))),
        B("controls_whileUntil", {"MODE": "WHILE"}, {"BOOL": land(land(cmp_("LT", gv("ms"), ar("MULTIPLY", gv(sec), num(1000))), B("linearOpMode_opModeIsActive")), neg(gp("B")))},
          {"DO": chain(
              *steps,
              motor_num("launch1", "Power", out()),
              motor_num("launch2", "Power", out()),
              B("linearOpMode_sleep", {}, {"MILLISECONDS": num(20)}),
              sv("ms", ar("ADD", gv("ms"), num(20))))}),
        motor_num("launch1", "Power", num(0)),
        motor_num("launch2", "Power", num(0)))},
        mut='<mutation><arg name="%s"></arg><arg name="%s"></arg></mutation>' % (pw, sec))

fire = ramp_proc("fire", "firePower", "fireSeconds", -1, taper=True)     # LAUNCH = negative power
lower = ramp_proc("lower", "lowerPower", "lowerSeconds", 1)  # LOWER = positive power

call = B("procedures_callnoreturn", {}, {"ARG0": gv("power"), "ARG1": gv("seconds")},
         mut='<mutation name="fire"><arg name="firePower"></arg><arg name="fireSeconds"></arg></mutation>')
call_lower = B("procedures_callnoreturn", {}, {"ARG0": gv("power"), "ARG1": gv("seconds")},
         mut='<mutation name="lower"><arg name="lowerPower"></arg><arg name="lowerSeconds"></arg></mutation>')

# Same approach as the Robonauts Everybot TeleOp: no timed procedures and no waiting loops. Every pass of the main
# loop the catapult follows the buttons directly: A held = raise (negative power on both motors), X held = lower
# (positive power), otherwise a small hold power (0 here) -- and the motors never stop listening to the gamepad.
motors = lambda v: chain(motor_num("launch1", "Power", v()), motor_num("launch2", "Power", v()))
mode = B("controls_if", {}, {"IF0": land(gp("A"), neg(gp("X"))), "IF1": gp("X")},
         {"DO0": motors(lambda: ar("MULTIPLY", gv("power"), num(-1))),     # raise = negative
          "DO1": motors(lambda: gv("power")),                              # lower = positive
          "ELSE": motors(lambda: gv("holdPower"))},
         mut='<mutation elseif="1" else="1"></mutation>')

main = B("procedures_defnoreturn", {"NAME": "runOpMode"}, {}, {"STACK": chain(
    motor_dir("launch1", "FORWARD"), motor_dir("launch2", "REVERSE"),
    motor_mode("launch1"), motor_mode("launch2"), motor_zero("launch1"), motor_zero("launch2"),
    motor_num("launch1", "Power", num(0)), motor_num("launch2", "Power", num(0)),
    # decimal expressions -> the Blocks-to-Java converter makes these doubles, not ints
    sv("power", ar("ADD", num(0.5), num(0.5))),
    sv("holdPower", ar("MULTIPLY", num(0.04), num(0))),
    *[sv(n, B("logic_boolean", {"BOOL": "FALSE"})) for n in ("pu", "pd", "plb", "prb")],
    B("linearOpMode_waitForStart"),
    B("controls_whileUntil", {"MODE": "WHILE"}, {"BOOL": B("linearOpMode_opModeIsActive")}, {"DO": chain(
        edge("DpadUp", "pu", sv("power", ar("ADD", gv("power"), num(0.05)))),
        edge("DpadDown", "pd", sv("power", ar("MINUS", gv("power"), num(0.05)))),
        edge("RightBumper", "prb", sv("power", ar("ADD", gv("power"), num(0.01)))),
        edge("LeftBumper", "plb", sv("power", ar("MINUS", gv("power"), num(0.01)))),
        sv("power", rnd("power", 100)), clamp("power", 0, 1),
        sv("pu", gp("DpadUp")), sv("pd", gp("DpadDown")),
        sv("plb", gp("LeftBumper")), sv("prb", gp("RightBumper")),
        mode,
        B("telemetry_addNumericData_Number", {}, {"KEY": txt("Power (d-pad U/D 0.05, bumpers 0.01)"), "NUMBER": gv("power")}),
        B("telemetry_addTextData_All", {}, {"KEY": txt("Hold A = raise (negative), hold X = lower (positive)"), "TEXT": txt("release = stop")}),
        B("telemetry_update"))}),
    motors(lambda: num(0)))})

out = ('<xml xmlns="https://developers.google.com/blockly/xml">'
       + main.r((20, 20)) + '</xml>\n'
       '<Extra><Enabled value="true"/><Flavor value="TELEOP"/><Group value="Tools"/></Extra>\n')
open("LaunchPowerTest.blk", "w").write(out)
print(len(out))
