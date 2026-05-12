from controller import Supervisor, Motor, InertialUnit, Accelerometer, Gyro
import math

# ══════════════════════════════════════════════════════════════
#  PD GAINS
# ══════════════════════════════════════════════════════════════
# Standing (proven perfect from console)
KP_ANKLE_P  = 3.00;  KD_ANKLE_P  = 0.40
KP_HIP_P    = 0.80;  KD_HIP_P    = 0.14
KP_ANKLE_R  = 2.50;  KD_ANKLE_R  = 0.35
KP_HIP_R    = 0.80;  KD_HIP_R    = 0.14

# Walking (reduced to avoid over-correction causing oscillation)
KP_ANKLE_PW = 1.80;  KD_ANKLE_PW = 0.18
KP_HIP_PW   = 0.50;  KD_HIP_PW   = 0.07
KP_ANKLE_RW = 2.00;  KD_ANKLE_RW = 0.20
KP_HIP_RW   = 0.50;  KD_HIP_RW   = 0.07

# Roll integral (anti-drift) -- modest to prevent windup
KI_ROLL     = 0.50
KI_MAX      = 0.08
INTEGRAL_DECAY = 0.992

IMU_ALPHA   = 0.72

# ══════════════════════════════════════════════════════════════
#  TILT THRESHOLDS
# ══════════════════════════════════════════════════════════════
TILT_SQUAT  = 0.07   # raised from 0.05 (avoid false triggers during gait)
TILT_DEEP   = 0.16
FALL_LIMIT  = 0.75

# ══════════════════════════════════════════════════════════════
#  BASE POSE
# ══════════════════════════════════════════════════════════════
BASE_HIP_P   = -0.08   # slightly less flexed (more upright = less forward lean)
BASE_KNEE    =  0.20
BASE_ANKLE_P = -0.12

KNEE_STAND  = BASE_KNEE           # 0.20
KNEE_SQUAT  = BASE_KNEE + 0.22    # 0.42 -- clearly visible squat
KNEE_DEEP   = BASE_KNEE + 0.48    # 0.68 -- deep recovery squat

SQ_STAND = 0.00
SQ_SQUAT = 0.15
SQ_DEEP  = 0.32

# ══════════════════════════════════════════════════════════════
#  GAIT -- conservative values proven not to cause pitch drift
# ══════════════════════════════════════════════════════════════
WALK_SPEED  = 0.050   # rad/step -> 4.0s cycle (stable speed)
WALK_RAMP   = 120     # steps -> 3.84s ramp (gentler than before)

HIP_STANCE  = 0.08    # REDUCED from 0.16 -- was main cause of pitch instability
HIP_SWING   = 0.05    # REDUCED from 0.10
# Net = 0.03 rad per half-cycle -- small but robot WILL move forward reliably

KNEE_AMP    = 0.10    # knee lift during swing
ANKLE_AMP   = 0.03    # ankle push-off
ARM_AMP     = 0.20    # shoulder counter-swing

# Pitch bias offset during walking (compensates stance-leg forward lean)
WALK_LEAN_OFFSET = -0.015  # subtract this from pitch error during walk
                            # makes controller target slight backward lean
                            # to counteract the forward drift from hip stance

# ══════════════════════════════════════════════════════════════
#  HARDWARE LIMITS  (verified against NAO Webots model)
# ══════════════════════════════════════════════════════════════
ANKLE_P_LIM =  0.52    # AnklePitch safe range
ANKLE_R_LIM =  0.38    # AnkleRoll safe range (hardware: 0.397880)
HIP_P_MIN   = -0.60    # HipPitch min (hardware: -0.671919)
HIP_P_MAX   =  0.45    # HipPitch max (hardware: 0.514872)
HIP_R_LIM   =  0.370   # HipRoll CORRECTED (hardware: 0.379435, use 0.370 for margin)
KNEE_MAX    =  2.00    # KneePitch max (hardware: 2.112642)
ARM_P_LIM   =  2.08

STAND_END   = 10.0
WARMUP_STEPS = 80

PUSHES = [
    ( 4.0, [20.0,  0.0, 0.0], 0.08, "Forward 20N [standing]"),
    ( 7.0, [ 0.0, 15.0, 0.0], 0.08, "Sideways 15N [standing]"),
    (18.0, [20.0,  0.0, 0.0], 0.08, "Forward 20N [walking]"),
    (24.0, [ 0.0, 12.0, 0.0], 0.08, "Sideways 12N [walking]"),
    (32.0, [22.0,  0.0, 0.0], 0.10, "Forward 22N [walking stronger]"),
]

# ══════════════════════════════════════════════════════════════
#  HELPERS
# ══════════════════════════════════════════════════════════════
def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# ══════════════════════════════════════════════════════════════
#  INIT
# ══════════════════════════════════════════════════════════════
robot      = Supervisor()
robot_node = robot.getSelf()
ts         = int(robot.getBasicTimeStep())
dt         = ts / 1000.0
cycle_s    = 2.0*math.pi*dt/WALK_SPEED

print("=" * 60)
print("  NAO: STABLE FORWARD WALKING + PUSH RECOVERY")
print("  Muhammad Ali Nasir")
print("=" * 60)
print(f"  Timestep   : {ts} ms")
print(f"  Walk speed : {WALK_SPEED} rad/step  cycle={cycle_s:.1f}s")
print(f"  Ramp       : {WALK_RAMP*dt:.1f}s")
print(f"  Hip: stance={HIP_STANCE}  swing={HIP_SWING}  net={HIP_STANCE-HIP_SWING:.3f}")
print(f"  Walk lean offset: {WALK_LEAN_OFFSET} rad (pitch bias compensation)")
print(f"  HIP_R_LIM={HIP_R_LIM} (corrected, was 0.38 -> caused WARNING)")
print(f"  Knee: stand={KNEE_STAND:.2f} squat={KNEE_SQUAT:.2f} deep={KNEE_DEEP:.2f}")
print(f"  Pushes: {len(PUSHES)}")
for p in PUSHES:
    print(f"    t={p[0]:.0f}s  {p[1]}N  {p[3]}")

MOTOR_NAMES = [
    "LHipYawPitch","RHipYawPitch",
    "LHipRoll",    "RHipRoll",
    "LHipPitch",   "RHipPitch",
    "LKneePitch",  "RKneePitch",
    "LAnklePitch", "RAnklePitch",
    "LAnkleRoll",  "RAnkleRoll",
    "LShoulderPitch","RShoulderPitch",
    "LShoulderRoll", "RShoulderRoll",
    "LElbowYaw",   "RElbowYaw",
    "LElbowRoll",  "RElbowRoll",
]
motors = {}
for n in MOTOR_NAMES:
    d = robot.getDevice(n)
    if d:
        d.setVelocity(3.0)
        motors[n] = d
print(f"[OK] {len(motors)}/{len(MOTOR_NAMES)} motors  vel=3.0 rad/s")

def enable_sensor(name):
    s = robot.getDevice(name)
    if s: s.enable(ts); print(f"[OK] {name}")
    else: print(f"[!!] {name} NOT FOUND")
    return s

imu = enable_sensor("inertial unit")
acc = enable_sensor("accelerometer")
gyr = enable_sensor("gyro")

def M(name, val):
    if name in motors:
        motors[name].setPosition(val)

# ══════════════════════════════════════════════════════════════
#  NEUTRAL POSE
# ══════════════════════════════════════════════════════════════
def pose_neutral():
    M("LHipYawPitch", 0.0); M("RHipYawPitch", 0.0)
    M("LHipRoll",     0.0); M("RHipRoll",     0.0)
    M("LHipPitch",   BASE_HIP_P);   M("RHipPitch",   BASE_HIP_P)
    M("LKneePitch",  BASE_KNEE);    M("RKneePitch",  BASE_KNEE)
    M("LAnklePitch", BASE_ANKLE_P); M("RAnklePitch", BASE_ANKLE_P)
    M("LAnkleRoll",  0.0);          M("RAnkleRoll",  0.0)
    M("LShoulderPitch", 1.30); M("RShoulderPitch", 1.30)
    M("LShoulderRoll",  0.30); M("RShoulderRoll", -0.30)
    M("LElbowYaw",     -1.50); M("RElbowYaw",      1.50)
    M("LElbowRoll",    -0.55); M("RElbowRoll",      0.55)

# ══════════════════════════════════════════════════════════════
#  WARMUP + CALIBRATION
# ══════════════════════════════════════════════════════════════
print("\n[..] Warmup ...")
samples = []
for step in range(WARMUP_STEPS):
    pose_neutral()
    robot.step(ts)
    if step >= WARMUP_STEPS - 30 and imu:
        samples.append(imu.getRollPitchYaw())

pitch_axis = pitch_off = 0
roll_axis  = roll_off  = 0
if samples:
    means = [sum(s[i] for s in samples)/len(samples) for i in range(3)]
    print(f"[CAL] ax0={means[0]:.4f}  ax1={means[1]:.4f}  ax2={means[2]:.4f}")
    pitch_axis, roll_axis = (0,1) if abs(means[0]) < abs(means[1]) else (1,0)
    pitch_off = means[pitch_axis]
    roll_off  = means[roll_axis]
    print(f"[CAL] pitch=axis{pitch_axis}(off={pitch_off:.4f})  "
          f"roll=axis{roll_axis}(off={roll_off:.4f})")
else:
    pitch_axis, roll_axis, pitch_off, roll_off = 1, 0, 0.0, 0.0

push_events = []
for p in PUSHES:
    ls = int(p[0]/dt)
    le = ls + max(1, int(p[2]/dt))
    push_events.append({"ls":ls,"le":le,"f":p[1],"label":p[3],"fired":False})

STAND_END_LOOP = int(STAND_END/dt)
print(f"\n[GO] Stand until t={STAND_END:.0f}s, then walk forever")
print("-" * 60)

# ══════════════════════════════════════════════════════════════
#  STATE
# ══════════════════════════════════════════════════════════════
loop          = 0
sim_time      = 0.0
fp = fr       = 0.0
bal_state     = "stand"
phase         = "standing"
walk_cycle    = 0.0
walk_step     = 0
max_tilt      = 0.0
roll_integral = 0.0

# ══════════════════════════════════════════════════════════════
#  MAIN LOOP
# ══════════════════════════════════════════════════════════════
while robot.step(ts) != -1:
    loop     += 1
    sim_time += dt

    # ── 1. SENSORS ───────────────────────────────────────────
    rp = rr = gp = gr = 0.0
    if imu:
        rpy = imu.getRollPitchYaw()
        rp  = rpy[pitch_axis] - pitch_off
        rr  = rpy[roll_axis]  - roll_off
    elif acc:
        av = acc.getValues(); g = 9.81
        rp = math.asin(clamp(av[0]/g,-1,1))
        rr = math.asin(clamp(av[1]/g,-1,1))
    if gyr:
        gv = gyr.getValues()
        gp = gv[pitch_axis]
        gr = gv[roll_axis]

    fp = IMU_ALPHA*rp + (1-IMU_ALPHA)*fp
    fr = IMU_ALPHA*rr + (1-IMU_ALPHA)*fr
    pitch = fp
    roll  = fr
    tilt  = math.sqrt(pitch*pitch + roll*roll)
    if tilt > max_tilt:
        max_tilt = tilt

    # ── 2. ROLL INTEGRAL (anti-drift) ────────────────────────
    if phase == "walking" and bal_state == "stand":
        roll_integral = roll_integral * INTEGRAL_DECAY + roll * dt
        roll_integral = clamp(roll_integral, -KI_MAX/KI_ROLL, KI_MAX/KI_ROLL)
    else:
        roll_integral *= 0.95  # decay faster when not in steady walk

    roll_i_corr = clamp(KI_ROLL * roll_integral, -KI_MAX, KI_MAX)

    # ── 3. PUSHES ────────────────────────────────────────────
    for pe in push_events:
        if loop == pe["ls"]:
            print(f"\n{'='*52}")
            print(f"[PUSH] {pe['label']}  t={sim_time:.2f}s")
            print(f"{'='*52}")
            pe["fired"] = True
            roll_integral = 0.0
        if pe["fired"] and pe["ls"] <= loop < pe["le"]:
            robot_node.addForce(pe["f"], False)

    # ── 4. PHASE SWITCH ──────────────────────────────────────
    if phase == "standing" and loop > STAND_END_LOOP:
        phase = "walking"
        walk_cycle = 0.0
        walk_step  = 0
        roll_integral = 0.0
        print(f"\n[>>>] WALK PHASE START  t={sim_time:.1f}s")
        print(f"      cycle={cycle_s:.1f}s  ramp={WALK_RAMP*dt:.1f}s  "
              f"stance={HIP_STANCE}  swing={HIP_SWING}")

    # ── 5. BALANCE STATE ─────────────────────────────────────
    prev_bs = bal_state
    if   tilt > FALL_LIMIT: bal_state = "fallen"
    elif tilt > TILT_DEEP:  bal_state = "deep"
    elif tilt > TILT_SQUAT: bal_state = "squat"
    else:                   bal_state = "stand"

    if bal_state != prev_bs:
        kn = {"stand":KNEE_STAND,"squat":KNEE_SQUAT,
              "deep":KNEE_DEEP,"fallen":BASE_KNEE}.get(bal_state, BASE_KNEE)
        print(f"[BAL] {prev_bs:6s} -> {bal_state:6s}  "
              f"p={pitch:+.3f} r={roll:+.3f}  "
              f"knee={kn:.2f}rad  t={sim_time:.2f}s")
        if bal_state in ("squat","deep","fallen"):
            roll_integral *= 0.5   # partial reset on disturbance

    if bal_state == "fallen":
        pose_neutral()
        if loop % max(1,int(2000/ts)) == 0:
            print(f"[FALL] t={sim_time:.1f}s  tilt={tilt:.3f}  -- holding neutral")
        continue

    # ── 6. PD CORRECTIONS ────────────────────────────────────
    if phase == "standing":
        kpa,kda = KP_ANKLE_P,  KD_ANKLE_P
        kph,kdh = KP_HIP_P,    KD_HIP_P
        kpr,kdr = KP_ANKLE_R,  KD_ANKLE_R
        kphr,kdhr=KP_HIP_R,    KD_HIP_R
        pitch_err = pitch              # no offset during standing
    else:
        kpa,kda = KP_ANKLE_PW, KD_ANKLE_PW
        kph,kdh = KP_HIP_PW,   KD_HIP_PW
        kpr,kdr = KP_ANKLE_RW, KD_ANKLE_RW
        kphr,kdhr=KP_HIP_RW,   KD_HIP_RW
        pitch_err = pitch - WALK_LEAN_OFFSET  # offset compensates stance lean

    gs = {"stand":1.0,"squat":2.0,"deep":3.0}.get(bal_state, 1.0)

    ac_p = clamp(gs*(kpa*pitch_err + kda*gp),        -ANKLE_P_LIM, ANKLE_P_LIM)
    hc_p = clamp(gs*(kph*pitch_err + kdh*gp),        -0.25,        0.25)
    ac_r = clamp(gs*(kpr*roll      + kdr*gr) + roll_i_corr,
                 -ANKLE_R_LIM, ANKLE_R_LIM)
    hc_r = clamp(gs*(kphr*roll     + kdhr*gr) + roll_i_corr*0.4,
                 -HIP_R_LIM,  HIP_R_LIM)

    # Squat and knee targets
    if   bal_state == "stand": knee_tgt, sq = KNEE_STAND, SQ_STAND
    elif bal_state == "squat": knee_tgt, sq = KNEE_SQUAT, SQ_SQUAT
    else:                      knee_tgt, sq = KNEE_DEEP,  SQ_DEEP

    # ── 7A. STANDING ─────────────────────────────────────────
    if phase == "standing":
        M("LHipPitch",   clamp(BASE_HIP_P   - sq - hc_p, HIP_P_MIN, HIP_P_MAX))
        M("RHipPitch",   clamp(BASE_HIP_P   - sq - hc_p, HIP_P_MIN, HIP_P_MAX))
        M("LKneePitch",  clamp(knee_tgt,               0.0, KNEE_MAX))
        M("RKneePitch",  clamp(knee_tgt,               0.0, KNEE_MAX))
        M("LAnklePitch", clamp(BASE_ANKLE_P + sq*0.65 + ac_p, -ANKLE_P_LIM, ANKLE_P_LIM))
        M("RAnklePitch", clamp(BASE_ANKLE_P + sq*0.65 + ac_p, -ANKLE_P_LIM, ANKLE_P_LIM))
        M("LHipRoll",    clamp( hc_r, -HIP_R_LIM, HIP_R_LIM))
        M("RHipRoll",    clamp(-hc_r, -HIP_R_LIM, HIP_R_LIM))
        M("LAnkleRoll",  clamp(-ac_r*0.5, -ANKLE_R_LIM, ANKLE_R_LIM))
        M("RAnkleRoll",  clamp( ac_r*0.5, -ANKLE_R_LIM, ANKLE_R_LIM))
        M("LHipYawPitch",0.0); M("RHipYawPitch",0.0)
        asp = 0.30 + sq*0.9
        app = 1.30 - sq*0.8
        M("LShoulderPitch", clamp(app,  0.0, ARM_P_LIM))
        M("RShoulderPitch", clamp(app,  0.0, ARM_P_LIM))
        M("LShoulderRoll",  clamp( asp, 0.0,  1.56))
        M("RShoulderRoll",  clamp(-asp,-1.56,  0.0))
        M("LElbowYaw",-1.50); M("RElbowYaw", 1.50)
        M("LElbowRoll", clamp(-0.55-sq*0.20,-1.56,0.0))
        M("RElbowRoll", clamp( 0.55+sq*0.20, 0.0, 1.56))

    # ── 7B. WALKING ──────────────────────────────────────────
    else:
        walk_step  += 1
        ramp        = min(1.0, walk_step / WALK_RAMP)
        walk_cycle += WALK_SPEED
        if walk_cycle >= 2.0*math.pi:
            walk_cycle -= 2.0*math.pi

        s = math.sin(walk_cycle)   # +1=left stance, -1=left swing

        # Asymmetric hip pitch: stance > swing = net forward propulsion
        def hip_gait(ps):
            return BASE_HIP_P + (HIP_STANCE if ps>=0 else HIP_SWING)*ramp*ps

        lhp = clamp(hip_gait( s) + hc_p, HIP_P_MIN, HIP_P_MAX)
        rhp = clamp(hip_gait(-s) + hc_p, HIP_P_MIN, HIP_P_MAX)

        # Knee: balance-state base + swing lift
        lkn = clamp(knee_tgt + KNEE_AMP*ramp*max(0.0,-s), 0.0, KNEE_MAX)
        rkn = clamp(knee_tgt + KNEE_AMP*ramp*max(0.0, s), 0.0, KNEE_MAX)

        # Ankle pitch: push-off + squat + balance
        lap = clamp(BASE_ANKLE_P + ANKLE_AMP*ramp*max(0.0, s)
                    + sq*0.65 + ac_p, -ANKLE_P_LIM, ANKLE_P_LIM)
        rap = clamp(BASE_ANKLE_P + ANKLE_AMP*ramp*max(0.0,-s)
                    + sq*0.65 + ac_p, -ANKLE_P_LIM, ANKLE_P_LIM)

        # Hip roll: balance ONLY (no gait oscillation -- proven fix)
        M("LHipRoll",    clamp( hc_r, -HIP_R_LIM, HIP_R_LIM))
        M("RHipRoll",    clamp(-hc_r, -HIP_R_LIM, HIP_R_LIM))

        # Ankle roll: balance ONLY
        M("LAnkleRoll",  clamp(-ac_r*0.5, -ANKLE_R_LIM, ANKLE_R_LIM))
        M("RAnkleRoll",  clamp( ac_r*0.5, -ANKLE_R_LIM, ANKLE_R_LIM))

        M("LHipPitch",    lhp); M("RHipPitch",    rhp)
        M("LKneePitch",   lkn); M("RKneePitch",   rkn)
        M("LAnklePitch",  lap); M("RAnklePitch",  rap)
        M("LHipYawPitch", 0.0); M("RHipYawPitch", 0.0)

        # Arms: counter-swing
        M("LShoulderPitch", clamp(1.20 + ARM_AMP*ramp*s, 0.0, ARM_P_LIM))
        M("RShoulderPitch", clamp(1.20 - ARM_AMP*ramp*s, 0.0, ARM_P_LIM))
        M("LShoulderRoll",  0.20); M("RShoulderRoll", -0.20)
        M("LElbowYaw",     -1.30); M("RElbowYaw",      1.30)
        M("LElbowRoll",    -0.40); M("RElbowRoll",      0.40)

    # ── 8. STATUS every 1 s ──────────────────────────────────
    if loop % max(1, int(1000/ts)) == 0:
        ph  = "[STAND]" if phase == "standing" else "[WALK ]"
        bsi = {"stand":"(ok)","squat":"(sq)","deep":"(dp)","fallen":"(!!)"}
        kn  = {"stand":KNEE_STAND,"squat":KNEE_SQUAT,
               "deep":KNEE_DEEP}.get(bal_state, BASE_KNEE)
        ext = f"  cyc={walk_cycle:.2f} ramp={ramp:.2f}" if phase=="walking" else ""
        print(f"{ph}{bsi.get(bal_state,'(?)')}  t={sim_time:5.1f}s  "
              f"p={pitch:+.4f} r={roll:+.4f}  "
              f"ap={ac_p:+.3f} ar={ac_r:+.3f} "
              f"ri={roll_integral:+.4f}  "
              f"knee={kn:.2f}{ext}  max={max_tilt:.4f}")

print("Simulation ended.")