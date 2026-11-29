"""Compare stall recovery with local drag, detents and hard jams.

Requires Python 3.10+ and a C99 compiler for the shared library (GCC/clang
on Linux/macOS or MinGW-w64 GCC on Windows). Matplotlib is optional for plots.
"""
import argparse
import csv
import ctypes as C
from dataclasses import dataclass, replace
from math import copysign, degrees, radians, sin
import os
from pathlib import Path
from random import Random
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
INC = HERE.parent / "Core" / "Inc"
DT = 0.002
SPAN_MM = 250.0
A_US, B_US = 342, 1812
LEVEL_US, POS_US, NEG_US = 1470, 1920, 1060
HORN_MAX = radians(35)
LINKAGE = 0.081 / 0.26

METHODS = {
    "F": "F bù cũ",
    "Launch": "Bù một lần",
    "Exact": "Chờ E, DE bằng nhau",
    "Progress": "Tiến triển, không bù lăn",
    "G": "G có bù lăn",
}

@dataclass(frozen=True)
class Trial:
    name: str
    initial_mm: float
    target_mm: float
    static_increase_deg: float = 20.0
    static_decrease_deg: float = 24.0
    estimate_increase_deg: float = 20.0
    estimate_decrease_deg: float = 24.0
    ratio_kinetic: float = 0.48
    servo_tau_s: float = 0.080
    noise_mm: float = 0.22
    period_ms: int = 70
    seed: int = 17
    detents_mm: tuple = ()
    detent_deg: float = 0.0
    hard_jam: bool = False
    drag_zone_mm: tuple = ()
    drag_factor: float = 1.0
    kind: str = "recovery"
    displacements: tuple = ()  # (time in seconds, displacement in mm), released at rest


def cases():
    mid = Trial("Mắc kẹt giữa đường, chiều tăng x", 66.0, 169.0, detents_mm=(105.0,), detent_deg=26.0)
    return [
        mid,
        replace(mid, name="Mắc kẹt giữa đường, chiều giảm x", initial_mm=183, target_mm=82,
                detents_mm=(144,), detent_deg=29.0),
        replace(mid, name="Hai chỗ kẹt liên tiếp", detents_mm=(100, 136), detent_deg=26.5),
        replace(mid, name="Vùng cản rộng", detents_mm=(), drag_zone_mm=(94, 124),
                drag_factor=1.75),
        replace(mid, name="Ray không có điểm kẹt", detents_mm=()),
        replace(mid, name="Kẹt gần đích", initial_mm=119.0, target_mm=166.0,
                detents_mm=(151.0,), detent_deg=25.7),
        replace(mid, name="Nhiễu 0,65 mm", noise_mm=0.65),
        replace(mid, name="Servo chậm 140 ms", servo_tau_s=0.140),
        replace(mid, name="Chu kỳ đo 100 ms", period_ms=100),
        replace(mid, name="Ngưỡng lăn lệch 3°", static_increase_deg=23.0),
        replace(mid, name="Bắt đầu gần mốc A và đi vào trong", initial_mm=12, target_mm=125, detents_mm=(55,)),
        replace(mid, name="Cản cứng", hard_jam=True, kind="stop"),
        replace(mid, name="Ngưỡng kẹt vượt trần", detent_deg=36.0, kind="stop"),
        replace(mid, name="Mục tiêu sát đầu ray", initial_mm=198, target_mm=241, detents_mm=(), kind="stop"),
    ]


def robustness_cases(count):
    rng = Random(281)
    for i in range(count):
        sign = -1 if i % 2 else 1
        start = 70 if sign > 0 else 180
        goal = 169 if sign > 0 else 82
        yield Trial(
            f"Quét {i+1:02}", start, goal,
            static_increase_deg=20+rng.uniform(-1, 2), static_decrease_deg=24+rng.uniform(-1, 2),
            detents_mm=(start+sign*rng.uniform(27, 51),),
            detent_deg=rng.uniform(23, 29) if sign > 0 else rng.uniform(25, 31),
            ratio_kinetic=rng.uniform(0.36, 0.59), servo_tau_s=rng.uniform(0.060, 0.115),
            noise_mm=rng.uniform(0.10, 0.50), seed=3130+i,
        )


def clip(value, low, high):
    return max(low, min(high, value))


def echo_us(x_mm):
    return round(A_US + x_mm * (B_US - A_US) / SPAN_MM)


def movement_theta(pwm_us):
    """Positive simulation angle accelerates toward increasing x."""
    difference = pwm_us - LEVEL_US
    span = (POS_US - LEVEL_US) if difference >= 0 else (LEVEL_US - NEG_US)
    return -HORN_MAX * difference / span


def c_float_literal(value):
    return f"{value:.9e}f"


class Firmware:
    def __init__(self, build_dir, compiler, gain_deg=10.0):
        self.build_dir = build_dir
        self.compiler = compiler
        self.cache = {}
        self.gain_deg = gain_deg

    def library(self, mode, period_ms, estimated_right=20.0, estimated_left=24.0):
        pulses = 1 if mode in ("Launch", "Exact") else 12
        rolling = 0.0 if mode == "Progress" else 0.55
        key = (period_ms, estimated_right, estimated_left, pulses, rolling)
        if key in self.cache:
            return self.cache[key]

        flags = ["-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-pedantic"]
        if sys.platform == "win32":
            suffix = ".dll"
            flags += ["-shared"]
        elif sys.platform == "darwin":
            suffix = ".dylib"
            flags += ["-dynamiclib", "-fPIC"]
        else:
            suffix = ".so"
            flags += ["-shared", "-fPIC"]
        path = self.build_dir / f"firmware_{len(self.cache)}{suffix}"
        firmware_flags = {
            "BB_DIRECT_RAD_SCALE": c_float_literal(-radians(self.gain_deg)),
            "BB_PING_PERIOD_MS": str(period_ms) + "U",
            "BB_STICTION_NEG_DEG": c_float_literal(estimated_right),
            "BB_STICTION_POS_DEG": c_float_literal(estimated_left),
            "BB_STALL_MAX_PULSES": f"{pulses}U",
            "BB_STALL_ROLL_RATIO": c_float_literal(rolling),
        }
        cmd = [self.compiler, *flags, "-I", str(HERE), "-I", str(INC)]
        cmd += [f"-D{k}={v}" for k, v in firmware_flags.items()]
        cmd += [str(HERE / "host.c"), str(HERE / "servo.c"), "-lm", "-o", str(path)]
        subprocess.run(cmd, check=True)
        lib = C.CDLL(str(path))
        signature = {
            "reset_test": (None, C.c_uint),
            "send_key": (None, C.c_char),
            "sample_at": (None, C.c_uint32, C.c_uint32),
            "get_rows": (C.c_char_p,),
            "mode_now": (C.c_int,),
            "pulse_now": (C.c_int,),
            "ref_now": (C.c_float,),
            "pos_now": (C.c_float,),
            "v_now": (C.c_float,),
            "requested_theta": (C.c_float,),
            "commanded_theta": (C.c_float,),
            "stiction_phase": (C.c_int,),
            "boost_count": (C.c_uint,),
            "pulse_for_theta": (C.c_int, C.c_float),
            "stall_phase": (C.c_int,),
            "stall_reason": (C.c_int,),
            "stall_count": (C.c_uint,),
            "e_norm": (C.c_float,),
            "de_norm": (C.c_float,),
        }
        for name, (result, *args) in signature.items():
            fn = getattr(lib, name)
            fn.restype = result
            fn.argtypes = args
        self.cache[key] = lib
        return lib


def begin(lib, trial, method):
    lib.reset_test(1)
    lib.send_key(b"S")
    if trial.target_mm == 250.0 * 2 / 3:
        steps = b"3"
    else:
        steps = f"R{round(trial.target_mm)};".encode("ascii")
    for key in steps:
        lib.send_key(bytes([key]))
    lib.sample_at(trial.period_ms, echo_us(trial.initial_mm))
    key = b"F" if method == "F" else b"G"
    lib.send_key(key)
    assert chr(lib.mode_now()) == key.decode()
    return lib.ref_now()


def simulate(firmware, case, method, duration=19.0):
    lib = firmware.library(method, case.period_ms, case.estimate_increase_deg,
                           case.estimate_decrease_deg)
    reference_mm = begin(lib, case, method)
    sample_steps = round(case.period_ms / 1000 / DT)
    rng = Random(case.seed)
    static_right = 9.8 * sin(LINKAGE * radians(case.static_increase_deg))
    static_left = 9.8 * sin(LINKAGE * radians(case.static_decrease_deg))
    detent_accel = 9.8 * sin(LINKAGE * radians(case.detent_deg))
    x = case.initial_mm / 1000
    v = theta = command = exact_angle = 0.0
    reference = reference_mm / 1000
    direction = copysign(1.0, reference - x)
    unused_detents = sorted(case.detents_mm, reverse=direction < 0)
    captive = None
    jam_events = recovered = 0
    rails = False
    last_outside = -DT
    max_speed = overshoot = 0.0
    first_lock = None
    curve = []
    same_ms = exact_left = exact_count = 0
    previous_pair = None
    displacements = {round(t / DT): dx / 1000 for t, dx in case.displacements}

    for i in range(round(duration / DT) + 1):
        time_sec = i * DT
        if i in displacements:
            x += displacements[i]
            v = 0.0
        if i % sample_steps == 0:
            tick = (2 + i // sample_steps) * case.period_ms
            lib.sample_at(tick, echo_us(x * 1000 + rng.gauss(0, case.noise_mm)))
            pulse = lib.pulse_now()
            phase = chr(lib.stiction_phase() if method == "F" else lib.stall_phase())
            reason = chr(lib.stall_reason())
            if method == "Exact" and lib.stall_count() and phase in "TL" and reason not in "EA":
                # Same initial pulse and base FIS. The comparator watches
                # E and DE as displayed with three decimals on Hercules.
                pair = round(1000 * lib.e_norm()), round(1000 * lib.de_norm())
                same_ms = same_ms + case.period_ms if pair == previous_pair else 0
                previous_pair = pair
                err = reference_mm - lib.pos_now()
                if same_ms >= 700 and abs(err)>4 and exact_count < 11 and exact_left == 0:
                    exact_left = 1400
                    exact_count += 1
                    same_ms = 0
                target = -lib.requested_theta()
                if exact_left > 0 and abs(err) > 4:
                    target = copysign(radians(30),err)
                    exact_left -= case.period_ms
                    phase = "B"
                if abs(err) <= 4:
                    exact_left = 0
                    target = 0.0
                step = 0.87 * case.period_ms / 1000
                exact_angle += clip(clip(target,-HORN_MAX,HORN_MAX)-exact_angle,-step,step)
                pulse = lib.pulse_for_theta(-exact_angle)
            else:
                exact_angle = movement_theta(pulse)
            command = movement_theta(pulse)
            if first_lock is None and phase == "L" and (method != "Exact" or reason in "EA"):
                first_lock = time_sec

        theta += DT * clip((command - theta) / case.servo_tau_s, -radians(240), radians(240))
        gravity = 9.8 * sin(LINKAGE * theta)
        zone = case.drag_zone_mm
        factor = case.drag_factor if zone and zone[0] <= x*1000 <= zone[1] else 1.0
        right, left = static_right*factor, static_left*factor
        if captive is not None:
            if case.hard_jam or direction*gravity <= detent_accel:
                v = 0
            else:
                v = direction * DT * (abs(gravity) - (right if direction > 0 else left) * case.ratio_kinetic)
                captive = None
                recovered += 1
        else:
            if abs(v) > 1e-12:
                kinetic = (right if v > 0 else left) * case.ratio_kinetic
                new_v = v + DT * (gravity - copysign(kinetic, v) - v)
                if v*new_v <= 0:
                    new_v = 0.0
            elif gravity > right:
                new_v = DT * (gravity - right * case.ratio_kinetic)
            elif gravity < -left:
                new_v = DT * (gravity + left * case.ratio_kinetic)
            else:
                new_v = 0.0
            next_x = x + 0.5 * DT * (new_v + v)
            if unused_detents and direction*(next_x*1000-unused_detents[0]) >= 0:
                pin = unused_detents.pop(0)
                x = pin/1000
                if case.hard_jam or direction*gravity <= detent_accel:
                    captive, v = pin, 0.0
                    jam_events += 1
                else:
                    v = new_v
            else:
                x, v = next_x, new_v
        if x < 0 or x > SPAN_MM/1000:
            rails = True
            v = 0.0
            x = clip(x,0,SPAN_MM/1000)
        if abs(x-reference) > 0.005 or abs(v) > 0.010:
            last_outside = time_sec
        overshoot = max(overshoot, 1000*direction*(x-reference))
        max_speed = max(max_speed, abs(v)*1000)
        curve.append((time_sec,x*1000,v*1000,-degrees(command),phase))

    settled = max(0.0,last_outside+DT) if not rails and duration-last_outside >= 1.0 else None
    stop = first_lock is not None and not rails and abs(command) < 0.002
    return {
        "scenario": case.name, "method": method, "kind": case.kind,
        "fuzzy_deg_per_unit": firmware.gain_deg,
        "initial_mm": case.initial_mm, "target_mm": reference_mm,
        "static_increase_deg": round(case.static_increase_deg,3),
        "static_decrease_deg": round(case.static_decrease_deg,3),
        "detents_mm": "/".join(f"{x:.3f}" for x in case.detents_mm),
        "detent_deg": round(case.detent_deg,3),
        "hard_jam": int(case.hard_jam), "drag_factor": case.drag_factor,
        "kinetic_fraction": round(case.ratio_kinetic,3),
        "servo_tau_s": round(case.servo_tau_s,4), "period_ms": case.period_ms,
        "noise_sd_mm": round(case.noise_mm,3), "seed": case.seed,
        "detected_by_plant": jam_events, "escaped_detents": recovered,
        "first_lock_s": None if first_lock is None else round(first_lock,3),
        "stop_at_level": int(stop),
        "settling_s": None if settled is None else round(settled,3),
        "final_abs_error_mm": round(abs(x-reference)*1000,3),
        "overshoot_mm": round(overshoot,3), "peak_speed_mm_s": round(max_speed,3),
        "pulses": lib.boost_count() if method == "F" else lib.stall_count()+exact_count,
        "rail_exit": int(rails), "success": int(stop if case.kind == "stop" else settled is not None),
    },curve


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot_result(path, runs, case):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, angle) = plt.subplots(2, figsize=(9.8,6.6), layout="constrained", sharex=True)
    colors = {"F":"#737373","Launch":"#b76725","Exact":"#b33d49","Progress":"#6947a2","G":"#08786b"}
    fig.suptitle("Mô phỏng xe mắc giữa hành trình", fontsize=16)
    for method,history in runs.items():
        t,x,_,_,_ = zip(*history)
        ax.plot(t,x,label=METHODS[method],lw=2.1 if method=="G" else 1.4,color=colors[method])
    ax.axhspan(case.target_mm-5, case.target_mm+5, color="#dfefe9", zorder=-3)
    ax.axhline(case.detents_mm[0],ls=":",color="#c2622e",lw=1)
    ax.text(13.8,case.detents_mm[0]+2,f"Điểm kẹt {case.detents_mm[0]:g} mm",
            color="#864222", ha="right")
    ax.set_ylabel("Vị trí xe (mm)")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5,1.00),ncol=3,frameon=False)
    t,_,_,command,phase = zip(*runs["G"])
    angle.plot(t,command,color=colors["G"],lw=1.9,label="Góc lệnh mode G")
    angle.fill_between(t,-35,35,where=[p=="B" for p in phase],color="#f2e1a8",
                       label="Đang tăng góc để thoát kẹt",zorder=-3)
    angle.axhline(0,color="#444444",lw=.65)
    angle.set(xlim=(0,14),ylim=(-36,36),xlabel="Thời gian (s)",ylabel="Góc tay servo (°)")
    angle.legend(loc="lower center", bbox_to_anchor=(0.5,1.00),ncol=2,frameon=False)
    for a in (ax,angle):
        a.grid(axis="y",alpha=.25)
        a.spines[["top","right"]].set_visible(False)
    fig.savefig(path,dpi=160)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out",type=Path,default=HERE/"results")
    parser.add_argument("--cc",default=os.environ.get("CC","gcc"))
    parser.add_argument("--sweep",type=int,default=48)
    parser.add_argument("--gain-deg",type=float,default=10.0)
    parser.add_argument("--no-plot",action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    named = cases()
    curves = {}
    with TemporaryDirectory(prefix="beam_stall_") as tmp:
        fw = Firmware(Path(tmp),args.cc,args.gain_deg)
        a = []
        for case in named:
            for method in METHODS:
                row,history = simulate(fw,case,method)
                a.append(row)
                if case == named[0]:
                    curves[method] = history
        b = [simulate(fw,case,method)[0] for case in robustness_cases(args.sweep) for method in METHODS]
    write_csv(args.out/"scenarios.csv",a)
    if b:
        write_csv(args.out/"sweep.csv",b)
    if not args.no_plot:
        plot_result(args.out/"So_sanh_ket_giua_hanh_trinh.png",curves,named[0])
    for method in METHODS:
        n = [row for row in a if row["method"] == method]
        r = [row for row in n if row["kind"] == "recovery"]
        h = [row for row in n if row["kind"] == "stop"]
        s = [row for row in b if row["method"] == method]
        print(f"{method:8} recovery {sum(v['success'] for v in r)}/{len(r)} | "
              f"stop {sum(v['success'] for v in h)}/{len(h)} | "
              f"sweep {sum(v['success'] for v in s)}/{len(s)}")


if __name__ == "__main__":
    main()
