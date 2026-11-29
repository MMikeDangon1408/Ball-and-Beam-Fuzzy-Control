"""Compare firmware controllers on a cart with static and kinetic friction.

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
    "PD": "PD",
    "F10": "Fuzzy gốc",
    "F40": "Fuzzy tăng gain góc",
    "Floor": "Giữ góc lớn tới điểm đặt",
    "Slow": "Bù ngắn, hạ góc chậm",
    "Boost": "Bù theo trạng thái",
}

@dataclass(frozen=True)
class Trial:
    name: str
    initial_mm: float
    target_mm: float = 250.0 * 2 / 3
    static_increase_deg: float = 20.0
    static_decrease_deg: float = 24.0
    estimated_increase_deg: float = 20.0
    estimated_decrease_deg: float = 24.0
    ratio_kinetic: float = 0.55
    servo_tau_s: float = 0.080
    noise_mm: float = 0.25
    period_ms: int = 70
    seed: int = 17


def cases():
    ordinary = Trial("Log, x=154 mm", 154.0)
    r = ordinary.target_mm
    return [
        ordinary,
        replace(ordinary, name="Sai số ngược chiều 13 mm", initial_mm=r + 13),
        replace(ordinary, name="Sai số +7 mm", initial_mm=r - 7),
        replace(ordinary, name="Sai số -7 mm", initial_mm=r + 7),
        replace(ordinary, name="Đã trong vùng 3 mm", initial_mm=r - 3),
        replace(ordinary, name="Sai số +30 mm", initial_mm=r - 30),
        replace(ordinary, name="Ma sát động thấp, chiều tăng x", ratio_kinetic=0.35),
        replace(ordinary, name="Ma sát động thấp, chiều giảm x", ratio_kinetic=0.35, initial_mm=r+13),
        replace(ordinary, name="Servo chậm", servo_tau_s=0.14),
        replace(ordinary, name="Nhiễu vị trí lớn", noise_mm=0.80),
        replace(ordinary, name="Chu kỳ đo 100 ms", period_ms=100),
        replace(ordinary, name="Ngưỡng 32°", static_increase_deg=32.0, estimated_increase_deg=32.0),
        replace(ordinary, name="Đo ngưỡng thấp hơn thực 3°", static_increase_deg=23.0),
        replace(ordinary, name="Ngưỡng đúng biên 35°", static_increase_deg=35.0, estimated_increase_deg=35.0),
    ]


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
    def __init__(self, build_dir, compiler):
        self.build_dir = build_dir
        self.compiler = compiler
        self.cache = {}

    def library(self, mode, period_ms, estimated_right=0.0, estimated_left=0.0):
        gain = 40 if mode == "F40" else 10
        release = 0.87 if mode == "Slow" else 7.5
        key = (gain, period_ms, estimated_right, estimated_left, release)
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
            "BB_DIRECT_RAD_SCALE": c_float_literal(-radians(gain)),
            "BB_PING_PERIOD_MS": str(period_ms) + "U",
            "BB_STICTION_NEG_DEG": c_float_literal(estimated_right),
            "BB_STICTION_POS_DEG": c_float_literal(estimated_left),
            "BB_STICTION_RELEASE_RAD_S": c_float_literal(release),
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
    lib.send_key(b"P" if method == "PD" else b"F")
    assert chr(lib.mode_now()) == ("P" if method == "PD" else "F")
    return lib.ref_now()


def simulate(firmware, case, method, duration=10.0):
    assist = method in ("Boost", "Slow")
    lib = firmware.library(method, case.period_ms,
                           case.estimated_increase_deg if assist else 0.0,
                           case.estimated_decrease_deg if assist else 0.0)
    reference_mm = begin(lib, case, method)
    steps_per_sample = round(case.period_ms / 1000 / DT)
    assert abs(steps_per_sample * DT - case.period_ms / 1000) < 1e-12
    rng = Random(case.seed)
    static_right = 9.8 * sin(LINKAGE * radians(case.static_increase_deg))
    static_left = 9.8 * sin(LINKAGE * radians(case.static_decrease_deg))
    x = case.initial_mm / 1000
    v = theta = command = floor_angle = 0.0
    rails = False
    first_motion = None
    last_outside = -DT
    max_speed = overshoot = 0.0
    xref = reference_mm / 1000
    direction = copysign(1, reference_mm - case.initial_mm)
    curve = []
    for i in range(round(duration / DT) + 1):
        time_sec = i * DT
        if i % steps_per_sample == 0:
            tick = (2 + i // steps_per_sample) * case.period_ms
            lib.sample_at(tick, echo_us(x * 1000 + rng.gauss(0, case.noise_mm)))
            pulse = lib.pulse_now()
            if method == "Floor":
                pos = lib.pos_now()
                err = reference_mm - pos
                desired = -lib.requested_theta()
                # Comparator for the user's original idea: enforce a high tilt
                # up to equality of the displayed positions in the near region.
                if round(pos) != round(reference_mm) and abs(err) <= 45.0:
                    limit = case.estimated_increase_deg if err > 0 else case.estimated_decrease_deg
                    desired = copysign(max(abs(desired), radians(limit + 1.2)), err)
                desired = clip(desired, -HORN_MAX, HORN_MAX)
                step = 0.87 * case.period_ms / 1000
                floor_angle += clip(desired - floor_angle, -step, step)
                pulse = lib.pulse_for_theta(-floor_angle)
            command = movement_theta(pulse)
            phase = chr(lib.stiction_phase())

        # Servo responds to the rounded PWM with lag and a physical slew cap.
        theta += DT * clip((command - theta) / case.servo_tau_s, -radians(240), radians(240))
        gravity = 9.8 * sin(LINKAGE * theta)
        if abs(v) > 1e-12:
            kinetic = (static_right if v > 0 else static_left) * case.ratio_kinetic
            new_v = v + DT * (gravity - copysign(kinetic, v) - v)
            if v * new_v <= 0:
                new_v = 0.0
        elif gravity > static_right:
            new_v = DT * (gravity - static_right * case.ratio_kinetic)
        elif gravity < -static_left:
            new_v = DT * (gravity + static_left * case.ratio_kinetic)
        else:
            new_v = 0.0
        x += 0.5 * DT * (new_v + v)
        v = new_v
        if x < 0 or x > SPAN_MM / 1000:
            rails = True
            v = 0.0
            x = clip(x, 0, SPAN_MM / 1000)
        if first_motion is None and abs(x * 1000 - case.initial_mm) >= 1:
            first_motion = time_sec
        if abs(x - xref) > 0.005 or abs(v) > 0.010:
            last_outside = time_sec
        overshoot = max(overshoot, 1000 * direction * (x - xref))
        max_speed = max(max_speed, abs(v) * 1000)
        curve.append((time_sec, x * 1000, v * 1000, -degrees(command), -degrees(theta), phase))

    settled_at = max(0.0, last_outside + DT) if not rails and duration - last_outside >= 1.0 else None
    result = {
        "scenario": case.name,
        "method": method,
        "initial_mm": round(case.initial_mm, 3),
        "reference_mm": round(reference_mm, 3),
        "static_increase_deg": round(case.static_increase_deg, 3),
        "static_decrease_deg": round(case.static_decrease_deg, 3),
        "estimated_increase_deg": case.estimated_increase_deg,
        "estimated_decrease_deg": case.estimated_decrease_deg,
        "kinetic_fraction": round(case.ratio_kinetic, 3),
        "servo_tau_s": round(case.servo_tau_s, 4),
        "position_noise_sd_mm": round(case.noise_mm, 3),
        "period_ms": case.period_ms,
        "noise_seed": case.seed,
        "first_motion_s": None if first_motion is None else round(first_motion, 3),
        "settling_s": None if settled_at is None else round(settled_at, 3),
        "final_abs_error_mm": round(abs(x - xref) * 1000, 3),
        "overshoot_mm": round(overshoot, 3),
        "peak_speed_mm_s": round(max_speed, 3),
        "boosts": lib.boost_count(),
        "final_phase": phase,
        "rail_exit": int(rails),
        "success": int(settled_at is not None),
    }
    return result, curve


def robustness_cases(count):
    rng = Random(261)
    for i in range(count):
        sign = -1 if i % 2 else 1
        e = rng.uniform(7, 27) * sign
        target = 125.0
        yield Trial(
            f"Sweep {i+1:02}", target - e, target_mm=target,
            static_increase_deg=20 + rng.uniform(-1.0, 1.4),
            static_decrease_deg=24 + rng.uniform(-1.0, 1.4),
            ratio_kinetic=rng.uniform(0.35, 0.75), servo_tau_s=rng.uniform(0.055, 0.130),
            noise_mm=rng.uniform(0.10, 0.65), seed=9002+i,
        )


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot_result(path, curves, target):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10})
    styles = {
        "PD": ("#777979", "--"),
        "F40": ("#704fa1", ":"),
        "Floor": ("#c34a37", "-"),
        "Slow": ("#bb7b21", "-."),
        "Boost": ("#12746c", "-"),
    }
    fig, (ax, zoom) = plt.subplots(2, figsize=(10.2, 7.5), layout="constrained")
    fig.suptitle("Mô phỏng xe từ x = 154 mm đến r ≈ 167 mm", fontsize=16)
    for method, (color, style) in styles.items():
        time, position, _, _, _, _ = zip(*curves[method])
        ax.plot(time, position, color=color, lw=2 if method == "Boost" else 1.4,
                ls=style, label=METHODS[method])
    ax.axhspan(target-5, target+5, color="#d8ebe5", alpha=.65, zorder=-4)
    ax.axhline(target, color="#2d4b46", lw=.9, ls="--")
    ax.set(xlim=(0, 4.5), xlabel="Thời gian (s)", ylabel="Vị trí xe (mm)")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=3, frameon=False)
    t, x, v, cmd, actual, phase = zip(*curves["Boost"])
    zoom.plot(t, cmd, color="#12746c", lw=1.9, label="Góc lệnh")
    zoom.plot(t, actual, color="#777979", lw=1.4, ls="--", label="Góc servo trong mô hình")
    zoom.fill_between(t, -30, 17, where=[p == "B" for p in phase], color="#ead9a0",
                      alpha=.55, label="Thời gian bù ma sát", zorder=-3)
    zoom.axhline(0, color="#444444", lw=.7)
    zoom.set(xlim=(0, 2.7), ylim=(-30, 17), xlabel="Thời gian (s)", ylabel="Góc tay servo (°)")
    zoom.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=3, frameon=False)
    for a in (ax, zoom):
        a.grid(axis="y", color="#dddddd", lw=.65)
        a.spines[["top", "right"]].set_visible(False)
    fig.savefig(path, dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=HERE / "results")
    parser.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    parser.add_argument("--sweep", type=int, default=64)
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    curves = {}
    with TemporaryDirectory(prefix="beam_stiction_") as temp:
        fw = Firmware(Path(temp), args.cc)
        named = []
        for case in cases():
            for method in METHODS:
                metrics, history = simulate(fw, case, method)
                named.append(metrics)
                if case.name.startswith("Log"):
                    curves[method] = history
        write_csv(args.out / "scenarios.csv", named)
        if args.sweep > 0:
            sweep = [simulate(fw, case, method)[0] for case in robustness_cases(args.sweep) for method in METHODS]
            write_csv(args.out / "sweep.csv", sweep)
        else:
            sweep = []
    if not args.no_plot:
        plot_result(args.out / "So_sanh_bu_ma_sat.png", curves, 250.0 * 2 / 3)
    for method in METHODS:
        n = [row for row in named if row["method"] == method]
        s = [row for row in sweep if row["method"] == method]
        print(f"{method:6} named {sum(row['success'] for row in n)}/{len(n)} | "
              f"sweep {sum(row['success'] for row in s)}/{len(s)} | "
              f"rail sweep {sum(row['rail_exit'] for row in s)}")


if __name__ == "__main__":
    main()
