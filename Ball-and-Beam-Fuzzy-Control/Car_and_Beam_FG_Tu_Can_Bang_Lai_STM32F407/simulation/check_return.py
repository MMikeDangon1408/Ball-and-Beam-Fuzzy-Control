"""Exercise recovery with replayed positions and a single UART start command."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from simulate import Firmware, Trial, begin, echo_us, simulate


class Replay:
    def __init__(self, lib, mode, reference=125, initial=None):
        self.lib = lib
        self.mode = mode
        self.reference = reference
        self.tick = 70
        begin(lib, Trial("return", reference if initial is None else initial, reference), mode)

    def sample(self, position):
        self.tick += 70
        self.lib.sample_at(self.tick, 0 if position is None else echo_us(position))
        return self.phase()

    def phase(self):
        read = self.lib.stiction_phase if self.mode == "F" else self.lib.stall_phase
        return chr(read())

    def pulses(self):
        return self.lib.boost_count() if self.mode == "F" else self.lib.stall_count()

    def wait_for(self, expected, position, samples=48):
        for _ in range(samples):
            if self.sample(position) == expected:
                return
        raise AssertionError(f"{self.mode} expected {expected}, got {self.phase()}, "
                             f"x={position:g}, t={self.tick}, pulses={self.pulses()}")

    def hold(self, samples=12):
        self.wait_for("H", self.reference)
        for _ in range(samples):
            assert self.sample(self.reference) == "H"
        assert self.lib.pulse_now() == 1470

    def start_return(self, position):
        self.wait_for("B", position)
        for _ in range(3):
            assert self.sample(position) == "B"
        assert (self.lib.pulse_now() - 1470) * (position - self.reference) > 0

    def assert_started_once(self):
        assert self.lib.mode_now() == ord(self.mode)
        assert self.lib.get_rows().count(b"RUN FUZZY\r\n") == 1


def repeated_disturbances(lib, mode):
    replay = Replay(lib, mode)
    replay.hold()
    # Spend one pulse per return, beyond the previous four/three pulse budgets.
    for position in (158, 92) * 3:
        replay.start_return(position)
        replay.hold()
    assert replay.pulses() == 1
    replay.assert_started_once()


def returns_after_settling_only(lib, mode):
    replay = Replay(lib, mode)
    for position in (158, 92):
        replay.hold(samples=0)
        replay.start_return(position)
    assert replay.pulses() == 2

    replay.hold()
    # One bad echo stops the PWM correction for that sample, but does not
    # erase a previously confirmed hold. A far valid displacement still returns.
    assert replay.sample(None) == "H" and lib.pulse_now() == 1470
    replay.start_return(181)
    assert replay.pulses() == 1
    replay.assert_started_once()


def stationary_with_echo_jitter(lib):
    for initial in (83, 123):
        replay = Replay(lib, "F", reference=83, initial=initial)
        if initial == replay.reference:
            replay.hold()
        readings = (123.0, 123.1, 125.0, 121.2, 123.0, 123.2)
        ignore_samples = 6 if initial == replay.reference else 0
        speeds = []
        for i in range(48):
            phase = replay.sample(readings[i % len(readings)])
            if i >= ignore_samples:
                speeds.append(abs(lib.v_now()))
            if phase == "B":
                break
        assert speeds and max(speeds) > 0.012, "echo jitter must challenge the velocity gate"
        assert replay.phase() == "B" and replay.pulses() == 1
        replay.assert_started_once()


def lock_and_stop(lib, mode):
    replay = Replay(lib, mode)
    replay.hold()
    replay.start_return(158)
    replay.wait_for("L", 158, samples=160)
    for position in (replay.reference, 92):
        for _ in range(16):
            assert replay.sample(position) == "L" and lib.pulse_now() == 1470
    assert replay.sample(None) == "L" and lib.pulse_now() == 1470
    replay.assert_started_once()
    assert replay.sample(None) == "L" and lib.mode_now() == ord("M")
    assert b"FAULT echo/range" in lib.get_rows()


def slow_continuous_progress(lib, mode):
    replay = Replay(lib, mode)
    replay.hold()
    for i in range(92):
        assert replay.sample(160 - 0.38 * i) not in "BL"
    replay.hold()
    assert replay.pulses() == 0
    replay.assert_started_once()


def plant_disturbances(firmware, mode, displacement):
    # Same reference throughout. Release the simulated cart after displacing
    # it in both directions, letting the C firmware drive the return.
    trial = Trial("two disturbances", 125, 125,
                  displacements=((2, displacement), (12, -displacement)))
    result, trajectory = simulate(firmware, trial, mode, duration=22)
    assert not result["rail_exit"] and result["first_lock_s"] is None, result
    for end in (12, 22):
        final = [(x, v) for t, x, v, _, _ in trajectory if end-1 <= t < end]
        assert all(abs(x-125) <= 5 and abs(v) <= 10 for x, v in final), (mode, end, final[-1])
    print(f"PASS: {mode} within 5 mm after both {displacement} mm displacements "
          f"at a {firmware.gain_deg:g} deg/unit output scale")


def main():
    with TemporaryDirectory(prefix="beam_return_") as tmp:
        fw = Firmware(Path(tmp), os.environ.get("CC", "gcc"), gain_deg=40)
        lib = fw.library("G", 70)
        for mode in ("F", "G"):
            repeated_disturbances(lib, mode)
            returns_after_settling_only(lib, mode)
            lock_and_stop(lib, mode)
            slow_continuous_progress(lib, mode)
            plant_disturbances(fw, mode, displacement=8)
        stationary_with_echo_jitter(lib)
        print("PASS: six disturbances per mode, temporary hold, echo jitter/loss, "
              "slow progress, and no automatic retry after a hard lock")
    with TemporaryDirectory(prefix="beam_return_10deg_") as tmp:
        fw = Firmware(Path(tmp), os.environ.get("CC", "gcc"), gain_deg=10)
        for mode in ("F", "G"):
            plant_disturbances(fw, mode, displacement=20)


if __name__ == "__main__":
    main()
