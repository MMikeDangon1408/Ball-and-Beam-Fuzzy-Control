"""Regression tests for the firmware's UART, modes, and compensation."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os

from simulate import Firmware, Trial, begin, echo_us


def key_string(lib, command):
    for char in command:
        lib.send_key(char.encode("ascii"))


def phase(lib):
    return chr(lib.stiction_phase())


def main():
    with TemporaryDirectory(prefix="beam_stiction_tests_") as tmp:
        fw = Firmware(Path(tmp), os.environ.get("CC", "gcc"))
        off = fw.library("F10", 70)
        on = fw.library("Boost", 70, 20, 24)
        case = Trial("bench", 154)

        for irq in (0, 1):
            on.reset_test(irq)
            on.send_key(b"F")
            assert chr(on.mode_now()) == "I"
            on.send_key(b"N")
            assert on.pulse_now() == 1470
            on.sample_at(70, echo_us(154))
            key_string(on, "3F")
            assert b"STICTION ON" in on.get_rows()
            for tick in range(140, 911, 70):
                on.sample_at(tick, echo_us(154))
            assert phase(on) == "B" and on.pulse_now() < 1428
            key_string(on, "R140;")
            on.sample_at(980, echo_us(154))
            assert on.boost_count() == 0 and phase(on) == "W"
            assert on.pulse_now() > 1450  # release the old large command
            assert b"SET r_mm=140" in on.get_rows()
            on.send_key(b"S")
            assert chr(on.mode_now()) == "M" and on.pulse_now() == 1470
            on.send_key(b"X")
            assert chr(on.mode_now()) == "I" and on.pulse_now() == 0

        # P output remains sample-for-sample where the compensator is present.
        for lib in (off, on):
            begin(lib, case, "PD")
        for i, x in enumerate([154, 153.5, 155, 160, 164, 169, 167, 161]):
            for lib in (off, on):
                lib.sample_at(140 + i * 70, echo_us(x))
            assert off.pulse_now() == on.pulse_now()

        # With default breakout thresholds, F produces ordinary FIS output.
        begin(off, case, "F10")
        for tick in range(140, 1191, 70):
            off.sample_at(tick, echo_us(154))
        assert phase(off) == "-" and off.boost_count() == 0
        assert 1440 < off.pulse_now() < 1470
        assert b"STICTION OFF" in off.get_rows()

        # Inside the holding band a small displacement does not start a pulse.
        begin(on, Trial("in goal", 164), "Boost")
        on.sample_at(140, echo_us(164))
        assert phase(on) == "H" and on.pulse_now() == 1470
        on.sample_at(210, echo_us(161))
        assert phase(on) == "H"
        for tick in range(280, 1331, 70):
            on.sample_at(tick, echo_us(155))
        assert phase(on) == "B" and on.boost_count() == 1
        on.sample_at(1400, 0)
        assert on.pulse_now() == 1470 and phase(on) == "T"
        assert on.boost_count() == 1
        on.sample_at(1470, 0)
        assert chr(on.mode_now()) == "M" and on.pulse_now() == 1470
        assert b"FAULT echo/range" in on.get_rows()

        # Stationary throughout: the retry scheme levels the beam and locks.
        begin(on, case, "Boost")
        for tick in range(140, 7010, 70):
            on.sample_at(tick, echo_us(154))
            assert 1060 <= on.pulse_now() <= 1920
        assert phase(on) == "L" and on.pulse_now() == 1470
        assert on.boost_count() == 3
        assert b"stc=L" in on.get_rows()
        key_string(on, "R157;")
        on.sample_at(7070, echo_us(154))
        assert phase(on) == "H" and on.boost_count() == 0

        # Both signs produce the expected PWM, with only one configured direction.
        right = fw.library("Boost", 70, 20, 0)
        begin(right, case, "Boost")
        for tick in range(140, 911, 70):
            right.sample_at(tick, echo_us(154))
        assert phase(right) == "B" and right.pulse_now() < 1428
        begin(right, Trial("other side", 179), "Boost")
        for tick in range(140, 1191, 70):
            right.sample_at(tick, echo_us(179))
        assert phase(right) == "T" and right.boost_count() == 0

        begin(on, Trial("other side", 179), "Boost")
        for tick in range(140, 911, 70):
            on.sample_at(tick, echo_us(179))
        assert phase(on) == "B" and on.pulse_now() > 1500

        # At the calibrated boundary of the horn and near a physical rail end.
        capped = fw.library("Boost", 70, 35, 24)
        begin(capped, case, "Boost")
        for tick in range(140, 980, 70):
            capped.sample_at(tick, echo_us(154))
        assert phase(capped) == "L" and capped.boost_count() == 0
        begin(on, Trial("rail A", 16, target_mm=27), "Boost")
        for tick in range(140, 1191, 70):
            on.sample_at(tick, echo_us(16))
        assert phase(on) == "T" and on.boost_count() == 0

        print("PASS: poll/IRQ, P equivalence, plain F, hysteresis, reversal, "
              "both directions, partial calibration, rail and angle bounds, "
              "timeout, fresh-reference reset, missing echo, S and X.")


if __name__ == "__main__":
    main()
