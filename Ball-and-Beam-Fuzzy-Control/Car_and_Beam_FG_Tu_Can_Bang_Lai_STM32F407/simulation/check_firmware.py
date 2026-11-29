"""Check G mode's commands, monitoring and exit conditions against the C code."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from simulate import Firmware, Trial, begin, echo_us


def cmd(lib, string):
    for ch in string:
        lib.send_key(ch.encode("ascii"))


def phase(lib):
    return chr(lib.stall_phase())


def main():
    with TemporaryDirectory(prefix="stall_test_") as t:
        fw = Firmware(Path(t), os.environ.get("CC", "gcc"))
        lib = fw.library("G", 70)
        trial = Trial("test", 66, 169)
        begin(lib, trial, "G")
        for tick in range(140, 771, 70):
            lib.sample_at(tick, echo_us(66 + (0.17 if tick % 140 else -0.17)))
        assert lib.stall_count() == 1 and phase(lib) == "B" and lib.pulse_now() < 1428

        # Inject observed motion, then a fixed mid-rail position. Wait the full
        # progress window before the second, correctly signed pulse.
        for i, x in enumerate((70, 77, 86, 94, 105)):
            lib.sample_at(840 + 70*i, echo_us(x))
        for tick in range(1190, 1751, 70):
            lib.sample_at(tick, echo_us(105))
            assert lib.stall_count() == 1
        for tick in range(1820, 2941, 70):
            lib.sample_at(tick, echo_us(105))
        assert lib.stall_count() == 2 and phase(lib) == "B" and lib.pulse_now() < 1470
        assert b"RUN G STALL RECOVERY" in lib.get_rows() and b"G stl=" in lib.get_rows()

        # Setpoint change should shed the old high request before acquiring again.
        cmd(lib, "R97;")
        lib.sample_at(3010, echo_us(105))
        assert lib.stall_count() == 0 and phase(lib) == "T" and lib.pulse_now() > 1460
        for tick in range(3080, 3641, 70):
            lib.sample_at(tick, echo_us(105))
        assert phase(lib) == "B" and lib.pulse_now() > 1470
        lib.sample_at(3710, 0)
        assert lib.pulse_now() == 1470 and lib.stall_count() == 1
        lib.sample_at(3780, 0)
        assert chr(lib.mode_now()) == "M" and b"FAULT echo/range" in lib.get_rows()

        # Genuine progress below the quiet-speed threshold should not boost.
        begin(lib, trial, "G")
        lib.sample_at(140, echo_us(70))
        for i in range(1, 81):
            lib.sample_at(140+i*70, echo_us(70+i*0.39))
            assert lib.stall_count() == 0

        # A fixed cart leads to three escalating attempts, immediate neutral and lock.
        begin(lib, trial, "G")
        for tick in range(140, 12601, 70):
            lib.sample_at(tick, echo_us(66))
            assert 1060 <= lib.pulse_now() <= 1920
        assert phase(lib) == "L" and chr(lib.stall_reason()) == "J"
        assert lib.pulse_now() == 1470 and lib.stall_count() == 3
        assert b"reason=J" in lib.get_rows()

        cmd(lib, "R241;")
        lib.sample_at(12670, echo_us(66))
        assert phase(lib) == "L" and chr(lib.stall_reason()) == "E"
        assert lib.pulse_now() == 1470 and lib.stall_count() == 0

        # An inside target enters hold without a pulse.
        cmd(lib, "R68;")
        for tick in (12740, 12810):
            lib.sample_at(tick, echo_us(66))
        assert phase(lib) == "H" and lib.pulse_now() == 1470
        lib.send_key(b"S")
        assert chr(lib.mode_now()) == "M" and lib.pulse_now() == 1470
        lib.send_key(b"X")
        assert chr(lib.mode_now()) == "I" and lib.pulse_now() == 0

        # A cap below the measured threshold inhibits a push in that direction.
        high = fw.library("G", 70, 35, 24)
        begin(high, trial, "G")
        for tick in range(140, 1121, 70):
            high.sample_at(tick, echo_us(66))
        assert phase(high) == "L" and chr(high.stall_reason()) == "A"
        assert high.pulse_now() == 1470 and high.stall_count() == 0

        # Legacy F is still callable and keeps the old near-error pulses.
        begin(lib, Trial("near", 154, 167), "F")
        for tick in range(140, 771, 70):
            lib.sample_at(tick, echo_us(154))
        assert chr(lib.mode_now()) == "F" and chr(lib.stiction_phase()) == "B"
        assert b"STICTION ON" in lib.get_rows()

        off = fw.library("G", 70, 0, 0)
        off.reset_test(1)
        off.sample_at(70, echo_us(80))
        off.send_key(b"G")
        assert chr(off.mode_now()) == "I" and b"G needs measured" in off.get_rows()

        print("PASS: launch, recovery after motion, slow progress, two PWM signs, "
              "move budget, setpoint change, rail/cap interlocks, echo, S/X and F.")


if __name__ == "__main__":
    main()
