"""
Closed-loop drive orchestration: ordering, gain loading, and safe teardown.
"""

import asyncio
import dataclasses
import json
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest
from tests.fakes import BitWordsMixin

from janus_motus.config import ExperimentConfig
from janus_motus.experiment import run_drive
from janus_motus.panda import configure_pid, run_trajectory_capture
from janus_motus.rig import AxisWiring, PidSpec, RigSpec
from janus_motus.trajectory import TrapezoidSpec

PID = PidSpec(
    block="PID1",
    rate_hz=10000.0,
    setpoint_source="PGEN1.OUT",
    feedback_source="INENC1.VAL",
    gains={"KV_I": 2.5, "KI_I": 0.0},
    capture_fields=("REAL_OUTPUT", "ERR_FULL"),
)


def _pid_spec(gains: dict[str, float]) -> PidSpec:
    return PidSpec(
        block="PID1",
        rate_hz=10000.0,
        setpoint_source="PGEN1.OUT",
        feedback_source="INENC1.VAL",
        gains=gains,
    )


RIG = RigSpec(
    name="testrig",
    panda_address="panda-test",
    sample_rate_hz=20000.0,
    axes=(
        AxisWiring("x", "INENC1.VAL", 500.0, safe_travel=6e5),
        AxisWiring("y", "INENC2.VAL", 500.0, safe_travel=6e5),
    ),
    command_source="PGEN1.OUT",
    pgen_block="PGEN1",
    clock_block="CLOCK1",
    capture_clock="CLOCK2",
    pid=PID,
)


class FakePanda(BitWordsMixin):
    """
    Records every operation; can fail mid-capture to test teardown.
    """

    def __init__(
        self, fail_capture: bool = False, scales: dict[str, str] | None = None
    ):
        self.calls: list[tuple[str, ...]] = []
        self.fail_capture = fail_capture
        # Capture SCALE is board state: it persists between runs and is what
        # the HDF writer multiplies each captured value by.
        self.scales: dict[str, str] = dict(scales or {})

    async def put(self, field: str, value: str | list[str]) -> None:
        rendered = value if isinstance(value, str) else f"table[{len(value)}]"
        self.calls.append(("put", field, rendered))
        if field.endswith(".SCALE") and isinstance(value, str):
            self.scales[field.removesuffix(".SCALE")] = value

    async def get(self, field: str) -> str:
        self.calls.append(("get", field))
        if field.endswith(".SCALE"):
            return self.scales.get(field.removesuffix(".SCALE"), "1")
        return "readback"

    def scale(self, field: str) -> float:
        return float(self.scales.get(field, "1"))

    async def disarm(self) -> None:
        self.calls.append(("disarm",))

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        self.touch(file_path)
        await start()
        self.calls.append(("capture", file_path))
        if self.fail_capture:
            raise RuntimeError("capture failed")

        return [file_path]

    def index(self, call: tuple[str, ...]) -> int:
        return self.calls.index(call)


def test_the_loop_period_is_derived_from_the_rate():
    gains = PID.all_gains()

    assert gains["PID_PERIOD_I"] == 12500.0  # 125 MHz / 10 kHz


def test_dt_registers_are_not_derived():
    # This image folds dt into the gains and runs both registers at 1, so
    # deriving 1/rate here would rescale the whole loop.
    spec = _pid_spec({"DT_I": 1.0, "DT_INV_I": 1.0})

    assert spec.all_gains()["DT_I"] == 1.0
    assert spec.all_gains()["DT_INV_I"] == 1.0


def test_a_rig_file_cannot_override_a_derived_gain():
    with pytest.raises(ValueError, match="derives from rate_hz"):
        _pid_spec({"PID_PERIOD_I": 999.0})


def test_a_gain_past_the_register_range_is_refused():
    # KP_I is (7, 25) fixed point, so it tops out just under 64.
    with pytest.raises(ValueError, match="outside the device range"):
        _pid_spec({"KP_I": 100.0})

    # KAFF_I is (12, 20), so 100 is comfortably inside its range.
    assert _pid_spec({"KAFF_I": 100.0}).gains["KAFF_I"] == 100.0


def test_a_gain_below_the_register_resolution_is_refused():
    with pytest.raises(ValueError, match="quantise to zero"):
        _pid_spec({"KP_I": 1e-9})  # KP_I resolution is 2**-25, ~3e-8


def test_the_live_gain_set_is_representable():
    # The tuned deltabot values, as loaded by a real drive run.
    spec = _pid_spec(
        {
            "KP_I": 0.004,
            "KV_I": 0.9,
            "KI_I": 0.0002,
            "KD_I": 0.0,
            "KVFF_I": 3.7,
            "KAFF_I": 100.0,
            "KPFF0_I": 0.0,
            "KPFF1_I": 0.00196,
            "K_TOT_I": 1.0,
        }
    )

    assert spec.all_gains()["KP_I"] == 0.004


def test_configure_pid_routes_and_loads_while_held_in_reset():
    panda = FakePanda()
    asyncio.run(configure_pid(panda, PID))
    c = panda.calls

    assert c[0] == ("put", "PID1.INIT", "ONE")
    assert ("put", "PID1.SETPOINT", "PGEN1.OUT") in c
    assert ("put", "PID1.REAL_INPUT", "INENC1.VAL") in c
    assert ("put", "PID1.KV_I", "2.5") in c
    assert ("put", "PID1.PID_PERIOD_I", "12500") in c
    # Every mux and gain is written before the loop could ever be released.
    assert all(call != ("put", "PID1.INIT", "ZERO") for call in c)


def test_drive_arms_before_releasing_the_loop():
    panda = FakePanda()
    files, gains = asyncio.run(
        run_trajectory_capture(panda, RIG, ["0", "-1", "0"], "x.h5")
    )

    assert files == ["x.h5"]
    assert gains["KV_I"] == "readback"
    c = panda.calls

    assert ("put", "PGEN1.TABLE", "table[3]") in c
    # The trajectory and the loop are both released only after PCAP is armed,
    # or the run's opening samples are lost.
    assert panda.index(("arm",)) < panda.index(("put", "PGEN1.ENABLE", "ONE"))
    assert panda.index(("arm",)) < panda.index(("put", "PID1.INIT", "ZERO"))


def test_drive_captures_the_loop_signals_and_every_encoder():
    panda = FakePanda()
    asyncio.run(run_trajectory_capture(panda, RIG, ["0"], "x.h5"))
    c = panda.calls

    for field in (
        "INENC1.VAL",
        "INENC2.VAL",
        "PGEN1.OUT",
        "PID1.REAL_OUTPUT",
        "PID1.ERR_FULL",  # this rig lists it; the deltabot image does not
        "PCAP.TS_START",
    ):
        assert ("put", f"{field}.CAPTURE", "Value") in c


def test_pgen_runs_at_the_loop_rate_and_pcap_at_the_capture_rate():
    panda = FakePanda()
    asyncio.run(run_trajectory_capture(panda, RIG, ["0"], "x.h5"))
    c = panda.calls

    # 10 kHz loop -> 100 us; 20 kHz capture -> 50 us.
    assert ("put", "CLOCK1.PERIOD", "100") in c
    assert ("put", "CLOCK2.PERIOD", "50") in c
    assert ("put", "PCAP.TRIG", "CLOCK2.OUT") in c
    assert ("put", "PGEN1.TRIG", "CLOCK1.OUT") in c
    # Gating on ACTIVE frames the run; triggering on it would give one sample.
    assert ("put", "PCAP.ENABLE", "PGEN1.ACTIVE") in c


def test_the_loop_is_held_in_reset_even_when_the_capture_fails():
    panda = FakePanda(fail_capture=True)
    with pytest.raises(RuntimeError, match="capture failed"):
        asyncio.run(run_trajectory_capture(panda, RIG, ["0", "1"], "x.h5"))

    c = panda.calls
    assert c[-5:] == [
        ("put", "PGEN1.ENABLE", "ZERO"),
        ("put", "PID1.INIT", "ONE"),
        # The capture SCALE goes back too, whatever happened to the run.
        ("put", "INENC1.VAL.SCALE", "1"),
        ("put", "INENC2.VAL.SCALE", "1"),
        ("disarm",),
    ]


def test_a_rig_without_a_pid_section_refuses_a_drive_run():
    rig = RigSpec(
        name="open-loop-only",
        panda_address="panda-test",
        sample_rate_hz=20000.0,
        axes=(AxisWiring("x", "INENC1.VAL", 500.0),),
        command_source="PGEN1.OUT",
        pgen_block="PGEN1",
        clock_block="CLOCK1",
    )

    with pytest.raises(ValueError, match="no \\[pid\\] section"):
        asyncio.run(run_trajectory_capture(FakePanda(), rig, ["0"], "x.h5"))


def drive_config(tmp_path: Path) -> ExperimentConfig:
    return ExperimentConfig(
        name="unit",
        rig=RIG,
        axes=("x",),
        out_dir=tmp_path,
        trajectory=TrapezoidSpec(
            duration=0.1,
            zero_pad=0.02,
            slope=0.01,
            amplitude=1000.0,
            smoothing=0.0,
        ),
    )


def test_dry_run_writes_the_record_without_hardware(tmp_path: Path):
    config = drive_config(tmp_path)
    written = asyncio.run(run_drive(config, dry_run=True))

    record = config.latest_run_dir()
    assert (record / "x_trajectory_preview.svg").exists()
    assert (record / "x_trajectory.npy").exists()
    assert all(p.exists() for p in written)

    manifest = json.loads((record / "manifest.json").read_text())
    assert manifest["mode"] == "drive"
    assert manifest["pid"]["rate_hz"] == 10000.0
    # The record states the gains the run would load, derived ones included.
    assert manifest["pid"]["gains"]["PID_PERIOD_I"] == 12500.0
    assert manifest["axes"]["x"]["setpoint_rate_hz"] == 10000.0


def test_a_config_without_a_trajectory_refuses_a_drive_run(tmp_path: Path):
    config = ExperimentConfig(name="unit", rig=RIG, axes=("x",), out_dir=tmp_path)

    with pytest.raises(ValueError, match="no 'trajectory' section"):
        asyncio.run(run_drive(config, dry_run=True))


class CapturingPanda(FakePanda):
    """
    A FakePanda that also writes the HDF5 a real capture would produce.
    """

    def __init__(self, record: Path, lag: float = 7.0):
        super().__init__()
        self.record = record
        self.lag = lag

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        files = await super().capture(file_path, start)
        n = 2001
        with h5py.File(file_path, "w") as f:
            sp = np.linspace(0.0, -1000.0, n)
            f["PGEN1.OUT.Value"] = sp
            # As the rig does it: a perfect follow moves 3.906 encoder counts
            # per setpoint unit, and the writer applies the field's SCALE.
            counts = sp / 0.256 + self.lag
            f["INENC1.VAL.Value"] = counts * self.scale("INENC1.VAL")
            f["PCAP.TS_START.Value"] = np.arange(n, dtype=np.float64) / 20000.0

        return files


def test_a_full_drive_run_measures_the_following_error(tmp_path: Path):
    config = drive_config(tmp_path)
    panda = CapturingPanda(tmp_path, lag=7.0)

    written = asyncio.run(run_drive(config, panda=panda))
    record = config.latest_run_dir()

    assert (record / "x_following.svg").exists()
    assert (record / "report.md").exists()
    assert all(p.exists() for p in written)

    report = (record / "report.md").read_text()
    # A constant 7-count lag is 7 encoder counts of following error, and the
    # scales check out against what the stage did.
    assert "(7.0 encoder counts)" in report
    assert "Scale check: stage moved 3.9062 encoder counts" in report
    assert "WARNING" not in report
    assert "PID1 at 10000 Hz" in report


def _clock_width(panda: FakePanda, block: str) -> str:
    puts = [c for c in panda.calls if c[:2] == ("put", f"{block}.WIDTH")]
    return puts[-1][2]


def test_a_ticked_loop_gets_one_pulse_per_period(tmp_path: Path):
    # The rewrite's TICK is level-sensitive: on a 50% clock it ran many ticks
    # per period and lost its velocity and feedforward (2026-12-08).
    servo = dataclasses.replace(
        PID,
        block="SERVO_PID1",
        kind="servo",
        tick_source="CLOCK1.OUT",
        gains={k: v for k, v in PID.gains.items() if k != "K_TOT_I"},
    )
    rig = dataclasses.replace(RIG, pid=servo)
    panda = FakePanda()
    asyncio.run(run_trajectory_capture(panda, rig, ["0"], str(tmp_path / "x.h5")))
    assert ("put", "SERVO_PID1.TICK", "CLOCK1.OUT") in panda.calls
    assert _clock_width(panda, "CLOCK1") == "0.008"  # one 125 MHz cycle
    assert _clock_width(panda, "CLOCK2") == "25"  # the capture clock: 50%


def test_brett_pid_keeps_a_half_duty_clock(tmp_path: Path):
    panda = FakePanda()
    asyncio.run(run_trajectory_capture(panda, RIG, ["0"], str(tmp_path / "x.h5")))
    assert _clock_width(panda, "CLOCK1") == "50"  # 10 kHz, half its period


def _ck3m_reader(closed: int):  # type: ignore[no-untyped-def]
    from janus_motus.ck3m import Ck3mValue

    async def read(_spec, names):  # type: ignore[no-untyped-def]
        values = {"Gate3[0].PhaseFreq": "20000", "Gate3[0].ServoClockDiv": "0"}
        out = []
        for n in names:
            if n.endswith((".ClosedLoop", ".AmpEna")):
                out.append(Ck3mValue(n, str(closed)))
            elif n.endswith(".Servo.Kp"):
                out.append(Ck3mValue(n, "1"))
            else:
                out.append(Ck3mValue(n, values.get(n, "0")))
        return out

    return read


def test_a_drive_with_its_motor_killed_drives_nothing(tmp_path: Path):
    from janus_motus.ck3m import Ck3mSpec
    from janus_motus.profile import PreflightError

    spec = Ck3mSpec(name="c", host="h", motors=(1, 2), axis_motors={"x": 1, "y": 2})
    config = dataclasses.replace(drive_config(tmp_path), ck3m=spec)
    panda = FakePanda()
    with pytest.raises(PreflightError, match=r"Motor\[1\] \(x\) is not running"):
        asyncio.run(run_drive(config, panda=panda, read_ck3m=_ck3m_reader(0)))
    assert panda.calls == []
    assert not list(tmp_path.rglob("manifest.json"))  # no run directory either


def test_drive_arm_runs_before_the_check(tmp_path: Path):
    from janus_motus.ck3m import Ck3mSpec
    from janus_motus.profile import PreflightError

    spec = Ck3mSpec(name="c", host="h", motors=(1,), axis_motors={"x": 1})
    config = dataclasses.replace(drive_config(tmp_path), ck3m=spec)
    asked: list[tuple[str, ...]] = []

    async def refuse(axes):  # type: ignore[no-untyped-def]
        asked.append(tuple(axes))
        return [], ["OUTENC1.VAL reads PGEN1.OUT (500): set it to ZERO"]

    with pytest.raises(PreflightError, match="set it to ZERO"):
        asyncio.run(run_drive(config, panda=FakePanda(), arm=refuse))
    assert asked == [("x",)]
