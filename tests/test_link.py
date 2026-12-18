"""
Feedback-link monitoring: arming bit words, decoding them by name, and
reporting encoder dropouts and controller read gaps.
"""

import asyncio
import json
from pathlib import Path

import h5py
import numpy as np
import pytest
from tests.fakes import BITS0
from tests.test_drive import RIG, FakePanda

from janus_motus.following import (
    ClockActivity,
    LinkHealth,
    describe_link,
    injection_response,
    load_bits,
    stamp_bit_names,
)
from janus_motus.panda import Panda, arm_bit_words, link_bits, run_trajectory_capture

FS = 20000.0


def test_link_bits_cover_every_encoder_and_output():
    # RIG in test_drive has two axes and no encoder_out, so CONN only.
    assert link_bits(RIG) == ("INENC1.CONN", "INENC2.CONN")


def test_arming_captures_only_the_words_carrying_link_bits():
    panda = FakePanda()
    words = asyncio.run(arm_bit_words(panda, ("INENC1.CONN", "OUTENC1.CLK")))

    assert list(words) == [0]
    assert words[0][24] == "INENC1.CONN"
    assert ("put", "PCAP.BITS0.CAPTURE", "Value") in panda.calls
    assert ("put", "PCAP.BITS1.CAPTURE", "Value") not in panda.calls


def test_a_bit_the_image_does_not_have_is_refused():
    with pytest.raises(ValueError, match="INENC9.CONN"):
        asyncio.run(arm_bit_words(FakePanda(), ("INENC9.CONN",)))


def test_a_drive_run_records_its_link_bits_by_name():
    asyncio.run(run_trajectory_capture(FakePanda(), RIG, ["0"], "x.h5"))

    with h5py.File("x.h5", "r") as f:
        names: list[str] = json.loads(str(f.attrs["pcap_bits0_names"]))  # type: ignore[arg-type]
    assert names == BITS0


def _capture(path: Path, conn: np.ndarray, clk: np.ndarray | None = None) -> None:
    # Pack CONN into bit 24 and CLK into bit 28, as the board does, with an
    # arming row in front like a real PCAP capture.
    word = conn.astype(np.int64) << 24
    if clk is not None:
        word |= clk.astype(np.int64) << 28
    word |= 1 << 31  # bit 31 set makes the int32 negative; decoding must cope
    word = np.concatenate([[0], word]).astype(np.int64)
    word = np.where(word >= 2**31, word - 2**32, word).astype(np.int32)
    with h5py.File(path, "w") as f:
        f["PCAP.BITS0.Value"] = word
    stamp_bit_names(str(path), {0: BITS0})


def test_bits_are_decoded_by_name_including_a_set_sign_bit(tmp_path: Path):
    conn = np.array([1, 1, 0, 0, 1])
    _capture(tmp_path / "c.h5", conn, clk=np.array([0, 1, 1, 0, 1]))
    bits = load_bits(str(tmp_path / "c.h5"))

    assert list(bits["INENC1.CONN"]) == [1, 1, 0, 0, 1]
    assert list(bits["OUTENC1.CLK"]) == [0, 1, 1, 0, 1]
    assert list(bits["SPARE31"]) == [1, 1, 1, 1, 1]


def test_a_capture_without_bit_words_decodes_to_nothing(tmp_path: Path):
    with h5py.File(tmp_path / "old.h5", "w") as f:
        f["INENC1.VAL.Value"] = np.zeros(10)

    assert load_bits(str(tmp_path / "old.h5")) == {}


def test_dropouts_are_counted_and_timed():
    down = np.zeros(20000, dtype=bool)  # 1 s at 20 kHz
    down[2000:2200] = True  # 10 ms at 0.1 s
    down[10000:10020] = True  # 1 ms at 0.5 s
    health = LinkHealth("INENC1.CONN", FS, down)

    assert not health.healthy
    assert len(health.dropouts) == 2
    assert abs(health.down_time - 0.011) < 1e-9
    text = "\n".join(health.lines())
    assert "DOWN 2 time(s)" in text
    assert "first at 0.100 s" in text
    assert "longest 10.0 ms" in text


def test_an_unbroken_link_says_so():
    health = LinkHealth("INENC1.CONN", FS, np.zeros(1000, dtype=bool))

    assert health.healthy
    assert health.lines() == ["INENC1.CONN: up for the whole capture"]


WANTED = ("INENC1.CONN", "OUTENC1.CLK")


def test_a_clock_gap_is_not_an_alarm():
    """
    PCAP samples the BISS clock every 50 us while the PMAC reads at its own
    rate; nearly in step, the sampling phase drifts through the reads and the
    caught fraction beats. On the rig that gave exact 1.137 s gaps at 0.71 Hz
    while the stage tracked to 0.13 nm, so a gap must not raise a warning.
    """

    clk = np.ones(40000)
    for start in range(0, 40000, 22740):  # bursts caught, then 1.137 s of none
        clk[start : start + 2000 : 4] = 0
    lines, bad = describe_link(
        {"INENC1.CONN": np.ones(40000), "OUTENC1.CLK": clk}, FS, WANTED
    )

    assert not bad
    assert not any("WARNING" in line for line in lines)
    assert "sampling proxy" in lines[1]


def test_clock_activity_is_reported_as_a_fraction():
    clk = np.ones(1000)
    clk[::10] = 0

    assert abs(ClockActivity("OUTENC1.CLK", FS, clk).active_fraction - 0.1) < 1e-9


def test_only_the_rigs_own_encoders_are_reported():
    # The bit word carries every encoder on the board. An unused INENC4 that
    # sits disconnected once raised a false 'link interrupted' alarm.
    bits = {
        "INENC1.CONN": np.ones(1000),
        "INENC4.CONN": np.zeros(1000),
        "OUTENC4.CLK": np.zeros(1000),
    }
    lines, bad = describe_link(bits, FS, ("INENC1.CONN",))

    assert not bad
    assert lines == ["INENC1.CONN: up for the whole capture"]


def test_a_dropout_on_the_rigs_encoder_is_an_alarm():
    conn = np.ones(1000)
    conn[100:200] = 0
    lines, bad = describe_link({"INENC1.CONN": conn}, FS, ("INENC1.CONN",))

    assert bad
    assert "WARNING" in lines[-1]


def test_a_wanted_signal_missing_from_the_capture_says_so():
    lines, _ = describe_link({"INENC1.CONN": np.ones(10)}, FS, WANTED)

    assert "OUTENC1.CLK: not in this capture" in lines


def test_an_unrecorded_link_is_reported_as_unknown_not_healthy():
    lines, bad = describe_link({}, FS, WANTED)

    assert lines == ["Feedback link: not recorded in this capture"]
    assert not bad


def test_a_dropout_is_flagged_in_the_drive_report(tmp_path: Path):
    from tests.test_drive import CapturingPanda, drive_config

    from janus_motus.experiment import run_drive

    class Dropping(CapturingPanda):
        async def capture(self, file_path, start):  # type: ignore[no-untyped-def]
            files = await super().capture(file_path, start)
            conn = np.ones(2001, dtype=np.int64)
            conn[500:700] = 0  # 10 ms down, mid-run
            with h5py.File(file_path, "a") as f:
                f["PCAP.BITS0.Value"] = (conn << 24).astype(np.int32)
            return files

    config = drive_config(tmp_path)
    asyncio.run(run_drive(config, panda=Dropping(tmp_path)))

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "INENC1.CONN: DOWN 1 time(s)" in report
    assert "WARNING: the feedback link was interrupted" in report


def test_full_tracking_fits_a_slope_of_minus_one():
    t = np.arange(180000) / FS
    injected = np.clip(t - 1.0, 0.0, 3.0) * 1000.0
    rng = np.random.default_rng(0)
    position = -injected + rng.normal(0.0, 300.0, t.size)
    slope, se = injection_response(injected, position, FS)

    assert abs(slope + 1.0) < 3 * se
    assert se < 0.05


def test_no_response_fits_a_slope_of_zero():
    t = np.arange(180000) / FS
    injected = np.clip(t - 1.0, 0.0, 3.0) * 1000.0
    position = np.random.default_rng(1).normal(0.0, 300.0, t.size)
    slope, se = injection_response(injected, position, FS)

    assert abs(slope) < 3 * se


def test_a_flat_injection_has_no_response_to_fit():
    with pytest.raises(ValueError, match="never changed"):
        injection_response(np.zeros(40000), np.zeros(40000), FS)


def test_a_cold_connect_timeout_is_retried(monkeypatch: pytest.MonkeyPatch):
    import pandablocks.asyncio as pba

    attempts: list[int] = []

    class Flaky:
        def __init__(self, host: str):
            self.host = host

        async def __aenter__(self):  # type: ignore[no-untyped-def]
            attempts.append(1)
            if len(attempts) < 3:
                raise TimeoutError
            return self

        async def __aexit__(self, *exc: object) -> None:
            pass

    monkeypatch.setattr(pba, "AsyncioClient", Flaky)

    async def main() -> None:
        async with Panda("panda-test"):
            pass

    asyncio.run(main())
    assert len(attempts) == 3


def test_a_connect_that_never_succeeds_still_fails(monkeypatch: pytest.MonkeyPatch):
    import pandablocks.asyncio as pba

    class Dead:
        def __init__(self, host: str):
            pass

        async def __aenter__(self):  # type: ignore[no-untyped-def]
            raise TimeoutError

    monkeypatch.setattr(pba, "AsyncioClient", Dead)

    async def main() -> None:
        async with Panda("panda-test"):
            pass

    with pytest.raises(TimeoutError):
        asyncio.run(main())
