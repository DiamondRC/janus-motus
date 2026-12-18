"""
The general closed-loop watchdog: what trips it, what it records, and the
handover's switch and hand-back.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable

import numpy as np
import pytest

from janus_motus.guard import (
    Channel,
    Growth,
    GrowthTracker,
    Guard,
    Handover,
    Limits,
    Route,
    StatusCheck,
    WatchRecord,
    health_checks,
    rest_window,
)
from rigs import deltabot


class Board:
    """
    Fields as strings; 'moves' changes one per get (a stage drifting).
    """

    def __init__(self, fields: dict[str, str]):
        self.fields = dict(fields)
        self.puts: list[tuple[str, str]] = []
        self.moves: dict[str, Callable[[float], float]] = {}

    async def get(self, field: str) -> str:
        if field in self.moves:
            self.fields[field] = f"{self.moves[field](float(self.fields[field])):g}"
        return self.fields[field]

    async def put(self, field: str, value: str | list[str]) -> None:
        assert isinstance(value, str)
        self.puts.append((field, value))
        self.fields[field] = value


def _board() -> Board:
    return Board(
        {
            "INENC1.VAL": "0",
            "INENC2.VAL": "0",
            "PGEN1.OUT": "0",
            "PGEN2.OUT": "0",
            "NN1.OUT0": "0",
            "NN1.OUT1": "0",
            "INENC1.HEALTH": "OK",
            "INENC2.HEALTH": "OK",
            "OUTENC1.VAL": "ZERO",
            "OUTENC2.VAL": "ZERO",
            "ZERO": "0",
            "NN1.ENABLE": "ONE",
            "NN1.INIT": "ZERO",
        }
    )


def _channels() -> list[Channel]:
    return [
        Channel("x", "INENC1.VAL", "NN1.OUT0", "PGEN1.OUT", window=(-1000, 1000)),
        Channel("y", "INENC2.VAL", "NN1.OUT1", "PGEN2.OUT", window=(-1000, 1000)),
    ]


def _run(
    board: Board,
    limits: Limits,
    record: WatchRecord | None = None,
    stop_after: int = 50,
):
    tripped: list[str] = []

    async def on_trip(why: str) -> None:
        tripped.append(why)

    guard = Guard(board, _channels(), limits, on_trip, record=record)

    async def main() -> None:
        task = guard.start()
        for _ in range(stop_after):
            if task.done():
                break
            await asyncio.sleep(0.003)
        await guard.stop()

    asyncio.run(main())
    return guard.record, tripped


def test_a_quiet_run_records_every_axis_and_never_trips():
    board = _board()
    board.moves["NN1.OUT1"] = lambda v: 300.0
    rec, tripped = _run(
        board, Limits(max_error_nm=50_000, max_output=5_000), stop_after=5
    )
    assert tripped == [] and rec.trip is None and rec.polls >= 1
    assert rec.max_output == 300.0
    assert rec.as_dict()["axes"]["y"]["max_output"] == 300.0


def test_the_second_axis_walking_out_of_its_window_trips_once():
    board = _board()
    board.moves["INENC2.VAL"] = lambda v: v + 300.0
    rec, tripped = _run(board, Limits())
    assert len(tripped) == 1
    assert tripped[0].startswith("watchdog: y at 1,200 counts, outside its window")
    assert rec.trip is not None and rec.tripped_at is not None


def test_following_error_names_the_axis_when_several_are_watched():
    board = _board()
    board.fields["PGEN1.OUT"] = "300000"  # 76,800 nm ahead of x
    _, tripped = _run(board, Limits(max_error_nm=50_000))
    assert tripped == [
        "watchdog: following error 76,800 nm past the 50,000 nm limit (x)"
    ]


def test_a_step_at_handover_trips_on_the_first_poll():
    board = _board()
    board.fields["NN1.OUT0"] = "2500"
    rec, tripped = _run(board, Limits())
    assert rec.polls == 1 and "2,500 just after release" in tripped[0]


def test_an_encoder_dropping_trips_on_the_status_read():
    board = _board()
    board.fields["INENC2.HEALTH"] = "Timeout"
    _, tripped = _run(board, Limits(status=(StatusCheck("INENC2.HEALTH", ("OK",)),)))
    assert tripped == ["watchdog: INENC2.HEALTH reads 'Timeout', not OK"]


def test_disarmed_it_records_the_trip_and_keeps_watching():
    board = _board()
    board.moves["NN1.OUT0"] = lambda v: 9000.0 if v == 1 else 1.0  # 1, 9000, 9000
    rec, tripped = _run(board, Limits(max_output=5000), WatchRecord(armed=False), 10)
    assert tripped == [] and "past the 5,000 limit" in (rec.trip or "")
    assert rec.polls > 1


def _handover() -> Handover:
    return Handover(
        [Route("OUTENC1.VAL", "NN1.OUT0"), Route("OUTENC2.VAL", "NN1.OUT1")],
        reset=[("NN1.ENABLE", "ZERO"), ("NN1.INIT", "ONE")],
    )


def test_handover_switches_every_axis_then_hands_back_before_the_reset():
    board = _board()
    h = _handover()
    asyncio.run(h.engage(board))
    assert board.fields["OUTENC1.VAL"] == "NN1.OUT0"
    assert board.fields["OUTENC2.VAL"] == "NN1.OUT1"
    board.puts.clear()
    asyncio.run(h.hand_back(board, "done"))
    asyncio.run(h.hand_back(board, "again"))  # idempotent; first reason kept
    assert board.puts[:4] == [
        ("OUTENC1.VAL", "ZERO"),
        ("OUTENC2.VAL", "ZERO"),
        ("NN1.ENABLE", "ZERO"),
        ("NN1.INIT", "ONE"),
    ]
    assert h.handed_back == "done"


def test_handover_refuses_a_step_and_switches_nothing():
    board = _board()
    board.fields["NN1.OUT1"] = "3000"
    with pytest.raises(ValueError, match="past the 2,000 limit"):
        asyncio.run(_handover().engage(board))
    assert board.fields["OUTENC1.VAL"] == "ZERO"
    assert not board.puts


def test_handover_refuses_a_report_already_on_the_controller():
    board = _board()
    board.fields["OUTENC2.VAL"] = "NN1.OUT1"
    with pytest.raises(ValueError, match="already reads from NN1.OUT1"):
        asyncio.run(_handover().engage(board))


def test_rig_limits_come_from_the_stage():
    rig = deltabot()
    low, high = rest_window(rig, "x", 100.0)
    allowed = rig.allowed_um("x")
    # Encoder counts (0.256 nm each), not amplifier command counts.
    assert low == pytest.approx(100 + allowed[0] * 1000 / 0.256)
    assert high == pytest.approx(100 + allowed[1] * 1000 / 0.256)
    assert [c.field for c in health_checks(rig, ["y"])] == [
        rig.axis("y").encoder.split(".")[0] + ".HEALTH"
    ]


def test_a_failing_read_hands_back_even_disarmed():
    board = _board()
    board.fields["INENC1.VAL"] = "not a number"
    rec, tripped = _run(board, Limits(), WatchRecord(armed=False))
    assert len(tripped) == 1 and "the watchdog failed: ValueError" in tripped[0]
    assert rec.trip is not None


def test_a_fast_reference_read_around_the_position_is_not_an_error():
    # The reference moves 100,000 counts (25.6 um) between reads; the stage
    # is where the reference was between them: perfect tracking, error 0
    # (one read against the other raw would call it 25.6 um).
    board = _board()
    board.moves["PGEN1.OUT"] = lambda v: v + 100_000
    board.fields["INENC1.VAL"] = "150000"  # between the two reads to come

    async def on_trip(why: str) -> None:
        raise AssertionError(why)

    guard = Guard(board, _channels(), Limits(max_error_nm=5_000.0), on_trip)
    x = asyncio.run(guard.read())[0]
    assert (x.setpoint, x.setpoint_after, x.position) == (100_000, 200_000, 150_000)
    assert x.error_nm == 0.0


def test_an_error_outside_the_bracket_still_trips_by_its_near_end():
    from janus_motus.guard import Reading

    c = _channels()[0]
    r = Reading(c, position=1000.0, output=0.0, setpoint=0.0, setpoint_after=200.0)
    assert r.error_nm == pytest.approx((200.0 - 1000.0) * 0.256)
    assert Reading(c, 100.0, 0.0, 0.0, 200.0).error_nm == 0.0
    assert Reading(c, 100.0, 0.0, 0.0).error_nm == pytest.approx(-100 * 0.256)


def test_a_setpoint_in_nm_is_compared_in_counts():
    from janus_motus.guard import Reading

    c = Channel(
        "x", "INENC1.VAL", "SERVO_PID1.OUTPUT", "PGEN1.OUT", setpoint_scale=1000 / 256
    )
    # 512 nm setpoint, 1,990 counts (509.44 nm): 2.56 nm short.
    r = Reading(c, position=1990.0, output=0.0, setpoint=512.0)
    assert r.error_nm == pytest.approx(512.0 - 1990 * 0.256)
    assert Reading(c, 1990.0, 0.0, 509.0, 512.0).error_nm == 0.0  # bracketed


# --- a slowly growing oscillation -------------------------------------------


def _feed(tracker: GrowthTracker, peak, seconds: float) -> str | None:  # type: ignore[no-untyped-def]
    for k in range(int(seconds / 0.0025)):
        t = k * 0.0025
        why = tracker.update(t, peak(t) * (1.0 if k % 2 else -0.5))
        if why:
            return why
    return None


def test_growth_trips_on_a_slow_steady_rise_and_names_it():
    # y's 122 Hz on 2026-12-15: +0.09/s, from 300 nm.
    why = _feed(GrowthTracker(Growth()), lambda t: 300.0 * np.exp(0.09 * t), 20.0)
    assert why is not None and "growing" in why and "over 6 s" in why


@pytest.mark.parametrize(
    "peak",
    [
        lambda t: 25.0 * np.exp(0.1 * t),  # growing, but under the floor
        lambda t: 800.0,  # large and steady
        lambda t: 400.0 * (1.5 + np.sin(2 * np.pi * t / 7)),  # swings, not growth
        lambda t: 300.0 * np.exp(0.03 * t),  # 1.2x in 6 s: slower than the ratio
    ],
)
def test_growth_ignores_what_is_not_a_steady_rise(peak) -> None:  # type: ignore[no-untyped-def]
    assert _feed(GrowthTracker(Growth()), peak, 20.0) is None


def test_the_watch_trips_on_growth_when_the_limits_ask():
    board = _board()
    t0: list[float] = []

    def ringing(_: float) -> float:
        import time

        t0.append(time.monotonic())
        return 100.0 * np.exp(10.0 * (t0[-1] - t0[0]))  # counts, fast

    board.moves["INENC1.VAL"] = ringing
    growth = Growth(window_s=0.01, windows=4, ratio=1.3, floor_nm=20.0)
    limits = Limits(max_error_nm=1e12, growth=growth)
    rec, tripped = _run(board, limits, stop_after=200)
    assert rec.trip is not None and "growing" in rec.trip
    assert tripped and "growing" in tripped[0]
    rec, tripped = _run(_board(), limits, stop_after=40)
    assert rec.trip is None and not tripped


def test_the_still_error_is_what_came_before_the_reference():
    rec = WatchRecord()
    board = _board()
    board.fields["INENC1.VAL"] = "-1000"  # 256 nm off, still
    rec, _ = _run(board, Limits(), rec, stop_after=5)
    assert rec.still_max_error == pytest.approx(256.0)
    rec.reference_started = True
    board.fields["INENC1.VAL"] = "-4000"
    rec, _ = _run(board, Limits(), rec, stop_after=5)
    assert rec.still_max_error == pytest.approx(256.0)
    assert rec.max_error == pytest.approx(1024.0)


def test_the_still_error_skips_the_pull_in_after_release():
    rec = WatchRecord(still_armed=False)
    board = _board()
    board.fields["INENC1.VAL"] = "-4000"  # the pull-in, 1024 nm
    rec, _ = _run(board, Limits(), rec, stop_after=5)
    assert rec.still_max_error == 0.0 and rec.max_error == pytest.approx(1024.0)
    rec.still_armed = True
    board.fields["INENC1.VAL"] = "-1000"
    rec, _ = _run(board, Limits(), rec, stop_after=5)
    assert rec.still_max_error == pytest.approx(256.0)
