"""
SERVO_PID1 closing the loop on the modal stage model (stage_sim).

The PID is the bit-exact model of the live image (pid_model.ServoPid). It
drives x; y and z sit at command 0, as they do in a janus PID run (their
OUTENCs idle at ZERO). The block works in absolute units: its position input
is the encoder in counts (the rest plus the model's motion) and its setpoint
is the PGEN table in nm, so the rest the run measured matters (the KPFF1
feedforward acts on the absolute setpoint).

A run is simulated the way run_closed drives the hardware: the PID is
released from rest with the setpoint at the table's first value, settles for
'preroll' ticks, then the table plays. The capture's sample i is what the PID
ticked on at tick i; its command lands compute_s later.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from janus_motus.pid_model import ServoPid
from janus_motus.stage_sim import (
    DEFAULT_ENCODER,
    EncoderTiming,
    StageModel,
    run_loop,
)

SETTLE_TICKS = 3000  # run_closed's SETTLE_S at 10 kHz


@dataclass
class PidSim:
    setpoint_nm: np.ndarray  # [n] the table as played
    position_counts: np.ndarray  # [n] the encoder the PID read
    output: np.ndarray  # [n] its commands (DAC counts)
    count_nm: float

    @property
    def error_nm(self) -> np.ndarray:
        return self.setpoint_nm - self.position_counts * self.count_nm


def simulate_pid(
    model: StageModel,
    gains: dict[str, float],
    setpoint_nm: np.ndarray,
    rest_counts: int,
    preroll: int = SETTLE_TICKS,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    compute_s: float = 13e-6,
    disturbance_nm: np.ndarray | None = None,
    noise_nm: float = 0.0,
    seed: int = 0,
) -> PidSim:
    """
    The PID tracking 'setpoint_nm' [n] (absolute, whole nm, as PGEN plays it)
    from rest at 'rest_counts'. 'disturbance_nm' [preroll + n] is added to x's
    position (e.g. a recorded idle floor). Returns the n table ticks.
    """

    sp = np.concatenate([np.full(preroll, setpoint_nm[0]), setpoint_nm])
    sp = np.round(sp).astype(np.int64)
    ticks = len(sp)
    pid = ServoPid(gains)
    counts = np.zeros(ticks, np.int64)
    zero = np.zeros(3)

    def control(i: int, read: np.ndarray) -> np.ndarray:
        c = rest_counts + round(read[0] / encoder.count_nm)
        counts[i] = c
        cmd = zero.copy()
        cmd[0] = pid.tick(c, int(sp[i]))
        return cmd

    dist = None
    if disturbance_nm is not None:
        dist = np.zeros((ticks, 3))
        dist[:, 0] = disturbance_nm[:ticks]
    _, cmd = run_loop(
        model,
        control,
        ticks,
        encoder,
        compute_s,
        noise_nm=noise_nm,
        seed=seed,
        disturbance_nm=dist,
    )
    return PidSim(
        setpoint_nm=sp[preroll:].astype(float),
        position_counts=counts[preroll:],
        output=cmd[preroll:, 0],
        count_nm=encoder.count_nm,
    )


__all__ = ["SETTLE_TICKS", "PidSim", "simulate_pid"]
