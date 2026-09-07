"""
PandA control for open-loop excitation capture.
"""

# pyright: reportUnknownVariableType=false, reportUnknownMemberType=false

from __future__ import annotations

from collections.abc import Awaitable, Callable
from typing import Any, Protocol

from janus_motus.rig import RigSpec


class Connection(Protocol):
    """
    The PandA operations the orchestration needs.
    """

    async def put(self, field: str, value: str | list[str]) -> None: ...

    async def get(self, field: str) -> str: ...

    async def disarm(self) -> None: ...

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        """
        Open the data port, arm, call 'start',
        stream to HDF5 until the run ends,
        and return the files written.
        """
        ...


def _period_micros(sample_rate_hz: float) -> str:
    return f"{1e6 / sample_rate_hz:g}"


async def run_axis_capture(
    panda: Connection,
    rig: RigSpec,
    axis: str,
    table: list[str],
    repeats: int,
    file_path: str,
) -> list[str]:
    """
    Drive a single axis in open-loop and capture the response.
    """

    wiring = rig.axis(axis)
    original_source = await panda.get(wiring.dac)

    async def _start() -> None:
        await panda.put(f"{rig.pgen_block}.ENABLE", "ONE")
        await panda.put(f"{rig.clock_block}.ENABLE", "ONE")

    try:
        # Load the waveform with PGEN stopped.
        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        await panda.put(f"{rig.pgen_block}.TABLE", table)
        await panda.put(f"{rig.pgen_block}.REPEATS", str(repeats))
        await panda.put(f"{rig.pgen_block}.TRIG", f"{rig.clock_block}.OUT")

        # Sample clock at the capture rate.
        await panda.put(f"{rig.clock_block}.PERIOD.UNITS", "us")
        await panda.put(
            f"{rig.clock_block}.PERIOD", _period_micros(rig.sample_rate_hz)
        )
        await panda.put(f"{rig.clock_block}.WIDTH", "0")

        # Capture every encoder (cross-coupling), the command, and timestamps.
        for other in rig.axes:
            await panda.put(f"{other.encoder}.CAPTURE", "Value")
        await panda.put(f"{rig.command_source}.CAPTURE", "Value")
        await panda.put("PCAP.TS_START.CAPTURE", "Value")
        await panda.put("PCAP.TS_END.CAPTURE", "Value")

        # PCAP runs for the PGEN active window, one sample per clock edge.
        await panda.put("PCAP.ENABLE", f"{rig.pgen_block}.ACTIVE")
        await panda.put("PCAP.GATE", "ONE")
        await panda.put("PCAP.TRIG", f"{rig.clock_block}.OUT")
        await panda.put("PCAP.TRIG_EDGE", "Rising")

        return await panda.capture(file_path, _start)
    finally:
        await panda.put(f"{rig.clock_block}.ENABLE", "ZERO")
        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        await panda.disarm()


class Panda:
    """
    Async pandablocks client wrapper.
    - "pandablocks" is imported lazily so importing
    this module needs neither the library nor a live PandA.
    """

    def __init__(self, address: str):
        self._address = address
        self._client: Any = None

    async def __aenter__(self) -> Panda:
        from pandablocks.asyncio import AsyncioClient

        self._client = AsyncioClient(self._address)
        await self._client.__aenter__()

        return self

    async def __aexit__(self, *exc: object) -> None:
        assert self._client is not None
        await self._client.__aexit__(*exc)
        self._client = None

    async def put(self, field: str, value: str | list[str]) -> None:
        from pandablocks.commands import Put

        assert self._client is not None
        await self._client.send(Put(field, value))

    async def get(self, field: str) -> str:
        from pandablocks.commands import Get

        assert self._client is not None
        result = await self._client.send(Get(field))

        return result if isinstance(result, str) else str(result)

    async def disarm(self) -> None:
        from pandablocks.commands import Disarm

        assert self._client is not None
        await self._client.send(Disarm())

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        from pandablocks.commands import Arm
        from pandablocks.hdf import create_default_pipeline, stop_pipeline
        from pandablocks.responses import EndData, ReadyData

        assert self._client is not None
        pipeline = create_default_pipeline(iter([file_path]), {})
        started = False
        try:
            async for data in self._client.data(scaled=False, flush_period=1):
                if isinstance(data, ReadyData):
                    await self._client.send(Arm())
                    if not started:
                        await start()
                        started = True
                else:
                    pipeline[0].queue.put_nowait(data)
                    if isinstance(data, EndData):
                        break
        finally:
            stop_pipeline(pipeline)

        return [file_path]
