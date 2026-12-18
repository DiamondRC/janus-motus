"""
Shared behaviour for the fake PandAs the orchestration tests drive.
"""

import h5py

# PCAP.BITS0 as the deltabot image lays it out: the positions the live board
# reported, so decoding by name is exercised against a realistic word.
BITS0 = [f"SPARE{i}" for i in range(32)]
for _i, _name in (
    (20, "INENC1.DATA"),
    (24, "INENC1.CONN"),
    (25, "INENC2.CONN"),
    (26, "INENC3.CONN"),
    (28, "OUTENC1.CLK"),
    (29, "OUTENC2.CLK"),
):
    BITS0[_i] = _name

BIT_WORDS = {0: BITS0}


class BitWordsMixin:
    """
    Answers PCAP.BITSn.BITS like the board, and makes captures real files.
    """

    async def get_list(self, field: str) -> list[str]:
        self.calls.append(("get_list", field))  # type: ignore[attr-defined]
        for word in range(4):
            if field == f"PCAP.BITS{word}.BITS":
                return list(BIT_WORDS.get(word, [""] * 32))

        raise AssertionError(f"{field}? -> ERR No such field")

    @staticmethod
    def touch(file_path: str) -> None:
        # The HDF writer creates the file on a real capture; the bit names
        # are then stamped onto it, which needs it to exist.
        with h5py.File(file_path, "a"):
            pass
