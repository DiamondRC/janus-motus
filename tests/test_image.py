"""
janus's PandA image steps that need no build host, board or network.
"""

from __future__ import annotations

import asyncio
import dataclasses
import shutil
from pathlib import Path

import pytest

from janus_motus import image
from janus_motus.image import BuildConfig, Sources, flash_commands, sync, worst_slack
from rigs import BOARDS, RIG_0_1_1, SimBoard, deltabot

ROOT = Path(__file__).resolve().parents[1]


def _repo(tmp_path: Path) -> Path:
    """
    A janus checkout in miniature: its fpga/ config, and an upstream with
    the files sources.toml lists.
    """

    root = tmp_path / "janus"
    shutil.copytree(
        ROOT / "fpga", root / "fpga", ignore=shutil.ignore_patterns("modules", "sim")
    )
    up = tmp_path / "upstream"
    for f in Sources.load(ROOT).files:
        (up / f.source).parent.mkdir(parents=True, exist_ok=True)
        (up / f.source).write_text(f"-- {f.source}\n")
    consts = up / "src/lqr/lqr_consts.vhd"
    consts.write_text("    constant O_I : natural := 7;\n")
    pid = up / "src/pids/pid/pid_consts.vhd"
    pid.write_text(
        "    constant PID_INTEGRAL_GATE : pid_gate := GATE_ALWAYS;\n"
        "    constant PID_FEEDFORWARD : pid_ff_kind := FF_NONE;\n"
    )
    return root


def test_the_checked_in_modules_are_what_sources_describes():
    sources = Sources.load(ROOT)
    for f in sources.files:
        base = ROOT / "fpga" / ("" if f.module == "sim" else "modules")
        assert (base / f.module / f.target).is_file(), f"{f.module}/{f.target}"
    # The rewrite's own gate (0.2.1), Brett's feedforward, and the LQR's
    # full-width outputs.
    consts = (ROOT / "fpga/modules/servo_pid/hdl/pid_consts.vhd").read_text()
    assert "PID_INTEGRAL_GATE : pid_gate := GATE_ALWAYS" in consts
    assert "PID_FEEDFORWARD : pid_ff_kind := FF_DELTABOT" in consts
    assert (
        "constant O_I : natural := 32"
        in (ROOT / "fpga/modules/lqr/hdl/lqr_consts.vhd").read_text()
    )


def test_sync_copies_applies_overrides_and_checks(tmp_path: Path):
    root = _repo(tmp_path)
    up = tmp_path / "upstream"
    report = sync(root, up)
    assert not report.missing and report.unchanged == 0
    assert len(report.changed) == len(Sources.load(ROOT).files)
    gate = (root / "fpga/modules/servo_pid/hdl/pid_consts.vhd").read_text()
    assert "GATE_ALWAYS" in gate and "FF_DELTABOT" in gate  # gate as upstream
    assert "natural := 32" in (root / "fpga/modules/lqr/hdl/lqr_consts.vhd").read_text()
    assert (root / "fpga/sim/unisim/dsp48e1.vhd").is_file()
    assert "commit = " in (root / "fpga" / "SYNCED").read_text()

    (up / "src/nn/nn_block.vhd").write_text("-- changed upstream\n")
    checked = sync(root, up, check=True)
    assert checked.changed == ["nn/hdl/nn_block.vhd"]
    assert (
        "changed upstream"
        not in (root / "fpga/modules/nn/hdl/nn_block.vhd").read_text()
    )


def test_an_override_that_no_longer_matches_is_refused(tmp_path: Path):
    root = _repo(tmp_path)
    up = tmp_path / "upstream"
    (up / "src/lqr/lqr_consts.vhd").write_text("-- O_I moved elsewhere\n")
    with pytest.raises(ValueError, match="matched 0 times"):
        sync(root, up)


def test_worst_slack_reads_vivados_timing_summary():
    log = """
    | Design Timing Summary
    | ---------------------
        WNS(ns)      TNS(ns)  TNS Failing Endpoints
        -------      -------  ---------------------
          0.123        0.000                      0
    """
    assert worst_slack(log) == 0.123
    assert worst_slack(log.replace("0.123", "-0.050")) == -0.05
    assert worst_slack("no summary here") is None


def test_flash_copies_checks_then_swaps_keeping_the_old(tmp_path: Path):
    cfg = dataclasses.replace(BuildConfig.load(ROOT), build_dir=tmp_path / "build")
    out = cfg.image_dir("9.9.9")
    out.mkdir(parents=True)
    (out / "rootfs.squashfs").write_bytes(b"image")
    (out / "rootfs.squashfs.md5").write_text(image.md5(out / "rootfs.squashfs") + "\n")
    copy, swap, reboot = flash_commands(cfg, "9.9.9")
    assert copy[0] == "scp" and copy[-1].endswith(":/boot/rootfs.squashfs.new")
    script = swap[-1]
    assert script.index("md5sum") < script.index("rootfs.squashfs.prev")
    assert script.index(".prev") < script.index("mv /boot/rootfs.squashfs.new")
    assert "rm /boot" not in script  # never remove the running rootfs
    # Overlay copies of the app's files go, after the swap, so the new
    # image's config_d is what the server reads.
    clear = "rm -rf /tmp/.changes/upper/opt/share/panda-fpga-pandabox-lqr"
    assert script.index("mv /boot/rootfs.squashfs.new") < script.index(clear)
    assert reboot[-1] == "reboot"


def test_verify_against_a_simulated_board(tmp_path: Path):
    rig = deltabot(RIG_0_1_1)
    assert rig.board is not None
    cfg = dataclasses.replace(BuildConfig.load(ROOT), build_dir=tmp_path / "build")
    out = cfg.image_dir("0.1.1")
    out.mkdir(parents=True)
    shutil.copytree(BOARDS / "pandabox-lqr-0.1.1", out / "config_d")

    board = SimBoard(rig)
    blocks = board.query

    async def query(line: str) -> list[str]:
        if line == "*IDN?":
            return ["OK =PandA SW: 6675dcc FPGA: 0.1.1 06675dcc 08f1487e"]
        return await blocks(line)

    board.query = query  # type: ignore[method-assign]
    board.fields["OUTENC2.VAL"] = "INENC2.VAL"
    lines, problems = asyncio.run(image.verify(cfg, "0.1.1", board, RIG_0_1_1))
    assert any("matches" in line for line in lines)
    assert problems == [
        "OUTENC2.VAL is INENC2.VAL, not ZERO: set it before the CK3M passes it "
        "to the amplifier"
    ]
    _, problems = asyncio.run(image.verify(cfg, "0.2.0", board, None))
    assert problems and "not 0.2.0" in problems[0]


def test_steps_name_every_stage_and_where_it_runs():
    text = "\n".join(image.steps(BuildConfig.load(ROOT), "v13t-stage46"))
    for step in (
        "sync",
        "stage --nn v13t-stage46",
        "check",
        "fpga",
        "rootfs",
        "flash",
        "verify",
    ):
        assert f"janus-motus image {step}" in text
    assert "build host" in text and "Kill the CK3M motors" in text


def test_timing_groups_failing_paths_by_module_worst_first():
    csv = (
        "slack,levels,start,end\n"
        "-1.0,10,a/C,top/nn/u_net/u_norm/wr_reg[3]/D\n"
        "-8.4,42,a/C,top/nn/u_net/u_norm/wr_reg[17]/S\n"
        "-0.5,9,a/C,top/nn/u_out/u_pwl/x_reg[1]/D\n"
    )
    norm, pwl = image.timing_groups(csv)
    assert (norm.module, norm.paths, norm.worst_ns, norm.max_levels) == (
        "top/nn/u_net/u_norm",
        2,
        -8.4,
        42,
    )
    assert pwl.module == "top/nn/u_out/u_pwl"
    assert "," in image.TIMING_TCL and "\\\n" not in image.TIMING_TCL


def test_implementation_directives_edit_each_step_once():
    cfg = BuildConfig.load(ROOT)
    script = (
        "opt_design\nplace_design\nphys_opt_design\nwrite_checkpoint\n"
        "route_design\nwrite_checkpoint -force post_route\n"
    )
    out = image.implementation_script(cfg, script)
    assert "place_design -directive Explore\n" in out
    assert (
        "route_design -directive Explore\n"
        "phys_opt_design -directive AggressiveExplore\n" in out
    )
    assert out.index("route_design") < out.index("write_checkpoint -force post_route")
    # A route that misses must not stop the script before the post-route pass.
    assert out.index("Route 35-39} -new_severity WARNING") < out.index("route_design")
    with pytest.raises(image.ImageError, match="expected one bare 'route_design'"):
        image.implementation_script(cfg, script.replace("route_design\n", ""))


def test_collect_takes_a_bitstream_only_when_routed_timing_is_met(tmp_path: Path):
    import os

    cfg = dataclasses.replace(BuildConfig.load(ROOT), build_dir=tmp_path / "build")
    built = tmp_path / "build" / "vivado" / "apps" / cfg.app
    (built / "FPGA").mkdir(parents=True)
    (built / "autogen" / "config_d").mkdir(parents=True)
    (built / "autogen" / "config_d" / "config").write_text("PGEN[3]\n")
    (tmp_path / "build" / "stage.toml").write_text('nn = "v13t-stage46"\n')
    report = built / "FPGA" / "post_route_timing_summary.rpt"
    summary = (
        "    WNS(ns)      TNS(ns)\n    -------      -------\n"
        "     {wns}        0.000\n\n{verdict}\n"
    )
    report.write_text(summary.format(wns="-0.371", verdict="Timing not met."))
    (built / "FPGA" / "panda_top.bin").write_bytes(b"bits")
    with pytest.raises(image.ImageError, match="must not be flashed"):
        image.collect(cfg)

    report.write_text(
        summary.format(
            wns="0.036", verdict="All user specified timing constraints are met."
        )
    )
    old = report.stat().st_mtime - 60
    os.utime(built / "FPGA" / "panda_top.bin", (old, old))
    with pytest.raises(image.ImageError, match="No bitstream from the run"):
        image.collect(cfg)

    (built / "FPGA" / "panda_top.bin").write_bytes(b"bits")
    out = image.collect(cfg)
    assert (out / "panda_top.bin").read_bytes() == b"bits"
    assert "wns_ns = 0.036" in (out / "fpga.toml").read_text()
