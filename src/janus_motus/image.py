"""
PandA images, built by janus: the FPGA modules and app (fpga/), the networks
(nn/), the Yocto layer (image/), and the steps that turn them into a flashed
board.

The chain, and where each step runs:
  sync    refresh fpga/modules from the upstream VHDL repo (fpga/sources.toml)
  stage   fetch the pinned framework into the build directory and lay janus's
          modules, app and chosen network over it            (anywhere)
  check   generate the app (no Vivado), check the block bases and buses,
          compile every module's HDL together, check the rig fits  (anywhere)
  fpga    Vivado: bitstream and config_d                       (build host)
  rootfs  kas: the image with that bitstream                   (build host)
  flash   md5-checked rootfs swap on the board, then reboot    (anywhere)
  verify  the board is the image just built                    (anywhere)

The build directory (build/, gitignored) is shared by the host and the
devcontainer, which mount the same checkout at different paths: every path
janus keeps is relative to the checkout, and the host steps resolve them
where they run.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

# The janus checkout: fpga/, image/, nn/ and build/ live in it.
ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class BuildConfig:
    """
    fpga/build.toml: where builds go, the framework pin, the tool locations.
    """

    root: Path
    build_dir: Path
    app: str
    version: str
    framework_url: str
    framework_commit: str
    framework_subdir: str
    vivado_version: str
    vivado_settings: str
    kas_image_version: str
    dl_dir: str
    sstate_dir: str
    panda_address: str
    panda_user: str
    bases: dict[str, int] = field(default_factory=dict[str, int])
    # Vivado implementation directives (build.toml [implementation]); empty
    # leaves the framework's defaults.
    place_directive: str = ""
    phys_opt_directive: str = ""
    route_directive: str = ""
    post_route_phys_opt: str = ""

    @classmethod
    def load(cls, root: Path = ROOT) -> BuildConfig:
        raw: dict[str, Any] = tomllib.loads((root / "fpga" / "build.toml").read_text())
        fw, viv, yocto = raw["framework"], raw["vivado"], raw["yocto"]
        panda = raw.get("panda", {})
        impl: dict[str, Any] = raw.get("implementation", {})
        return cls(
            root=root,
            build_dir=root / str(raw.get("build_dir", "build")),
            app=str(raw["app"]),
            version=str(raw["version"]),
            framework_url=str(fw["url"]),
            framework_commit=str(fw["commit"]),
            framework_subdir=str(fw.get("subdir", "")),
            vivado_version=str(viv["version"]),
            vivado_settings=str(viv["settings"]),
            kas_image_version=str(yocto.get("kas_image_version", "4.8")),
            dl_dir=str(yocto["dl_dir"]),
            sstate_dir=str(yocto["sstate_dir"]),
            panda_address=str(panda.get("address", "")),
            panda_user=str(panda.get("user", "root")),
            bases={str(k): int(v) for k, v in raw.get("bases", {}).items()},
            place_directive=str(impl.get("place", "")),
            phys_opt_directive=str(impl.get("phys_opt", "")),
            route_directive=str(impl.get("route", "")),
            post_route_phys_opt=str(impl.get("post_route_phys_opt", "")),
        )

    @property
    def framework_dir(self) -> Path:
        """
        The pinned framework checkout (the whole repo).
        """

        return self.build_dir / "framework"

    @property
    def fpga_tree(self) -> Path:
        """
        The panda-fpga tree janus builds in: the framework with janus laid
        over it.
        """

        return self.framework_dir / self.framework_subdir

    def image_dir(self, version: str | None = None) -> Path:
        """
        Where a built image's outputs are collected.
        """

        return self.build_dir / "images" / (version or self.version)


# --- sync: fpga/modules from the upstream VHDL repo --------------------------


@dataclass(frozen=True)
class SourceFile:
    module: str
    source: str  # path in the upstream repo
    target: str  # path in fpga/modules/<module>


@dataclass(frozen=True)
class Override:
    module: str
    file: str
    pattern: str
    replace: str


@dataclass(frozen=True)
class Sources:
    upstream_name: str
    upstream_path: Path
    files: tuple[SourceFile, ...]
    overrides: tuple[Override, ...]

    @classmethod
    def load(cls, root: Path = ROOT) -> Sources:
        raw: dict[str, Any] = tomllib.loads(
            (root / "fpga" / "sources.toml").read_text()
        )
        files: list[SourceFile] = []
        overrides: list[Override] = []
        for module, spec in raw["modules"].items():
            for entry in spec.get("files", []):
                if isinstance(entry, str):
                    files.append(SourceFile(module, entry, f"hdl/{Path(entry).name}"))
                else:
                    files.append(
                        SourceFile(module, str(entry["from"]), str(entry["to"]))
                    )
            for o in spec.get("overrides", []):
                overrides.append(
                    Override(
                        module, str(o["file"]), str(o["pattern"]), str(o["replace"])
                    )
                )
        up = raw["upstream"]
        path = Path(str(up["path"]))
        return cls(
            str(up["name"]),
            path if path.is_absolute() else root / path,
            tuple(files),
            tuple(overrides),
        )


def _with_overrides(sources: Sources, f: SourceFile, text: str) -> str:
    for o in sources.overrides:
        if o.module != f.module or o.file != f.target:
            continue
        text, n = re.subn(o.pattern, o.replace, text)
        if n != 1:
            raise ValueError(
                f"{f.module}/{f.target}: override {o.pattern!r} matched {n} times"
            )
    return text


@dataclass
class SyncReport:
    upstream: Path
    commit: str
    dirty: bool
    changed: list[str] = field(default_factory=list[str])
    unchanged: int = 0
    missing: list[str] = field(default_factory=list[str])


def upstream_state(path: Path) -> tuple[str, bool]:
    """
    The upstream checkout's commit, and whether it has local changes.
    """

    def git(*args: str) -> str:
        return subprocess.run(
            ["git", "-C", str(path), *args], capture_output=True, text=True, check=True
        ).stdout.strip()

    try:
        return git("rev-parse", "HEAD"), bool(git("status", "--porcelain"))
    except (subprocess.CalledProcessError, FileNotFoundError):
        return "unknown", True


def sync(
    root: Path = ROOT, upstream: Path | None = None, check: bool = False
) -> SyncReport:
    """
    Copy every listed file from upstream into fpga/modules and apply the
    overrides. With 'check', change nothing: report what would change.
    """

    sources = Sources.load(root)
    up = upstream or sources.upstream_path
    commit, dirty = upstream_state(up)
    report = SyncReport(up, commit, dirty)
    modules = root / "fpga" / "modules"
    for f in sources.files:
        src = up / f.source
        if not src.is_file():
            report.missing.append(f.source)
            continue
        text = _with_overrides(sources, f, src.read_text())
        # 'sim' is not a module: fpga/sim holds models only the check uses.
        base = root / "fpga" if f.module == "sim" else modules
        dest = base / f.module / f.target
        if dest.is_file() and dest.read_text() == text:
            report.unchanged += 1
            continue
        report.changed.append(f"{f.module}/{f.target}")
        if not check:
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_text(text)
    if not check and not report.missing:
        (root / "fpga" / "SYNCED").write_text(
            f"upstream = {sources.upstream_name}\ncommit = {commit}\n"
            f"local_changes = {str(dirty).lower()}\n"
        )
    return report


def copy_tree(src: Path, dest: Path) -> None:
    """
    Replace 'dest' with a copy of 'src'.
    """

    if dest.exists():
        shutil.rmtree(dest)
    shutil.copytree(src, dest)


# --- stage: the framework at its pin, janus laid over it ----------------------


class ImageError(RuntimeError):
    """
    A build step could not go on; the message says what to do.
    """


def _git(*args: str, cwd: Path | None = None) -> str:
    result = subprocess.run(
        ["git", *args], cwd=cwd, capture_output=True, text=True, check=False
    )
    if result.returncode != 0:
        raise ImageError(f"git {' '.join(args)}: {result.stderr.strip()}")
    return result.stdout.strip()


def fetch_framework(cfg: BuildConfig) -> str:
    """
    The framework checkout at its pinned commit, cloned on first use and
    reset to the pin (janus's overlay removed) every time.
    """

    repo = cfg.framework_dir
    if not (repo / ".git").exists():
        repo.parent.mkdir(parents=True, exist_ok=True)
        _git("clone", "--no-checkout", cfg.framework_url, str(repo))
    try:
        _git("cat-file", "-e", f"{cfg.framework_commit}^{{commit}}", cwd=repo)
    except ImageError:
        _git("fetch", "origin", cwd=repo)
    # Exactly the pin, with janus's previous overlay (and anything else
    # left in the tree) removed.
    _git("reset", "--hard", cfg.framework_commit, cwd=repo)
    _git("clean", "-fdq", "--", cfg.framework_subdir, cwd=repo)
    return cfg.framework_commit


NN_PATHS = "nn_paths.vhd"


def nn_paths_vhdl(mem_dir: str) -> str:
    return (
        "-- Written by janus-motus image: where the NN block reads its weights.\n"
        "package nn_paths is\n"
        f'    constant NN_MEM_DIR : string := "{mem_dir}";\n'
        "end package nn_paths;\n"
    )


@dataclass(frozen=True)
class Staged:
    fpga_tree: Path
    framework_commit: str
    nn: str
    modules: tuple[str, ...]


def stage(cfg: BuildConfig, nn: str) -> Staged:
    """
    Fetch the framework at its pin and lay janus over it: every module in
    fpga/modules, the app, and network 'nn' from the library (its
    nn_consts.vhd beside the NN block's code, its weights in hdl/mem).
    """

    controller = cfg.root / "nn" / "controllers" / nn / "hdl"
    if not controller.is_dir():
        known = sorted(p.name for p in (cfg.root / "nn" / "controllers").iterdir())
        raise ImageError(f"No network {nn!r} in nn/controllers ({', '.join(known)})")
    commit = fetch_framework(cfg)
    tree = cfg.fpga_tree
    modules = sorted(p.name for p in (cfg.root / "fpga" / "modules").iterdir())
    for name in modules:
        copy_tree(cfg.root / "fpga" / "modules" / name, tree / "modules" / name)
    shutil.copy2(cfg.root / "fpga" / "apps" / f"{cfg.app}.app.ini", tree / "apps")
    hdl = tree / "modules" / "nn" / "hdl"
    shutil.copy2(controller / "nn_consts.vhd", hdl / "nn_consts.vhd")
    (hdl / "mem").mkdir(exist_ok=True)
    for mem in controller.glob("*.mem"):
        shutil.copy2(mem, hdl / "mem" / mem.name)
    # The build host writes its own absolute path here before Vivado runs.
    (hdl / NN_PATHS).write_text(nn_paths_vhdl(""))
    apply_implementation(cfg, tree)
    (cfg.build_dir / "stage.toml").write_text(
        f'framework = "{commit}"\nnn = "{nn}"\napp = "{cfg.app}"\n'
        f'version = "{cfg.version}"\nmodules = {list(modules)!r}\n'.replace("'", '"')
    )
    return Staged(tree, commit, nn, tuple(modules))


def staged_nn(cfg: BuildConfig) -> str:
    raw = tomllib.loads((cfg.build_dir / "stage.toml").read_text())
    return str(raw["nn"])


# --- check: everything that can be checked before Vivado ---------------------

# Blocks whose top entity the check compiles, by module (lqr_block needs
# VHDL-2019 interfaces GHDL lacks here; it is checked down to lqr_top).
CHECK_TOPS = {
    "lqr": "lqr_top",
    "brett_pid": "brett_pid",
    "servo_pid": "servo_pid",
    "nn": "nn_block",
}
SKIP_IN_CHECK = {"lqr_block.vhd"}


@dataclass
class CheckReport:
    config_d: Path
    bases: dict[str, int]
    problems: list[str] = field(default_factory=list[str])
    compiled: list[str] = field(default_factory=list[str])


# The framework's implementation steps (common/scripts/build_top.tcl), each
# on a line of its own, that janus's directives edit.
BUILD_TOP = "common/scripts/build_top.tcl"


def implementation_script(cfg: BuildConfig, text: str) -> str:
    """
    build_top.tcl with janus's directives: on placement, physical
    optimisation and routing, and a physical optimisation after routing.
    Refused if a step is not where janus expects it, so a framework update
    cannot drop them silently.
    """

    def directive(name: str) -> str:
        return f" -directive {name}" if name else ""

    lines = text.splitlines(keepends=True)
    edits = {
        "place_design": f"place_design{directive(cfg.place_directive)}\n",
        "phys_opt_design": f"phys_opt_design{directive(cfg.phys_opt_directive)}\n",
        # The framework makes every critical warning an error, so a route
        # that misses timing (Route 35-39) would stop the script before the
        # post-route pass could recover it. The framework's own check after
        # still refuses a design that misses.
        "route_design": (
            "set_msg_config -id {Route 35-39} -new_severity WARNING\n"
            if cfg.post_route_phys_opt
            else ""
        )
        + f"route_design{directive(cfg.route_directive)}\n"
        + (
            f"phys_opt_design{directive(cfg.post_route_phys_opt)}\n"
            if cfg.post_route_phys_opt
            else ""
        ),
    }
    for step, new in edits.items():
        found = [i for i, line in enumerate(lines) if line.strip() == step]
        if len(found) != 1:
            raise ImageError(
                f"{BUILD_TOP}: expected one bare '{step}' line, found "
                f"{len(found)}; janus's implementation directives need updating"
            )
        lines[found[0]] = new
    return "".join(lines)


def apply_implementation(cfg: BuildConfig, tree: Path) -> None:
    script = tree / BUILD_TOP
    script.write_text(implementation_script(cfg, script.read_text()))


def framework_env(cfg: BuildConfig) -> dict[str, str]:
    """
    The environment for running uv in the framework tree: its own venv
    under the build directory. The devcontainer points UV_PROJECT_ENVIRONMENT
    at janus's venv for every project, which would otherwise be replaced by
    the framework's.

    One venv per machine and user: a venv links to its maker's Python, and
    the devcontainer's (under its /root) is unreadable from the build host
    that shares this build directory.
    """

    import os
    import socket

    env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
    venv = cfg.build_dir / f"framework-venv-{socket.gethostname()}-{os.getuid()}"
    env["UV_PROJECT_ENVIRONMENT"] = str(venv.resolve())
    return env


def generate_app(cfg: BuildConfig, out: Path) -> Path:
    """
    The app's config_d, as the build would generate it (no Vivado):
    panda-fpga's own generator, in its own locked environment.
    """

    if out.exists():
        shutil.rmtree(out)
    result = subprocess.run(
        [
            "uv",
            "run",
            "--locked",
            "python",
            "-m",
            "common.python.generate_app",
            str(out),
            f"apps/{cfg.app}.app.ini",
        ],
        cwd=cfg.fpga_tree,
        capture_output=True,
        text=True,
        check=False,
        env=framework_env(cfg),
    )
    if result.returncode != 0:
        raise ImageError(f"generate_app failed:\n{result.stdout}\n{result.stderr}")
    return out / "config_d"


def compile_modules(cfg: BuildConfig, work: Path) -> list[str]:
    """
    GHDL: every staged module's HDL in one library, as Vivado compiles it,
    each block's top elaborated. Returns the problems.
    """

    if shutil.which("ghdl") is None:
        return ["ghdl is not installed: the HDL compile check did not run"]
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    flags = ["--std=08", "-frelaxed"]
    unisim = sorted((cfg.root / "fpga" / "sim" / "unisim").glob("*.vhd"))
    problems: list[str] = []

    def ghdl(*args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["ghdl", *args], cwd=work, capture_output=True, text=True, check=False
        )

    r = ghdl("-a", *flags, "--work=unisim", *map(str, unisim))
    if r.returncode != 0:
        return [f"unisim models: {r.stderr.strip()}"]
    sources = [
        str(p)
        for m in CHECK_TOPS
        for p in sorted((cfg.fpga_tree / "modules" / m / "hdl").glob("*.vhd"))
        if p.name not in SKIP_IN_CHECK
    ]
    r = ghdl("-i", *flags, *sources)
    if r.returncode != 0:
        return [f"import: {r.stderr.strip()}"]
    for module, top in CHECK_TOPS.items():
        r = ghdl("-m", *flags, top)
        if r.returncode != 0:
            errors = [e for e in r.stderr.splitlines() if ":error:" in e]
            problems.append(f"{module} ({top}): " + "; ".join(errors[:5]))
    return problems


def check(cfg: BuildConfig, rig_toml: Path | None = None) -> CheckReport:
    """
    The staged tree, before any Vivado: the generated config_d (block bases
    as janus expects them), every module's HDL compiled together, and the
    rig's fields against the new image.
    """

    from janus_motus.rig.board import Board

    out = generate_app(cfg, cfg.build_dir / "check" / "app")
    board = Board.from_config_d(out, f"{cfg.app}-{cfg.version}")
    bases = {n: b.base for n, b in board.blocks.items() if b.base is not None}
    report = CheckReport(out, bases)
    for block, want in cfg.bases.items():
        if bases.get(block) != want:
            report.problems.append(
                f"{block} is at base {bases.get(block)}, janus expects {want}"
            )
    report.problems += compile_modules(cfg, cfg.build_dir / "check" / "ghdl")
    report.compiled = list(CHECK_TOPS.values())
    if rig_toml is not None:
        from dataclasses import replace

        from janus_motus.rig import RigSpec

        rig = replace(RigSpec.from_toml(rig_toml), board=board)
        report.problems += rig.board_problems()
    return report


# --- fpga and rootfs: the build host's steps ----------------------------------


def _run_logged(
    cmd: list[str], cwd: Path, log: Path, env: dict[str, str] | None = None
) -> int:
    """
    Run 'cmd', its output into 'log' (appended), return its exit code.
    """

    import os

    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open("a") as out:
        out.write(f"\n$ {' '.join(cmd)}\n")
        out.flush()
        return subprocess.run(
            cmd,
            cwd=cwd,
            stdout=out,
            stderr=subprocess.STDOUT,
            env=env if env is not None else dict(os.environ),
            check=False,
        ).returncode


def fpga_problems(cfg: BuildConfig) -> list[str]:
    problems: list[str] = []
    if not Path(cfg.vivado_settings).is_file():
        problems.append(
            f"No Vivado here ({cfg.vivado_settings}): run `image fpga` on the "
            "build host"
        )
    if shutil.which("make") is None:
        problems.append("make is not installed")
    if not (cfg.build_dir / "stage.toml").is_file():
        problems.append("Nothing staged: run `janus-motus image stage` first")
    return problems


def worst_slack(log_text: str) -> float | None:
    """
    WNS (ns) from Vivado's timing summary in a build log, or None if absent.
    """

    lines = log_text.splitlines()
    for i, line in enumerate(lines):
        if "WNS(ns)" in line:
            for later in lines[i + 1 : i + 6]:
                words = later.replace("|", " ").split()
                if words and re.fullmatch(r"-?\d+\.\d+", words[0]):
                    return float(words[0])
    return None


def fpga(cfg: BuildConfig) -> Path:
    """
    Vivado on the build host: the staged tree's bitstream and config_d,
    collected into build/images/<version>/ with the timing checked.
    """

    problems = fpga_problems(cfg)
    if problems:
        raise ImageError("; ".join(problems))
    tree = cfg.fpga_tree.resolve()
    vivado_build = (cfg.build_dir / "vivado").resolve()
    (tree / "CONFIG").write_text(
        "# Written by janus-motus image fpga.\n"
        f"BUILD_DIR = {vivado_build}\n"
        f"APP_NAME = {cfg.app}\n"
        f"VIVADO_VER = {cfg.vivado_version}\n"
        f"export VIVADO = {cfg.vivado_settings}\n"
    )
    mem = tree / "modules" / "nn" / "hdl" / "mem"
    (tree / "modules" / "nn" / "hdl" / NN_PATHS).write_text(nn_paths_vhdl(f"{mem}/"))
    out = cfg.image_dir()
    log = out / "fpga.log"
    # One run per log: a failed run's errors must not read as this one's.
    if log.is_file():
        log.replace(out / "fpga.prev.log")
    code = _run_logged(
        [
            "uv",
            "run",
            "--locked",
            "make",
            f"GIT_VERSION={cfg.version}",
            f"APP_NAME={cfg.app}",
            "carrier_fpga",
        ],
        tree,
        log,
        env=framework_env(cfg),
    )
    if code != 0:
        raise ImageError(f"The FPGA build failed (exit {code}); see {log}")
    return collect(cfg)


def collect(cfg: BuildConfig) -> Path:
    """
    The last Vivado run's bitstream and config_d into build/images/<version>/,
    only if its routed timing is met: Vivado's own verdict and a WNS >= 0
    from the post-route timing summary.
    """

    built = (cfg.build_dir / "vivado").resolve() / "apps" / cfg.app
    report = built / "FPGA" / "post_route_timing_summary.rpt"
    text = report.read_text() if report.is_file() else ""
    slack = worst_slack(text)
    met = "All user specified timing constraints are met" in text
    if slack is None or slack < 0.0 or not met:
        raise ImageError(
            f"Timing {'not found' if slack is None else f'WNS {slack} ns'}"
            f"{'' if met else ', constraints not met'} in {report}: the "
            "bitstream must not be flashed"
        )
    bitstream = built / "FPGA" / "panda_top.bin"
    if not bitstream.is_file() or bitstream.stat().st_mtime < report.stat().st_mtime:
        raise ImageError(f"No bitstream from the run that wrote {report}")
    out = cfg.image_dir()
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy2(bitstream, out / "panda_top.bin")
    copy_tree(built / "autogen" / "config_d", out / "config_d")
    (out / "fpga.toml").write_text(
        f'version = "{cfg.version}"\nwns_ns = {slack}\nnn = "{staged_nn(cfg)}"\n'
    )
    return out


TIMING_TCL = """\
# Written by janus-motus image timing: every failing path, one per endpoint,
# and where the chip's cells go, block by block.
open_checkpoint {dcp}
report_utilization -hierarchical -hierarchical_depth 4 -file {util}
set paths [get_timing_paths -max_paths 100000 -nworst 1 -slack_lesser_than 0]
set f [open {csv} w]
puts $f "slack,levels,start,end"
foreach p $paths {{
    set slack [get_property SLACK $p]
    set levels [get_property LOGIC_LEVELS $p]
    set start [get_property STARTPOINT_PIN $p]
    puts $f "$slack,$levels,$start,[get_property ENDPOINT_PIN $p]"
}}
close $f
"""

CHECKPOINTS = ("post_route.dcp", "post_place.dcp", "post_synth.dcp")


@dataclass(frozen=True)
class TimingGroup:
    module: str  # hierarchy prefix the paths end in
    paths: int
    worst_ns: float
    max_levels: int


def timing_groups(csv_text: str, depth: int = 6) -> list[TimingGroup]:
    """
    Failing paths grouped by the first 'depth' levels of their endpoint's
    hierarchy, worst first.
    """

    groups: dict[str, list[tuple[float, int]]] = {}
    for line in csv_text.splitlines()[1:]:
        parts = line.split(",")
        if len(parts) < 4:
            continue
        slack, levels, _start, end = parts[0], parts[1], parts[2], parts[3]
        cells = end.split("/")[:-2]  # drop the register and its pin
        key = "/".join(cells[:depth]) or end
        groups.setdefault(key, []).append((float(slack), int(levels or 0)))
    out = [
        TimingGroup(k, len(v), min(s for s, _ in v), max(n for _, n in v))
        for k, v in groups.items()
    ]
    return sorted(out, key=lambda g: g.worst_ns)


def timing(cfg: BuildConfig) -> tuple[Path, list[TimingGroup]]:
    """
    On the build host: every failing path of the last Vivado run (its newest
    checkpoint) into build/images/<version>/timing.csv, grouped by module.
    """

    if not Path(cfg.vivado_settings).is_file():
        raise ImageError(
            f"No Vivado here ({cfg.vivado_settings}): run `image timing` on the "
            "build host"
        )
    fpga_dir = (cfg.build_dir / "vivado" / "apps" / cfg.app / "FPGA").resolve()
    dcp = next((fpga_dir / c for c in CHECKPOINTS if (fpga_dir / c).is_file()), None)
    if dcp is None:
        raise ImageError(f"No Vivado checkpoint in {fpga_dir}: run `image fpga` first")
    out = cfg.image_dir()
    out.mkdir(parents=True, exist_ok=True)
    csv = (out / "timing.csv").resolve()
    tcl = (out / "timing.tcl").resolve()
    util = (out / "utilisation.rpt").resolve()
    tcl.write_text(TIMING_TCL.format(dcp=dcp, csv=csv, util=util))
    code = _run_logged(
        [
            "bash",
            "-c",
            f"source '{cfg.vivado_settings}' && vivado -mode batch -nojournal "
            f"-nolog -source '{tcl}'",
        ],
        out,
        out / "timing.log",
    )
    if code != 0 or not csv.is_file():
        raise ImageError(
            f"Vivado's timing report failed (exit {code}); see {out / 'timing.log'}"
        )
    return csv, timing_groups(csv.read_text())


KAS_YML = """\
# Written by janus-motus image rootfs: the PandA image with janus's layer.
header:
  version: 16
  includes:
    - repo: meta-panda
      file: kas.yml

repos:
  meta-panda:
    url: https://github.com/PandABlocks/meta-panda
    branch: main
    commit: {meta_panda}

  # meta-panda's kas.yml leaves 'meta-custom' empty, which kas takes to be
  # the repo the kas file is in (janus here, not a layer). janus's layer
  # fills that slot, as meta-custom did in the lqr-bridge builds. Relative
  # to the kas work directory.
  meta-custom:
    path: {layer}
"""

# meta-panda as the 0.1.x images were built against.
META_PANDA_COMMIT = "b47d9de0ff230780d00b76c031be08b392c80a66"


def rootfs_problems(cfg: BuildConfig) -> list[str]:
    problems: list[str] = []
    if shutil.which("podman") is None and shutil.which("docker") is None:
        problems.append(
            "No podman or docker here: run `image rootfs` on the build host"
        )
    if not (cfg.image_dir() / "panda_top.bin").is_file():
        problems.append(f"No bitstream for {cfg.version}: run `image fpga` first")
    for name in ("dl_dir", "sstate_dir"):
        if not Path(getattr(cfg, name)).is_dir():
            problems.append(
                f"The Yocto cache {name} ({getattr(cfg, name)}) is not here"
            )
    return problems


def rootfs(cfg: BuildConfig) -> Path:
    """
    kas on the build host: the image with this version's bitstream and
    config_d in janus's layer. Collects rootfs.squashfs and its md5.
    """

    problems = rootfs_problems(cfg)
    if problems:
        raise ImageError("; ".join(problems))
    out = cfg.image_dir()
    yocto = cfg.build_dir / "yocto"
    work = (yocto / "work").resolve()
    work.mkdir(parents=True, exist_ok=True)
    # kas resolves a repo's relative path against its work directory (/work
    # in kas-container), so janus's layer lives there.
    layer = work / "meta-janus"
    copy_tree(cfg.root / "image" / "meta-janus", layer)
    files = layer / "recipes-panda" / "panda-fpga-lqr" / "files"
    shutil.copy2(out / "panda_top.bin", files / "panda_top.bin")
    copy_tree(out / "config_d", files / "config_d")
    kas = yocto / "kas.yml"
    kas.write_text(
        KAS_YML.format(
            meta_panda=META_PANDA_COMMIT, layer=layer.relative_to(work).as_posix()
        )
    )
    code = _run_logged(
        [
            str(cfg.root / "image" / "kas-container"),
            "build",
            str(kas.relative_to(cfg.root)),
        ],
        cfg.root,
        out / "rootfs.log",
        env={
            **framework_env(cfg),
            "DL_DIR": cfg.dl_dir,
            "SSTATE_DIR": cfg.sstate_dir,
            "KAS_IMAGE_VERSION": cfg.kas_image_version,
            "KAS_WORK_DIR": str(work),
        },
    )
    if code != 0:
        raise ImageError(
            f"The image build failed (exit {code}); see {out / 'rootfs.log'}"
        )
    squash = (
        work / "build" / "tmp" / "deploy" / "images" / "pandabox" / "rootfs.squashfs"
    )
    if not squash.is_file():
        raise ImageError(f"No {squash} after the build; see {out / 'rootfs.log'}")
    shutil.copy2(squash, out / "rootfs.squashfs")
    (out / "rootfs.squashfs.md5").write_text(md5(out / "rootfs.squashfs") + "\n")
    return out / "rootfs.squashfs"


def md5(path: Path) -> str:
    import hashlib

    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# --- flash and verify: anywhere that reaches the board ------------------------


def ssh_target(cfg: BuildConfig) -> str:
    return f"{cfg.panda_user}@{cfg.panda_address}"


SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]


# The PandA's root is the image under an overlay whose writable layer persists
# across reboots (/boot/changes.ext4).
OVERLAY_UPPER = "/tmp/.changes/upper"


def flash_commands(cfg: BuildConfig, version: str) -> list[list[str]]:
    """
    The rootfs swap, in the only safe order: copy to a new
    name, check its md5 on the board, keep the running one as .prev, swap,
    sync, reboot. Never remove the running rootfs first: a failed copy then
    leaves a board that cannot boot.
    """

    image = cfg.image_dir(version) / "rootfs.squashfs"
    want = (cfg.image_dir(version) / "rootfs.squashfs.md5").read_text().split()[0]
    target = ssh_target(cfg)
    swap = (
        f'test "$(md5sum /boot/rootfs.squashfs.new | cut -d" " -f1)" = "{want}" '
        "&& cp /boot/rootfs.squashfs /boot/rootfs.squashfs.prev "
        "&& mv /boot/rootfs.squashfs.new /boot/rootfs.squashfs "
        # Anything edited on the board under the app's directory lives in the
        # persistent overlay and would hide the new image's files: a 0.1.x
        # hand-edited config_d/description kept 0.2.0's server from starting
        # (2026-12-08). The upper layer itself, not the merged path (a delete
        # there leaves a whiteout hiding the image's file too).
        f"&& rm -rf {OVERLAY_UPPER}/opt/share/panda-fpga-{cfg.app} && sync"
    )
    return [
        [
            "scp",
            "-o",
            "BatchMode=yes",
            str(image),
            f"{target}:/boot/rootfs.squashfs.new",
        ],
        [*SSH, target, swap],
        [*SSH, target, "reboot"],
    ]


def flash(cfg: BuildConfig, version: str, echo: Any = print) -> None:
    image = cfg.image_dir(version) / "rootfs.squashfs"
    if not image.is_file():
        raise ImageError(f"No {image}: build it with `image rootfs` first")
    if (
        md5(image)
        != (cfg.image_dir(version) / "rootfs.squashfs.md5").read_text().split()[0]
    ):
        raise ImageError(f"{image} does not match its recorded md5: rebuild it")
    for cmd in flash_commands(cfg, version):
        echo("$ " + " ".join(cmd))
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if result.returncode != 0 and cmd[-1] != "reboot":
            raise ImageError(
                f"{' '.join(cmd[:2])} failed ({result.returncode}): "
                f"{result.stderr.strip()} -- the board still runs its old rootfs"
            )


async def verify(
    cfg: BuildConfig, version: str, panda: Any, rig_toml: Path | None = None
) -> tuple[list[str], list[str]]:
    """
    The board is the image just built: its FPGA version, its blocks and
    fields field for field, and (with a rig) every command output idle.
    Returns (lines, problems).
    """

    from janus_motus.rig.board import Board, live_differences

    lines: list[str] = []
    problems: list[str] = []
    idn = " ".join(await panda.query("*IDN?"))
    lines.append(f"*IDN? {idn}")
    if f"FPGA: {version} " not in idn + " ":
        problems.append(f"The board's FPGA is not {version}: {idn}")
    config_d = cfg.image_dir(version) / "config_d"
    if not (config_d / "config").is_file():
        problems.append(f"No built config_d for {version} ({config_d})")
        return lines, problems
    board = Board.from_config_d(config_d, f"{cfg.app}-{version}")
    diffs = await live_differences(board, panda.query)
    problems += diffs
    if not diffs:
        lines.append(f"Every block and field matches {board.name}.")
    if rig_toml is not None:
        from janus_motus.rig import RigSpec

        rig = RigSpec.from_toml(rig_toml)
        for axis in rig.axes:
            if axis.dac is None:
                continue
            source = await panda.get(axis.dac)
            # Idle is zero, or for the PID's axis the PID's (reset) output.
            idle = {"ZERO"}
            pid = rig.pid
            if pid is not None and axis.encoder == pid.feedback_source:
                idle |= {pid.output_field, board.resolve(pid.output_field)}
            if source not in idle:
                problems.append(
                    f"{axis.dac} is {source}, not ZERO: set it before the CK3M "
                    "passes it to the amplifier"
                )
    return lines, problems


def steps(cfg: BuildConfig, nn: str, rig: str = "examples/rig.toml") -> list[str]:
    """
    The whole build, step by step, with where each one runs.
    """

    v = cfg.version
    run = "uv run janus-motus image"
    return [
        f"Building {cfg.app} {v} with network {nn}.",
        "",
        "In the devcontainer (or anywhere):",
        f"  1. {run} sync --check",
        "     Are fpga/modules current with the VHDL repo?",
        f"  2. {run} stage --nn {nn}",
        f"  3. {run} check --rig {rig}",
        "     Block bases, every module's HDL compiled, the rig fits (no Vivado).",
        "",
        "On the build host, in the same janus checkout (Vivado and podman are there):",
        f"  4. {run} fpga",
        f"     Vivado, about 40 min; progress in build/images/{v}/fpga.log.",
        f"  5. {run} rootfs",
        f"     Yocto (hours the first time); build/images/{v}/rootfs.log.",
        "",
        "Back anywhere that reaches the board:",
        "  6. Kill the CK3M motors first (#1..3k): reloading the FPGA stops the",
        "     PandA answering the CK3M's encoder reads.",
        f"  7. {run} flash",
        "     md5-checked swap; the old rootfs is kept as .prev; reboots.",
        f"  8. {run} verify --rig {rig}",
        "     The FPGA version, every block and field, the outputs idle.",
        f"  9. uv run janus-motus board import build/images/{v}/config_d {cfg.app}-{v}",
        f"     then point the rig's board at ../boards/{cfg.app}-{v} and run",
        f"     uv run janus-motus board check {rig} --live",
        "",
        "Bump 'version' in fpga/build.toml for every bitstream: the version *IDN?",
        "reports is the proof the new image took.",
    ]
