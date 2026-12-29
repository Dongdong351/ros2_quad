#!/usr/bin/env python3
"""lidar_localization_ros2's quickstart.py with our localizer parameters. Same arguments (--dry-run too).

quickstart.py rewrites its parameter file on every start and has no flag for these values.
Used by scripts/run_localization.sh. Check without ROS: localization_quickstart.py --self-test
"""
import inspect
import sys
from pathlib import Path

# Parameters quickstart.py writes, with another value.
OVERRIDES = {
    # With min_inlier_ratio (below) the score is (1 - inlier ratio) / 0.2: 0 = every point fits, over 1 = rejected.
    "score_threshold": 1.0,
    # Ask for a new global search after 15 s without an accepted scan and 50 rejected in a row (defaults 30 s and 200):
    # the package's own preset for a legged robot with a Mid-360 (param/mid360_legged.yaml). On 2026-12-26 the defaults
    # never fired while the pose was wrong for over a minute (153 rejects in a row at most); with a right pose our logs
    # of 2026-12-22..26 have at most 30-33 in a row.
    "reinitialization_trigger_gap_scale_sec": 15.0,
    "reinitialization_trigger_reject_streak_scale": 50.0,
    # Profile value 0.25. Offline replay 2026-12-26: localizer CPU -39%, pose within 2.5 cm (95%) of the 0.25 m result.
    "voxel_leaf_size": 0.5,
}
# Parameters the localizer has but quickstart.py does not write.
ADDED = {
    # Default 0 (off). A scan is accepted when at least this share of its points lies within 0.5 m of the map. Map
    # office_1222, 2026-12-26: 0.92 or more over a whole replayed walk (0 of 1460 scans rejected), 0.44-0.46 at a pose
    # 0.9 m off on the robot. The mean squared distance (fitness) used before cannot tell them apart: 0.5-1.2 at a right
    # pose in a weakly mapped area, 0.86-1.0 at the wrong one.
    # shortcut: one map, one bag, one wrong pose. People close to the robot lower the ratio: re-check with a crowd and on
    # a new site.
    "min_inlier_ratio": 0.8,
    # Default false: the local map (80 m around the robot, rebuilt every 10 m walked) is rebuilt inside the scan callback.
    # Map factory_3f (2.7 M points, all of it within 80 m), 2026-12-29 on the robot: each rebuild blocked the localizer
    # for 1.8 s, the safety gate stopped Nav2 (cloud input timeout 1.0 s) and Nav2 dropped its path, 5 times in one 45 m
    # drive. With true the next local map is built in the background while scans align against the old one.
    "local_map_async_rebuild": True,
}


def fail(reason):
    sys.exit(f"localization_quickstart: {reason}. Not starting: a wrong pose would be tracked as right. "
             "Was lidar_localization_ros2 updated?")


def apply_overrides(params):
    """A copy of params with our values. Each override must replace an existing value of the same type (ROS checks types)."""
    if not isinstance(params, dict):
        fail("make_params did not return a dict")
    for key, value in OVERRIDES.items():
        if key not in params:
            fail(f"the package does not generate the parameter '{key}'")
        if type(params[key]) is not type(value):
            fail(f"'{key}' is now a {type(params[key]).__name__}, not a {type(value).__name__}")
    for key in ADDED:
        if key in params:
            fail(f"the package now writes '{key}' itself: move it from ADDED to OVERRIDES")
    return {**params, **OVERRIDES, **ADDED}


def check_declared(library):
    """Stop unless the localizer knows every ADDED name: ROS ignores an unknown name in a parameter file silently.

    library: the content of the localizer's installed library, the code that will run. It holds the full name of each
    parameter as a string of its own. If a compiler ever stores a name differently, this stops the start.
    """
    for key in ADDED:
        if b"\0" + key.encode() + b"\0" not in library:
            fail(f"the installed localizer has no parameter '{key}'")


def install_hook(config_tool, applied):
    """Make config_tool.make_params return our values; `applied` gets an entry when that happened."""
    make_params = getattr(config_tool, "make_params", None)
    if not callable(make_params) or list(inspect.signature(make_params).parameters) != ["args"]:
        fail("make_params(args) is missing or has changed")

    def with_overrides(args):
        params = apply_overrides(make_params(args))
        applied.append(True)
        return params
    config_tool.make_params = with_overrides


def main():
    package = "lidar_localization_ros2"
    try:
        from ament_index_python.packages import get_package_prefix
        lib = Path(get_package_prefix(package)) / "lib"
        library = (lib / "liblidar_localization_component.so").read_bytes()
        sys.path.insert(0, str(lib / package))
        import quickstart
    except Exception as error:  # not built, not sourced, or moved
        fail(f"cannot load {package} ({type(error).__name__}: {error})")
    check_declared(library)

    applied = []
    if not hasattr(quickstart, "config_tool") or not hasattr(quickstart, "os"):
        fail("quickstart.py has changed")
    install_hook(quickstart.config_tool, applied)
    execvp = quickstart.os.execvp

    def checked_execvp(file, args):  # quickstart's last step: it becomes `ros2 launch`
        if not applied:
            fail("quickstart.py did not use make_params")
        execvp(file, args)
    quickstart.os.execvp = checked_execvp
    print("Overrides:     " + ", ".join(f"{k}={v}" for k, v in {**OVERRIDES, **ADDED}.items()), flush=True)
    return quickstart.main()


def self_test():
    from types import SimpleNamespace

    def fails(function, *args):
        try:
            function(*args)
        except SystemExit as error:
            return isinstance(error.code, str)  # a message, so exit code 1
        return False

    sample = {**{key: 1.0 for key in OVERRIDES}, "other": "kept"}
    expected = {**OVERRIDES, **ADDED, "other": "kept"}
    sample["score_threshold"] = 6.0
    assert apply_overrides(sample) == expected
    assert sample["score_threshold"] == 6.0  # the input is not changed
    for key in OVERRIDES:
        assert fails(apply_overrides, {k: v for k, v in sample.items() if k != key}), key
        assert fails(apply_overrides, {**sample, key: 1}), key
    assert fails(apply_overrides, None)
    for key in ADDED:
        assert fails(apply_overrides, {**sample, key: 0.0}), key
    names = b"\0" + b"\0".join(key.encode() for key in ADDED) + b"\0"
    check_declared(names)
    assert fails(check_declared, b"\0seed_confirmation_min_inlier_ratio\0min_inlier_ratio must be\0")  # only part of a string

    applied = []
    tool = SimpleNamespace(make_params=lambda args: dict(sample))
    install_hook(tool, applied)
    assert not applied and tool.make_params(None) == expected and applied
    assert fails(install_hook, SimpleNamespace(), [])
    assert fails(install_hook, SimpleNamespace(make_params=lambda args, extra: {}), [])
    print("self-test OK")


if __name__ == "__main__":
    sys.exit(self_test() if sys.argv[1:] == ["--self-test"] else main())
