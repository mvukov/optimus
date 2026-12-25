""" Defines commonly used Python macros.
"""

load("@optimus_pip_deps//:requirements.bzl", "requirement")
load("@rules_python//python:py_test.bzl", "py_test")
load("@rules_python//python/entry_points:py_console_script_binary.bzl", "py_console_script_binary")

def pytest_test(name, srcs, size = "small", **kwargs):
    """ Defines a Python test run by pytest via pytest-bazel.

    See https://github.com/aignas/pytest-bazel. Test files don't need a main
    (`if __name__ == '__main__': ...`). pytest also runs unittest-based tests.

    Args:
        name: A unique target name.
        srcs: Test files to be run by pytest.
        size: The test size.
        **kwargs: Forwarded to the underlying py_test, e.g. deps, data and args
            (additional pytest args).
    """

    # Pass test files to pytest: as data, and their paths as the first args.
    args = ["$(rootpaths {})".format(src) for src in srcs] + kwargs.pop("args", [])
    data = srcs + kwargs.pop("data", [])
    py_console_script_binary(
        name = name,
        size = size,
        args = args,
        binary_rule = py_test,
        data = data,
        pkg = requirement("pytest-bazel"),
        script = "pytest_bazel",
        **kwargs
    )
