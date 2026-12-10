"""Repository rule for an asset bundle built outside Bazel, given by path.

For bundles that are not published anywhere Bazel can download them from,
such as the RealSense driver (services/realsense_driver/build_bundle.sh). The
path comes from an environment variable (`--repo_env=<env>=<path>`), and the
repository exports it as `@<name>//:<filename>`.

When the variable is unset or the file is missing, `@<name>//:<filename>` is
a genrule that fails with a message naming the variable: analysis (and so
`bazel build --nobuild //...`) still passes, and only a build that uses the
bundle fails.
"""

def _local_bundle_impl(rctx):
    path = rctx.getenv(rctx.attr.env)
    filename = rctx.attr.filename
    if path and rctx.path(path).exists:
        rctx.symlink(path, filename)
        rctx.file(
            "BUILD.bazel",
            content = """package(default_visibility = ["//visibility:public"])

exports_files(["{filename}"])
""".format(filename = filename),
        )
        return

    message = "{filename}: set --repo_env={env}=<path to the bundle>{found}".format(
        env = rctx.attr.env,
        filename = filename,
        found = " ({} does not exist)".format(path) if path else "",
    )
    rctx.file(
        "BUILD.bazel",
        content = """package(default_visibility = ["//visibility:public"])

genrule(
    name = "missing_bundle",
    outs = ["{filename}"],
    cmd = "echo '{message}' >&2; exit 1",
)
""".format(filename = filename, message = message),
    )

local_bundle = repository_rule(
    implementation = _local_bundle_impl,
    attrs = {
        "env": attr.string(
            mandatory = True,
            doc = "Environment variable holding the bundle's path",
        ),
        "filename": attr.string(
            mandatory = True,
            doc = "File name the repository exports the bundle under",
        ),
    },
)
