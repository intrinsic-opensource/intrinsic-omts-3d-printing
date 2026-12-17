"""Repository rule for an asset bundle built outside Bazel, given by path.

For bundles that are not published anywhere Bazel can download them from,
such as the RealSense driver (services/realsense_driver/build_bundle.sh). The
path comes from an environment variable (`--repo_env=<env>=<path>`), and the
repository exports it as `@<name>//:<filename>`.

The path must be absolute and name a file (build_bundle.sh writes the bundle
into an output directory: pass the .tar inside it, not the directory). If
`<env>_SHA256` is set, or a `<path>.sha256` file sits next to the bundle (as
build_bundle.sh writes it), the bundle's SHA-256 must match it; the file holds
the digest, optionally followed by a file name, as `sha256sum` prints it (BSD's
`SHA256 (<file>) = <digest>` works too). A .sha256 file without a 64-hex-digit
digest in it (empty, truncated) is an error, not a skipped check.

The rule watches the bundle (and its .sha256 file), so building the bundle
after a build without it, or rebuilding it, refreshes the repository on the
next build without `bazel clean --expunge`.

When the variable is unset or the bundle is unusable (missing, relative path,
a directory, a digest that does not match), `@<name>//:<filename>` is a
genrule that fails with a message saying why: analysis (and so
`bazel build --nobuild //...`) still passes, and only a build that uses the
bundle fails.
"""

def _sha256_of(rctx, path):
    for cmd in (["sha256sum", path], ["shasum", "-a", "256", path]):
        result = rctx.execute(cmd)
        if result.return_code == 0:
            return result.stdout.split(" ")[0].strip()
    return None

def _digest_in(text):
    """Returns the first 64-hex-digit token of `text`, or None.

    Reads sha256sum's "<digest>  <file>" and BSD's "SHA256 (<file>) = <digest>".
    """
    for ws in ("\t", "\n", "\r"):
        text = text.replace(ws, " ")
    for token in text.split(" "):
        if len(token) == 64 and all([c in "0123456789abcdefABCDEF" for c in token.elems()]):
            return token.lower()
    return None

def _problem(rctx, path):
    """Returns why the bundle at `path` cannot be used, or None."""
    env = rctx.attr.env
    if not path.startswith("/"):
        return "{} must be an absolute path to the bundle file, got '{}' (a relative path or ~ would be resolved against the repository)".format(env, path)
    bundle = rctx.path(path)

    # Watch before the existence check, so that a stub made while the bundle
    # does not exist yet is refreshed once it does.
    rctx.watch(bundle)
    if not bundle.exists:
        return "{} does not exist".format(path)
    if bundle.is_dir:
        return "{} is a directory: {} must name the bundle file inside it".format(path, env)

    sha_env = env + "_SHA256"
    text = rctx.getenv(sha_env)
    source = sha_env
    if not text:
        text = None
        sibling = rctx.path(path + ".sha256")
        rctx.watch(sibling)
        if sibling.exists:
            text = rctx.read(sibling)
            source = path + ".sha256"
    if text != None:
        # A digest source that is there but holds no digest (an empty or
        # truncated file) fails, rather than silently skipping the check.
        expected = _digest_in(text)
        if expected == None:
            return "{} holds no SHA-256 (64 hex digits): rebuild the bundle, fix {} or remove it".format(source, source)
        actual = _sha256_of(rctx, path)
        if actual == None:
            return "cannot compute the SHA-256 of {} (needs sha256sum or shasum)".format(path)
        if actual.lower() != expected:
            return "{} has SHA-256 {}, but {} says {}: rebuild the bundle or fix {}".format(path, actual, source, expected, source)
    return None

def _local_bundle_impl(rctx):
    path = rctx.getenv(rctx.attr.env)
    filename = rctx.attr.filename
    problem = _problem(rctx, path) if path else None
    if path and not problem:
        rctx.symlink(path, filename)
        rctx.file(
            "BUILD.bazel",
            content = """package(default_visibility = ["//visibility:public"])

exports_files(["{filename}"])
""".format(filename = filename),
        )
        return

    message = "{filename}: {why}".format(
        filename = filename,
        why = problem or "set --repo_env={}=<absolute path to the bundle file>".format(rctx.attr.env),
    )

    # The message goes through a file, not into the genrule's command, so any
    # character in it (quotes, $, backticks) is safe.
    rctx.file("message.txt", message + "\n")
    rctx.file(
        "BUILD.bazel",
        content = """package(default_visibility = ["//visibility:public"])

genrule(
    name = "missing_bundle",
    srcs = ["message.txt"],
    outs = ["{filename}"],
    cmd = "cat $(location message.txt) >&2; exit 1",
)
""".format(filename = filename),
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
