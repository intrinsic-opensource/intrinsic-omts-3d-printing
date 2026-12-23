"""A target that fails analysis with a message, for invalid flag combinations.

Selected into a solution's assets under the config_setting of a combination of
flags the solution refuses, it stops the build at analysis with `message`,
where a select with no default and no matching branch would do the same but
also fail any reader of the BUILD that evaluates the select for a default
build (tests/unit/root_build.py). Tag it "manual", so `//...` skips it.
"""

def _invalid_flags_impl(ctx):
    fail(ctx.attr.message)

invalid_flags = rule(
    implementation = _invalid_flags_impl,
    attrs = {
        "message": attr.string(
            mandatory = True,
            doc = "Why the flags are refused, and what to use instead.",
        ),
    },
    doc = "Fails analysis with `message`.",
)
