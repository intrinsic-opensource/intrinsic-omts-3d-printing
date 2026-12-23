"""Builds the PrusaLink service config from Bazel flags (see //:printer_url)."""

load("@bazel_skylib//rules:common_settings.bzl", "BuildSettingInfo")

def _impl(ctx):
    if ctx.attr.errors:
        fail("Unusable printer profiles (fix or delete them, then deploy again):\n  " + "\n  ".join(ctx.attr.errors))
    out = ctx.actions.declare_file(ctx.label.name + ".textproto")
    lines = [
        "# proto-file: google/protobuf/any.proto",
        "# proto-message: google.protobuf.Any",
        "",
        "[type.googleapis.com/omts.prusalink.PrusaLinkConfig] {",
        "  timeout_seconds: 5.0",
        "  enable_job_commands: %s" % (
            "true" if ctx.attr.job_commands[BuildSettingInfo].value else "false"
        ),
    ]
    unload = ctx.attr.unload_bed_max_c[BuildSettingInfo].value
    if unload:
        lines.append("  unload_bed_max_c: %s" % float(unload))
    bed_z = ctx.attr.unload_bed_z_mm[BuildSettingInfo].value if ctx.attr.unload_bed_z_mm else ""
    if bed_z:
        if float(bed_z) <= 0 or float(bed_z) > 270:
            fail("--//:printer_unload_bed_z_mm must be in (0, 270] mm (PrusaLink axis_z), got " + bed_z)
        lines.append("  unload_bed_z_mm: %s" % float(bed_z))
    for field, setting, literal in (
        ("printer_url", ctx.attr.printer_url, ctx.attr.printer_url_value),
        ("username", ctx.attr.username, ctx.attr.username_value),
        ("password", ctx.attr.password, ctx.attr.password_value),
    ):
        # A literal (a registered printer) wins over the flag.
        value = literal or (setting[BuildSettingInfo].value if setting else "")
        if value:
            lines.append("  %s: %s" % (field, json.encode(value)))
    lines.append("}")
    ctx.actions.write(out, "\n".join(lines) + "\n")
    return DefaultInfo(files = depset([out]))

prusalink_config = rule(
    implementation = _impl,
    attrs = {
        "errors": attr.string_list(),
        "job_commands": attr.label(providers = [BuildSettingInfo]),
        "password": attr.label(providers = [BuildSettingInfo]),
        "password_value": attr.string(),
        "printer_url": attr.label(providers = [BuildSettingInfo]),
        "printer_url_value": attr.string(),
        "unload_bed_max_c": attr.label(providers = [BuildSettingInfo]),
        "unload_bed_z_mm": attr.label(providers = [BuildSettingInfo]),
        "username": attr.label(providers = [BuildSettingInfo]),
        "username_value": attr.string(),
    },
)
