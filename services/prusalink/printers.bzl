"""One PrusaLink service instance per printer registered with setup_printer."""

load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset.bzl", "intrinsic_asset_instance")
load(":config.bzl", "prusalink_config")

def printer_instances(name, printers, errors, job_commands, unload_bed_max_c, unload_bed_z_mm = None):
    """Declares an instance (and its config) for each printer.

    The instances are named by each printer's "instance" key; `name` is an
    empty filegroup that anchors the macro (the convention every macro follows).

    Args:
      name: name of the anchor target.
      printers: PRINTERS from @printer_profiles//:printers.bzl.
      errors: PROFILE_ERRORS from the same file; any makes the configs fail.
      job_commands: label of the //:printer_job_commands flag.
      unload_bed_max_c: label of the //:printer_unload_bed_max_c flag.
      unload_bed_z_mm: label of the //:printer_unload_bed_z_mm flag.
    """
    native.filegroup(name = name)
    for p in printers:
        prusalink_config(
            name = p["instance"] + "_config",
            errors = errors,
            job_commands = job_commands,
            password_value = p["password"],
            printer_url_value = p["url"],
            unload_bed_max_c = unload_bed_max_c,
            unload_bed_z_mm = unload_bed_z_mm,
            username_value = p["username"],
        )
        intrinsic_asset_instance(
            name = p["instance"],
            asset = "ai.omts.prusalink",
            instance_name = p["instance"],
            service_config = ":" + p["instance"] + "_config",
        )
