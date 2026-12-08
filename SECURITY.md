# Security policy

## Private reporting

Use [GitHub private vulnerability reporting](https://github.com/CaswellRyder/d-shift/security/advisories/new)
when available, or contact the maintainer through a private team channel.
Include the affected revision, impact and steps to reproduce with sanitized
inputs. Keep credentials, identifying logs and vulnerability details out of
public issues.

## Local operation

- Keep the 32-byte pairing key in a private file with mode `0600`. HMAC
  authenticates UDP packets. The telemetry payload is unencrypted.
- Keep the operator API on laptop loopback and use the Pi link on a trusted
  network. Keep journals, captures, SSH credentials and private transfer kits
  outside source control.
- Load trusted models and matching metadata. The byte checker compares
  artifacts with a recorded manifest. Assess the provenance before loading
  them, especially checkpoints that allow executable deserialization.
- Enable actuator transport explicitly when testing hardware. The controller's
  enable switch, watchdog and E-stop govern motor output.

If a credential is exposed, rotate it and report how it was distributed.
Review Git history, tags and release assets as well as the current files.
