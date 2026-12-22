# Security policy

## Reporting a vulnerability

Please keep potential security issues out of public issues, discussions and pull requests.

Use **Report a vulnerability** on the [Security page](https://github.com/Fiooodooor/HLK-LD245X/security) if the option is available. Otherwise, email the maintainer listed in [library.properties](library.properties) with `HLK-LD245X security` in the subject.

Include the following information when available.

- Library version or commit, board, Arduino core version and compiler flags
- Sensor model, firmware, UART speed and relevant buffer settings
- Expected behavior, observed behavior and impact
- A minimal sketch, sanitized UART sample or native test that reproduces the problem

Remove credentials, device identifiers, private location data and personal information from logs. A small synthetic frame is often enough for parser issues.

## Scope and disclosure

This policy covers the library, bundled examples and repository workflows. For a problem in a board package or sensor firmware, contact its vendor as well.

Please identify the affected release and indicate whether you can reproduce the issue on `main`. You can report an older release even if you have no way to retest it. Coordinate public disclosure privately with the maintainer so users can obtain a fix or mitigation.
