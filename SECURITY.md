# Security Policy

## Supported Versions

Only the latest versions of the library currently receive security updates. Older versions are not supported.

| Version | Supported          |
| ------- | ------------------ |
| 0.9.x   | :white_check_mark: |
| < 0.9   | :x:                |

## Reporting a Vulnerability

Please keep potential security issues out of public issues, discussions and pull requests.

Use **Report a vulnerability** on the [Security page](https://github.com/Fiooodooor/HLK-LD245X/security) if the option is available. Otherwise, email the maintainer listed in [library.properties](library.properties) with `HLK-LD245X security` in the subject.

Include the following information when available:

- Library version or commit, board, Arduino core version and compiler flags
- Sensor model, firmware, UART speed and relevant buffer settings
- Expected behavior, observed behavior and impact
- A minimal sketch, sanitized UART sample or native test that reproduces the problem

Remove credentials, device identifiers, private location data and personal information from logs. A small synthetic frame is often enough for parser issues.

### What to expect

- Acknowledgment of your report within **48–72 hours**.
- An initial assessment and information on whether the issue will be accepted — usually within **7 days**.
- Regular status updates (every few days) if the issue requires longer investigation.
- If the vulnerability is accepted — a fix will be prepared and released in a new version (with a credit in the changelog if you agree).
- If the issue is declined — you will receive an explanation.

## Scope and Disclosure

This policy covers the library, bundled examples and repository workflows. For a problem in a board package or sensor firmware, contact its vendor as well.

Please identify the affected release and indicate whether you can reproduce the issue on `main`. You can report an older release even if you have no way to retest it. Coordinate public disclosure privately with the maintainer so users can obtain a fix or mitigation.

Thank you for helping keep the project secure.
