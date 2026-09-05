# Security Policy

## Supported Versions

Security patches, bug fixes, and vulnerability disclosures apply to the following environments:

| Version / Branch | ROS 2 Distribution | Gazebo Version | Status |
| :--- | :--- | :--- | :--- |
| `main` | ROS 2 Humble Hawksbill | Gazebo 11 (Classic) | :white_check_mark: Supported |
| Older commits / branches | Any | Any | :x: Not supported |

---

## Scope & Threat Model

In multi-agent robotic systems and autonomous swarms, communication reliability, velocity bounds, and safety barriers are critical. Vulnerabilities of interest include:

- **Unbounded Velocity / Saturation Bypasses**: Exploits that cause `/cmd_vel` to command motor outputs exceeding safe linear or angular thresholds.
- **Message Injection / Spoofing**: Malicious payloads on `/goal_pose` or service endpoints causing formation destabilization or robot collisions.
- **Denial-of-Service (DoS) in Control Loop**: Computational complexity attacks (e.g. malformed point clouds or laser scans causing infinite loops in APF or slot assignment calculation).
- **Deadlock Induction**: Corner cases designed to force robots into unrecoverable local minima or collision traps.

---

## Reporting a Vulnerability

If you discover a potential security concern or vulnerability in this repository, please disclose it responsibly.

### How to Report

1. **GitHub Security Advisory (Preferred)**:
   - Navigate to the repository's **Security** tab.
   - Select **Report a vulnerability** to open a confidential advisory draft.
2. **Direct Maintainer Contact**:
   - Reach out to the maintainer via GitHub: [@gbhanuvigneshnaidu29052002-droid](https://github.com/gbhanuvigneshnaidu29052002-droid).

### What to Provide

- Description of the vulnerability and attack vector.
- Step-by-step reproduction instructions or a minimal reproducible proof-of-concept (PoC).
- Expected vs. observed impact on the swarm agents in simulation or physical deployment.

### Response Timeline

- **Acknowledgment**: Within 48 hours of receipt.
- **Triage & Assessment**: Prompt investigation with feedback on planned remediation.
- **Fix & Disclosure**: Coordinated release of patch with attribution (unless reporter requests anonymity).

Please avoid opening public issues for unresolved security vulnerabilities.
