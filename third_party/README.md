# Third-party material

| Path | What | Source | Licence |
|---|---|---|---|
| `mavlink-xml/*.xml` | MAVLink message definitions (ardupilotmega dialect and its includes). Input of `tools/mavgen.py`; nothing in this directory is compiled. | https://github.com/mavlink/mavlink (`message_definitions/v1.0`) | MIT |
| `../tests/doctest.h` | doctest 2.4.12 single-header test framework (tests only) | https://github.com/doctest/doctest | MIT |

The reference implementation `mavlink/c_library_v2` is **not** vendored and is **not** a dependency of the
library. It is downloaded only when `-DTE_BUILD_XVAL=ON` is set, to cross-check this implementation in the
tests and to serve as the baseline in the parser benchmark.
