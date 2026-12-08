# Platform layer

The common code under `src/` is written against Linux interfaces and has no
per-system `#ifdef`. To build it elsewhere, a system gets a folder here named
after Meson's `host_machine.system()`, and `meson.build` uses it like this:

- `src/platform/<system>/` is put on the include path (`-I`) before the
  system's own headers, so a header here with a Linux name (for example
  `asm/termbits.h`) is the one the common code includes;
- `src/platform/<system>/missing.h`, if present, is included in every file
  after `config.h` (`-include`), for symbols that Linux headers declare and
  the system's do not.

The idea follows kmod's `shared/missing.h`.

## qnx

For QNX SDP 8.0 (`host_machine.system()` is `qnx`):

| File | For | What it does |
|---|---|---|
| `missing.h` | `program_invocation_short_name`, `bzero()`, `strchrnul()`, `FASYNC`, `IPV6_ADD_MEMBERSHIP`, `ECHOPRT` | defines them: the short name is `__progname`; `bzero()` and `strchrnul()` are small inline functions; `FASYNC` and `ECHOPRT` are 0; `IPV6_ADD_MEMBERSHIP` is `IPV6_JOIN_GROUP` |
| `asm/termbits.h` | `struct termios2`, `TCGETS2`, `TCSETS2`, `BOTHER`, `CBAUD`, `CRTSCTS` | maps them to `struct termios`, `TCGETS`, `TCSETS`, 0, 0 and `IHFLOW \| OHFLOW` |
| `asm/ioctls.h` | `src/common/util.h` | includes `sys/ioctl.h` |
| `linux/serial.h` | the include in `src/endpoint.cpp` | nothing: `TIOCGSERIAL` stays undefined, so `UartEndpoint::open()` does not ask the serial port for low latency |
| `endian.h` | `htobe64()` in `src/tlog.cpp` | includes `net/netbyte.h` |

QNX builds also use the poll() implementation of epoll and timerfd below.
