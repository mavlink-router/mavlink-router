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

## poll

epoll and timerfd on `poll()`, for systems without `sys/epoll.h` and
`sys/timerfd.h`. Meson uses it when `-Depoll=poll`, or with the default
`-Depoll=auto` when those headers are missing; on Linux `-Depoll=poll`
builds and tests it too. Its functions are renamed (`mavlink_router_epoll_wait`
and so on), so they never clash with a C library's own.

- `epoll_create1()` returns an open `/dev/null` (so that `close()` works);
  the interest list is kept in the process. `epoll_wait()` runs `poll()` on
  it, reports at most `maxevents` descriptors, and starts the next time after
  the last one reported. Level-triggered only: `EPOLLET`, `EPOLLONESHOT` and
  `EPOLLEXCLUSIVE` are refused with `EINVAL`.
- A descriptor closed without `EPOLL_CTL_DEL` leaves the list at the next
  `epoll_wait()`, and `EPOLL_CTL_ADD` of a number still in the list replaces
  the entry, because epoll forgets a descriptor when it is closed.
- A hang-up is reported as `EPOLLHUP`, and also as `EPOLLIN` to a reader,
  whose `read()` then returns end of file.
- `timerfd_create()` returns one end of a socket pair. `epoll_wait()` writes
  8 bytes (the value 1) into it when the timer is due and the previous ones
  have been read, never waits past the earliest due timer in its list, and
  reports due timers first, in the order they were due. So a timer only
  becomes readable while some thread waits in `epoll_wait()`, and `read()`
  returns 1, not the number of expirations; `src/mainloop.cpp` uses timers
  exactly this way. `timerfd_settime()` takes relative or absolute times,
  periods, 0 to disarm, and discards expirations not yet read.
- `epoll_ctl()` from another thread during an `epoll_wait()` takes effect at
  the next `epoll_wait()`.
