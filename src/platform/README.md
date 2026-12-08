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
