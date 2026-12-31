# Agent map for embedded-sensor-codecs

Bus agnostic C++23 sensor codecs for ESP-IDF and host CMake. Frame parsing,
CRC, unit conversion, register drivers over borrowed callbacks, and the
board-neutral part of the OpenSensor sensor module contract. The public API is
the headers in `include/embedded_sensor_codecs/`, in
`namespace embedded_sensor_codecs`. The CMake target is
`walkthru_earth::embedded_sensor_codecs`, the component
`walkthru-earth/embedded-sensor-codecs`.

The first consumer is the OpenSensor firmware
(walkthru-earth/opensensor-space-firmware). The code came from its
`firmware/common/sensors/src/` and
`firmware/common/logger/src/os_sensor_module.h`.

## What belongs here

- Pure codecs and drivers that borrow their bus. A driver takes a struct of
  callbacks (`context`, `read`, optional `write`, timing) and never creates,
  configures or locks an I2C or UART controller.
- No ESP-IDF, FreeRTOS, board pins, tasks, logging, row or field types.
  Those stay in the consumer. A header here must compile on the host with
  only the C++ standard library.
- Return raw words plus explicit validity flags or a `std::expected`. Caller
  policy such as battery presence, warm-up length, staleness, cadence and
  column mapping stays in the caller. Numbers are always caller arguments.
- Cite the datasheet section for every register, command, scale and timing.
  Mark project heuristics as such, for example the MAX17048 120% SOC limit.
- One part or one family, one header. A family whose members share an
  address and framing keeps one descriptor per variant in a `static
  constexpr` table checked at build time (`Sen6x::kLayouts`), and its decode
  reads only what that descriptor says. Never a guessed shared decode. A
  member with another address or command set gets its own header.
- A family driver gates every command by the identified variant and, where
  the datasheet ties a command to a firmware version, by that version. It
  returns a distinct error with no bus traffic instead of sending a command
  the variant does not list, since a sensor's reaction to one is not
  documented.
- A family header has `enum class <Family>Variant : std::uint8_t` numbered
  from 1, never 0, which consumers keep for unknown, a
  `<family>_variant_name()`, a `kAddresses` array, an `identify()` that only
  reads and returns a distinct error rather than guess, and a constexpr
  capability description per variant.

## C++ rules

- C++23 with `__cpp_lib_expected >= 202211L` (GCC 13, LLVM 17 libc++), checked
  in `version.h`, which every public header includes. Host builds use strict
  `-std=c++23`. Under ESP-IDF the component appends `-std=gnu++23` last,
  because IDF 6.1 adds `gnu++26` build wide. CI checks the last `-std` flag.
  Not C++26 yet.
- CI also runs the host tests with GCC 13, the minimum. GCC 13 has no P2564,
  so a lambda that calls a `consteval` function with its own parameters or
  captures must be `consteval` too.
- Fallible calls return `std::expected<T, Error>`. `Error` is an error only
  `enum class [[nodiscard]]` with no success value. Never call `.value()`, it
  aborts under `-fno-exceptions`. Use `has_value()`, `*` or `value_or()`.
- `[[nodiscard]]` on every error enum and on every function that returns an
  `expected`, an `optional`, a reading or a status. Fixed extent
  `std::span` for wire words. `std::array`, never C arrays. Constant tables
  are `static constexpr` so they sit in flash `.rodata`.
- No exceptions, no RTTI, no heap, no `std::format`, no iostream. The
  `test_headers` test compiles every header with `-fno-exceptions -fno-rtti`.
- Wire formats use explicit shifts, never `std::byteswap` or host endianness.
- Designated initializers in declaration order.
- Never use `__FILE__` in library code.

## Tests

- Every header has a fake bus host test in `tests/`, run by ctest with ASan
  and UBSan in Debug and Release. `tests/check.h` provides `CHECK`, which also
  runs under `NDEBUG`. Never use `assert` in a test.
- Check an expected failure with `CHECK(fails_with(call, Error::Kind))` from
  `tests/check.h`. Never read `.error()` before checking that the call failed.
  On a success that is undefined, and ASan and UBSan do not report it. A
  `static_assert` may read it, since the compiler rejects the bad read.
- `ENABLE_LIBRARY_ASSERTIONS` turns on `_GLIBCXX_ASSERTIONS` and libc++
  extensive hardening, which abort on such a read. Both presets and CI set it.
  The libc++ macro needs libc++ 18 or later and does nothing before that.
- `tests/negative/` holds sources that must not compile, each with the
  expected diagnostic text in `CMakeLists.txt`. A new compile time guard needs
  a negative compile.
- A new guard needs a test that fails without it. Prove it by breaking the
  guard once by hand before the pull request.

## Reproducible builds

`EMBEDDED_SENSOR_CODECS_MAP_PATHS` (on by default) adds `-ffile-prefix-map` for
the checkout, which is public, and for the build directory, which comes last.
CI builds `examples/basic` from two paths with
`CONFIG_APP_REPRODUCIBLE_BUILD=y`, compares the images and greps them for the
paths. The component manager needs the checkout folder to be named
`embedded-sensor-codecs` for `override_path`.

## Verification status

Only ESP32-S3 on ESP-IDF 6.1.1 (commit
`051e4c4eb20346e043cdd47bc388fde75ff8af63`, the firmware pin) is built in CI.
The only dated bench record is one SEN63C identity read with 1.2.0 on
2026-12-21 UTC, on an ESP32-S3 with sensor firmware 5.2 (firmware issue 292).
`idf_component.yml` has no `targets` list, as in embedded-h3-location. Keep the
README saying plainly that this is not a claim of support. Do not claim C3, C6,
P4 or any other chip in docs, the manifest or CI until a board of that chip has
a dated bench record. Host tests do not prove hardware behavior.

## Gates

Run all of these before a pull request.

- `cmake --preset dev && cmake --build --preset dev && ctest --preset dev`
- the same with the `release` preset
- the ESP-IDF build of `examples/basic` for `esp32s3`

Both presets use `clang++` on macOS and Linux, through `CXX` in the preset's
`environment`. Do not move it to `CMAKE_CXX_COMPILER` in `cacheVariables`.
When that changes the compiler of an existing build folder, CMake resets the
cache and drops the build type and the sanitizers without an error. Commands
in the docs must work on both systems.

CI runs the same jobs, the presets on macOS and Ubuntu, and the host tests
with GCC 13, 14 and 15. Every action is pinned by full SHA with a version
comment, and the `espressif/idf` image by digest.

## Licensing

All code here is Walkthru.Earth code under CC-BY-4.0. There is no
third-party code. `THIRD_PARTY_NOTICES.md` records the origin of every file.
Never copy vendor driver code (Sensirion, Plantower, Lite-On, Analog Devices,
ScioSense, Senseair, Winsen, TE Connectivity, Silicon Labs, Texas Instruments,
Aosong, Bosch Sensortec or any library). Write from the datasheet. Sensirion's
Gas Index Algorithm for the SGP40 and SGP41 VOC and NOx Index is separately
licensed vendor code. Never copy or reimplement it, `sgp4x.h` outputs raw ticks
only. Never implement or imitate Bosch BSEC, and never claim an IAQ index.
If third-party code is ever added, it keeps its own license and headers, gets
a row in `THIRD_PARTY_NOTICES.md` and `NOTICE`, and `license` in
`idf_component.yml` becomes an SPDX expression.

## Releases

1. Bump `version` in `idf_component.yml`, `project(... VERSION)` in
   `CMakeLists.txt` and the `EMBEDDED_SENSOR_CODECS_VERSION_*` macros in
   `include/embedded_sensor_codecs/version.h`. Configuring the host build
   fails when they or the newest `CHANGELOG.md` heading disagree.
2. In `CHANGELOG.md`, replace `Unreleased` in the section heading with the
   release date as `YYYY-MM-DD`, drop the "Not tagged yet" line, and point
   the link at the compare view from the previous tag to the new one, as
   Keep a Changelog does. Remove the HTML comment above the section.
3. Merge to `main` through a pull request with green CI.
4. Only the owner tags `vX.Y.Z` on that merge commit, with the same version
   as step 1, and creates the GitHub release. Agents never tag, release or
   push to `main`. The tag is lightweight, so no `-a`, `-s` or `-m`. The
   notes go in the GitHub release.

   ```sh
   git tag --no-sign vX.Y.Z <full merge commit sha>
   git cat-file -t vX.Y.Z   # must print commit, not tag
   git push origin vX.Y.Z
   ```

   `--no-sign` is needed where `tag.gpgSign` is true. Without it git makes a
   signed, annotated tag and stops to ask for a message.

   An annotated tag names a tag object, not the commit. The ESP-IDF component
   manager then locks the tag object in the consumer's `dependencies.lock`,
   and git warns when it clones the tag. `v1.2.0` is annotated and stays as
   it is. Never move or replace a published tag.

## Writing and facts

- No em dashes. In prose, no colons or semicolons. Short plain sentences.
- Verify every fact from a primary source, such as the pinned SDK, the
  datasheet or official docs. Never guess. List the sources in the pull
  request and say plainly what could not be confirmed.
