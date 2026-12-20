# Contributing to open-radar-sim

Thanks for your interest in contributing! This document explains how to set
up the development environment, run the tests, and submit a change.

> **日本語版は `CONTRIBUTING.ja.md` を参照してください。**

## Code of conduct

Be respectful and constructive. Disagree on ideas, not on people. Reports
of harassment can be sent to the maintainers.

## Getting started

### Prerequisites

- CMake >= 3.20
- A C++20 compiler (GCC 13+, Clang 17+, MSVC 19.30+)
- Internet connection on first build (CMake fetches Eigen and GoogleTest
  via `FetchContent`)

### Building and testing

```bash
git clone https://github.com/<your-account>/open-radar-sim.git
cd open-radar-sim
cmake -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
```

For a strict build that catches every warning the CI does:

```bash
cmake -B build -DRADARCORE_WARNINGS_AS_ERRORS=ON
```

## Project structure at a glance

```
include/radarcore/   public C++ headers (the API surface)
src/                 implementations of those headers
apps/                CLI demonstrators (radar_signal_cli, radar_raytrace_cli)
bindings/c/          stable C ABI for FFI
bindings/python/     pybind11 module (opt-in via -DRADARCORE_BUILD_PYTHON=ON)
tests/               GoogleTest-based unit tests
docs_en/             design notes and theory references (English)
docs_ja/             design notes and theory references (Japanese)
examples/            tutorials and notebooks (added in v0.4+)
```

Headers live in `include/radarcore/<module>/` and are consumed as
`#include "radarcore/<module>/header.hpp"`. Each module is a separate
CMake target with the alias `radarcore::<module>`.

## How to propose a change

1. **Open an issue first** if the change is non-trivial. A short
   description of the problem and your proposed approach lets us catch
   design problems before you write code.
2. **Branch off `main`** with a descriptive name, e.g.
   `feat/angle-fft-v0.2` or `fix/fft-norm-rounding`.
3. **Add or update tests** alongside the code. We aim for every new
   public function to have at least one test that exercises it.
4. **Run the full test suite locally** before opening a PR.
5. **Keep PRs focused.** Smaller PRs are merged faster.

## Coding style

- C++ standard: **C++20**.
- Indentation: 4 spaces; no tabs.
- Naming:
  - `lower_snake_case` for variables, functions, methods
  - `UpperCamelCase` for classes, structs, enums
  - `kPascalCase` for compile-time constants
- Headers must be self-contained and use `#pragma once`.
- Use `[[nodiscard]]` on pure getters and on functions whose return value
  callers should not silently drop.
- Public APIs take `std::span` rather than raw pointers.
- Prefer free functions over static methods unless the function genuinely
  needs to share state with a class.
- Every source and header file starts with the Apache-2.0 license header
  from `.license_header.txt`.

## Commit messages

Use the Conventional Commits style:

```
<type>(<scope>): <short summary>

<body, optional>
```

`type` is one of: `feat`, `fix`, `docs`, `refactor`, `test`, `build`,
`ci`, `chore`.

Examples:

```
feat(processing): add range-doppler FFT
fix(fft): correct ortho-norm rounding for odd-length inputs
docs(readme): clarify Python build prerequisites
```

## Reporting issues

When filing a bug, please include:

- The command you ran and the full output.
- Your platform (OS, compiler, CMake version).
- A minimal reproducer if at all possible.

## Releases

Versioning follows [Semantic Versioning](https://semver.org/) with the
caveat that during the 0.x phase the minor version may include breaking
changes. The v1.0 release will lock the public C++ headers and the C ABI.

## License of contributions

By contributing, you agree that your contributions will be licensed under
the Apache License 2.0 (see `LICENSE`). If your employer has rights to
work you produce, please make sure they are aware of, and accept, this
licensing.
