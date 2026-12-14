# users/

One folder per lab member. Each one is independent: build and break your
own folder freely.

## New here? Make your workspace

From the repo root (`NLC_Lab_Arm/`):

```bash
make user NAME=yourname
```

This creates `users/yourname/` with a `Makefile`, `src/example.cpp`
(moves the arm to the zero position) and a `README.md` for you to describe
your work. Then:

```bash
cd users/yourname
make compile            # every src/*.cpp -> its own program in build/
make run FILE=example
```

To remove a workspace (deletes its `src/` too, so you'll be asked to type the name):

```bash
make deluser NAME=yourname
```

## How the build works

- `common.mk` here holds **the build rules for everyone**. Each user's
  `Makefile` is the single line `include ../common.mk`.
- Each `src/<file>.cpp` compiles to a separate executable `build/<file>`.
- Include paths for `shared/` and Eigen, `-std=c++17` and `-pthread` are
  all set already.
- If you need a new library or flag for everyone, change `common.mk`. If only
  you need it, add it in your own Makefile after the include line, e.g.
  `LDLIBS += -lfoo`.

## Members

Each person's `README.md` says what they're working on.
