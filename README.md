# LADRC rate controller for ArduPlane

A drop-in replacement for the roll and pitch **rate** PID of ArduPlane, using a
first-order Linear Active Disturbance Rejection Controller (LADRC).

* **ArduPlane only.** The patch changes `AP_FW_Controller` and `ModeAutoTune` in the
  Plane tree and nothing else. It does not apply to ArduCopter, Rover, Sub or Blimp:
  those run their own rate loops (`AC_AttitudeControl`, `AR_AttitudeControl`) and are
  untouched by it.
* Base: **ArduPlane 4.7.3**, commit `d9c5097` (`Plane: version to 4.7.3`)
* Integration point: `AP_FW_Controller::_get_rate_out()` — one function serves both
  roll and pitch, so no other flight code changes
* Status: **SITL-verified, not flight-tested.** Do not fly this without your own
  bench and flight testing.

## Prerequisites

The patch adds no dependencies; the surrounding build does.

- **ArduPilot at `d9c5097` with submodules.** Patch 0001 only applies to that
  commit, and `waf` needs a complete tree:

  ```bash
  git clone --recurse-submodules https://github.com/ArduPilot/ardupilot
  cd ardupilot
  git checkout d9c5097
  git submodule update --init --recursive   # no-op after a recursive clone
  ```

  A different base needs `git apply --3way` plus a hunk-by-hunk review of
  `_get_rate_out()`.

- **git, make, gawk, gcc/g++.** SITL builds with the host compiler.
- **ARM cross-compiler for flight boards:** ArduPilot's pinned
  `gcc-arm-none-eabi-10-2020-q4-major` from
  `firmware.ardupilot.org/Tools/STM32-tools/`. ArduPilot is only tested with
  that toolchain; a distro `arm-none-eabi-gcc` package is not a substitute.
  SITL does not need it.
- **Python 3 + venv:** `empy==3.3.4` (the 4.x line breaks the build),
  `intelhex` (only for `arduplane_with_bl.hex`), `pexpect` (`sim_vehicle.py`),
  `pyserial` (`Tools/scripts/uploader.py`). `pymavlink`/MAVProxy only for
  SITL and autotest.
- **Linux serial access:** user in `dialout`; `ModemManager`/`brltty` must not
  claim `/dev/ttyACMx` — ArduPilot's prereq script removes both for this
  reason.
- Optional: `ccache`.

On Ubuntu/Debian, from inside the ArduPilot tree:

```bash
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

It installs the packages, the ARM toolchain and (on recent releases) the venv.
On other distributions install the equivalents by hand; `BASE_PKGS` and
`PYTHON_PKGS` in that script are the authoritative lists. On Fedora:

```bash
sudo dnf install git make gawk gcc gcc-c++ python3 python3-pip python3-devel ccache
```

and use the pinned ARM tarball, not dnf's `arm-none-eabi` package.

---

**Contents**

- [Why first order](#why-first-order)
- [Parameters: same names, different meaning](#parameters-same-names-different-meaning)
  - [Tuning order that worked](#tuning-order-that-worked)
- [Repository layout](#repository-layout)
- [Apply](#apply)
- [Build](#build)
- [Building for another board](#building-for-another-board)
- [Flashing the .apj](#flashing-the-apj)
- [AUTOTUNE is blocked in an ADRC build](#autotune-is-blocked-in-an-adrc-build)
- [Measured results (SITL, ArduPlane 4.7.3, 50 Hz loop)](#measured-results-sitl-arduplane-473-50-hz-loop)
  - [Hard case: gyro noise, 50% turbulence, rotating wind](#hard-case-gyro-noise-50-turbulence-rotating-wind)
- [Cost on the target board](#cost-on-the-target-board)
- [Warning: patch 0002 is a test hack](#warning-patch-0002-is-a-test-hack)
- [Limitations and rollback](#limitations-and-rollback)
- [How the patch in this repo was verified](#how-the-patch-in-this-repo-was-verified)
- [Credits and license](#credits-and-license)

## Why first order

Betaflight's ADRC block (3-state ESO, `kp = wc^2`, `kd = 2*wc`) assumes a
second-order plant. A rate loop is first order, so `kd*z2` dominates and the loop
has no usable gain window — measured 3/9/0.2 gave a ~5 Hz limit cycle, 1.0/4/1.0 lost
control. First order works:

```
e   = z1 - y
z1 += dt*(z2 + b0*u_prev - 2*wo*e)
z2 += dt*(-wo*wo*e)
u   = (wc*(r - z1) - z2) / b0  +  FF
```

The observer is sub-stepped to 1 ms; at 50-100 Hz loop rates forward Euler with
`wo` above ~5 rad/s is already marginal.

Four additions are not optional, each one was found by a failure:

| Addition | Without it |
|---|---|
| `FF = kff * target_rate` (reuse `*_RATE_FF`) | takeoff pitch overshoot 66° vs 25° stock |
| clamp disturbance to `IMAX*45°` | observer winds up on the ground, pitch 87° at rotation |
| floor the `b0` scaling at `scaler = 1` | `scale^2` raises gain exactly at low airspeed |
| filter target/measurement with `FLTT`/`FLTD` | raw turbulence enters the observer |

## Parameters: same names, different meaning

No new parameters are added. In an ADRC build, the existing rate parameters are
reinterpreted, so every existing tuning note about `RLL_RATE_*` / `PTCH_RATE_*`
refers to something else:

| Parameter | Stock (PID) | In this build | Start value | Raising it | Lowering it |
|---|---|---|---|---|---|
| `<axis>_RATE_P` | P gain | `wc`, control bandwidth (rad/s) | 3.0 | faster tracking, more servo movement, chatter if too high | sluggish attitude response |
| `<axis>_RATE_I` | I gain | `wo`, observer bandwidth (rad/s) | 6.0 | disturbance rejected sooner, but noise enters the estimate | estimate lags; slow drift returns |
| `<axis>_RATE_D` | D gain | `b0`, system gain | 0.5 | weakens the whole loop | strengthens it; overshoot/noise if too high |
| `<axis>_RATE_FF` | feed-forward | unchanged, applied by the caller | 0.345 | stronger immediate surface kick | softer, more lag on rate changes |
| `<axis>_RATE_IMAX` | integrator limit | disturbance clamp (`x * 45°`) | 0.666 | allows a larger disturbance estimate | tighter clamp, slower trim recovery |
| `FLTT` / `FLTD` | target / D-term filter | target / measurement filter (Hz) | stock | smoother, more phase lag | noisier, less lag |
| `SMAX` | slew-rate limit (applied to P+D) | same limit on the combined output, tau fixed at the stock 1.0 s | stock | calmer servos | quicker surface, more wear |

Note: `ground_mode` suppression of D and half of P is not reproduced — the
disturbance clamp and the `b0` floor cover the ground case instead.

`wo` is the observer bandwidth and should sit at 2-3x `wc`. Below 1.5x the
disturbance estimate lags; above 4x it chases gyro noise.

### Tuning order that worked

1. `wc` (`P`): start 3.0. Raise until attitude deviation drops or servo chatter starts.
2. `wo` (`I`): 2-3x `wc`.
3. `b0` (`D`): start 0.5; larger weakens the loop, smaller strengthens it.
4. Leave `FF`, `IMAX`, `FLTT`, `FLTD` at the Plane defaults until the loop is stable.

Values used in the runs below: `wc 3.0 / wo 6.0 / b0 0.5`, `FF 0.345`, `IMAX 0.666`.

## Repository layout

```
patches/
  0001-ladrc-rate-controller.patch        LADRC + caller wiring + AUTOTUNE block
  0002-takeoff-full-throttle-test.patch   TEST ONLY, read the warning below
hwdefs/
  novtol.hwdef          HAL_QUADPLANE_ENABLED 0 (saves flash on 1 MB boards)
README.md
.gitignore
LICENSE                 GPL-3.0, same as ArduPilot
```

Patch 0001 (against `d9c5097`):

| File | Change |
|---|---|
| `libraries/APM_Control/AP_ADRC.h` | +72, new |
| `libraries/APM_Control/AP_ADRC.cpp` | +93, new |
| `libraries/APM_Control/AP_FW_Controller.h` | +2 |
| `libraries/APM_Control/AP_FW_Controller.cpp` | +62 / -2 |
| `ArduPlane/mode_autotune.cpp` | +9 |

## Apply

```bash
git clone https://github.com/ArduPilot/ardupilot
cd ardupilot
git checkout d9c5097
git apply /path/to/LADRCArdupilot/patches/0001-ladrc-rate-controller.patch
```

## Build

With the prerequisites above satisfied, the Python bits that bite first are
`empy==3.3.4` and `intelhex`:

```bash
python3 -m venv venv && source venv/bin/activate
pip install empy==3.3.4 intelhex
```

```bash
./waf configure --board MatekF405-Wing --extra-hwdef /path/to/LADRCArdupilot/hwdefs/novtol.hwdef
./waf plane
```

The hwdef is optional for the controller itself. `HAL_QUADPLANE_ENABLED 0` is a
pure fixed-wing trim: flash image 937 KB -> 812 KB, free flash ~46 KB -> ~171 KB on
the F405. Fixed-wing modes, TECS and the ADRC patch are unaffected.

For the stock PID path from the same tree, put `define AP_ADRC_ENABLED 0` in a hwdef and
configure with `--extra-hwdef`: the `#else` branch of `_get_rate_out()` is untouched
upstream code. Keep that define in a hwdef rather than a global `-D` — the caller and
`AP_ADRC.cpp` must agree, otherwise the link fails with `undefined reference to
AP_ADRC::update`.

## Building for another board

The patch itself is board-independent: it only touches `libraries/APM_Control` and one
ArduPlane mode, nothing under `libraries/AP_HAL_ChibiOS`. What changes per board is the
`--board` name you configure with, and optionally the flash-saving hwdef.

```bash
git clone https://github.com/ArduPilot/ardupilot
cd ardupilot
git checkout d9c5097                       # the version this patch is written against
git apply /path/to/patches/0001-ladrc-rate-controller.patch

./waf list_boards | tr ' ' '\n' | grep -i wing    # exact board names
./waf configure --board KakuteF7Mini              # any name under libraries/AP_HAL_ChibiOS/hwdef/
./waf plane
```

Artefacts land in `build/<BoardName>/bin/`:

| File | Use |
|---|---|
| `arduplane.apj` | normal flashing (Mission Planner, uploader.py, QGC) |
| `arduplane_with_bl.hex` | DFU / ST-Link, when the bootloader is missing or corrupt |
| `arduplane.bin` | raw image for external tools |

Board rules:

* The `--board` argument must be the exact directory name from
  `libraries/AP_HAL_ChibiOS/hwdef/` (`ls` that dir, or use `./waf list_boards`). A typo
  gives a configure error, not a silent wrong build. Variants such as
  `MatekF405-Wing-bdshot` or `MatekH743` are separate names — pick the one matching your
  board revision, not the closest-looking string.
* `hwdefs/novtol.hwdef` is reusable on any ChibiOS board — it contains a single
  `define HAL_QUADPLANE_ENABLED 0` and nothing board-specific:
  `./waf configure --board MatekF765-Wing --extra-hwdef /path/to/hwdefs/novtol.hwdef`.
  Skip it on 2 MB boards (F765, H743); it exists so a 1 MB F405 keeps enough free flash.
* A board that only exists in a newer ArduPilot release is not in a 4.7.3 tree. Either
  port the hwdef (`cp -r` the closest board dir and edit `hwdef.dat`), or apply the patch
  to the newer tree with `git apply --3way` and review every hunk of
  `AP_FW_Controller::_get_rate_out()` — that function is the whole integration.
* Reconfiguring for another board does not clean the previous board's build dir. Two
  `build/` trees can coexist, but a stale `build/<board>/bin/arduplane.apj` is easy to
  flash by mistake: check `grep APJ_BOARD_ID build/<board>/hwdef.h` and the image size
  (SITL ELF ~5 MB, F405 image ~812 KB with the quadplane trim, ~937 KB without) before
  picking a file.

SITL needs no flashing at all: `./waf configure --board sitl && ./waf plane`, then
`Tools/autotest/sim_vehicle.py -v ArduPlane --console --map`.

## Flashing the .apj

The `.apj` is a JSON header (`board_id`, `magic: APJFWv1`) followed by a base64-encoded
firmware image. Any ArduPilot uploader understands it.

**Mission Planner** — Setup → Install Firmware → *Load custom firmware* → pick
`build/<board>/bin/arduplane.apj`. Works when the board still has its ArduPilot
bootloader, which is the factory state for every supported board.

**uploader.py** — no GUI, ships in the tree at `Tools/scripts/uploader.py`; point it at
the `.apj`:

```bash
python3 Tools/scripts/uploader.py --port COM7 build/<board>/bin/arduplane.apj
python3 Tools/scripts/uploader.py --port COM7 --identify    # what is on the other end?
```

On Linux the port is `/dev/ttyACM0`; on Windows `COMx`. Run it from the ArduPilot tree so
the script finds its own modules, and let it reboot the board — do not put the board in
bootloader mode by hand first.

**QGroundControl** — *Custom firmware* also accepts `.apj`.

**No bootloader / bricked board** — flash `arduplane_with_bl.hex` with DFU
(STM32CubeProgrammer) or ST-Link. This is the only recovery path, and it rewrites the
bootloader as well.

Safety notes, in order of how expensive the mistake is:

* The `.apj` carries a `board_id` (MatekF405-Wing = 127). Mission Planner and
  `uploader.py` compare it with the target and refuse a mismatch; `uploader.py --force`
  bypasses that check and can leave you with a brick. A raw `.hex` over DFU has **no**
  board check at all, so confirm the build directory before you flash.
* Firmware and parameters are separate. `.apj` does not carry parameters, and the board
  keeps its old values across a flash — flashing an ADRC build over a plane tuned with
  PID means its existing `RATE_P/I/D` are now read as wc/wo/b0. Save parameters first
  (Mission Planner → Full Parameter List → Save) and set `3.0 / 6.0 / 0.5` afterwards.
* Quick post-flash sanity check: try to enter AUTOTUNE. An ADRC build refuses it with
  `AUTOTUNE disabled in ADRC build`. Stock firmware enters the mode, so this tells you
  which of the two is actually running.

## AUTOTUNE is blocked in an ADRC build

`AP_AutoTune` only knows PID gains and writes `RLL_RATE_*` / `PTCH_RATE_*`, which
here mean wc/wo/b0 — entering AUTOTUNE would corrupt the tuning. `ModeAutoTune::_enter()`
returns false with the message `AUTOTUNE disabled in ADRC build`. Verified in SITL:
the mode is refused and the parameter values are untouched.

## Measured results (SITL, ArduPlane 4.7.3, 50 Hz loop)

Best tuned PID vs ADRC 3/6/0.5, 10 m/s wind with `SIM_WIND_TURB` 0.5 m/s (5% — a mild
day), 3 runs per side:

| Metric | Best PID | ADRC 3/6/0.5 | Winner |
|---|---|---|---|
| roll std | 10.10° | 12.29° | PID |
| roll range | 33.33° | 36.71° | PID |
| pitch std | 1.11° | 0.92° | ADRC |
| sign flips | 32.7 | 24.0 | ADRC |
| aileron travel | 8.95 us | 7.31 us | ADRC |
| elevator travel | 16.06 us | 10.86 us | ADRC |

Constant disturbance (in-flight `SERVO2_TRIM` step 1500 -> 1560): ADRC wins everything
(peak 3.39° vs 3.75°, IAE 0.38 vs 0.43, final drift 0.07° vs 0.19°).

Interpretation: **do not claim ADRC is better in general.** On this platform both are
bandwidth-limited by the same 50 Hz loop, outer attitude loop and servo authority;
turbulence at 0.5-2 Hz is above what either can chase. ADRC pays off for slow or
constant changes (CG shift, payload drop, trim) and for servo wear; PID wins raw roll
excursion in fast turbulence. Tuning PID to its own optimum costs ~2x servo travel
(0.08/0.15/0 -> 0.12/0.30/0.003) for ~1.4° less roll deviation.

Both ends converge on nearly the same effective proportional gain: ADRC `wc/b0` =
6 deg/(rad/s), tuned PID 0.12 rad = 6.9 deg/(rad/s).

### Hard case: gyro noise, 50% turbulence, rotating wind

Wind 8 m/s with `TURB 4`, `SIM_GYR1_RND` 0.1, wind direction stepped 270-0-90-180-270
every 20 s. 2 runs PID, 2 runs ADRC wo 6, 1 run ADRC wo 4:

| Metric | PID | ADRC wo 6 | ADRC wo 4 |
|---|---|---|---|
| roll std | 8.38 | 8.19 | **7.35** |
| pitch std | 4.27 | **3.97** | 4.20 |
| sign flips | **47.2** | 53.9 | 54.8 |
| aileron std | 31.7 | 32.1 | **29.0** |
| elevator std | **30.1** | 38.0 | 33.9 |
| transient max excursion | 16.8 | 13.8 | **11.1** |
| transient IAE | 5.21 | 4.51 | **4.36** |

At this noise level the PID/ADRC gap nearly closes. ADRC keeps the attitude and
wind-step transient advantage, but at `wo 6` the ESO chases noise and works the
elevator harder; `wo 4` restores servo calm and keeps the transient gain.
Rule for a noisy gyro: **slow the observer, not the controller.**

## Cost on the target board

MatekF405-Wing: `AP_ADRC::update` is 174 instructions, the sub-step loop 14
instructions per step, 4 sub-steps at the 300 Hz main loop — roughly 400-600 cycles
(~3 us) per axis. Two axes cost ~0.2% CPU; flash +836 B, RAM ~180 B. The F405 has a
single-precision FPU only, so keep the math in `float` (a bare `M_PI` silently falls
into software emulation).

## Warning: patch 0002 is a test hack

`0002-takeoff-full-throttle-test.patch` forces 100% throttle with no conditions
whenever `flight_stage == TAKEOFF`, instead of the stock `TKOFF_THR_MAX`/limited
ramp. It exists because the SITL comparison needed identical, repeatable takeoffs.
**Do not ship it on an airframe.** It is a separate file precisely so you can apply
0001 alone.

## Limitations and rollback

* Gains do not transfer across airframes. 3/6/0.5 is for ~1.5 m / 2-3 kg (the SITL
  model). A 2 m / 5 kg airframe needs `wc` 2.0-2.5, `wo` 5-6, `b0` 0.6-0.8, `FF`
  0.30-0.345. Convert a known-good PID baseline with `wc = P_pid * 57.3 * b0` and
  `wo = 2-3 * wc`.
* `ground_mode` is not special-cased in the ADRC branch; the disturbance clamp and
  the `b0` floor are what keep it sane on the ground.
* State lives in the aircraft, not in the firmware: flashing back to stock does not
  restore PID gains, and the same three parameters mean wc/wo/b0 here. **Before
  flashing stock firmware, write down the PID values you need afterwards** (stock
  roll 0.08 / 0.15 / 0, pitch 0.04 / 0.15 / 0 with `FF 0.345`), or the plane will
  fly with LADRC numbers interpreted as PID gains.

## How the patch in this repo was verified

1. `AP_ADRC.{h,cpp}` and the ADRC branch of `_get_rate_out()` are taken byte-for-byte
   from the working tree used for the SITL runs (ArduPlane 4.7.3, `d9c5097`); only the
   experimental INDI branch that shared that tree was dropped.
2. `git apply --check` against a pristine clone of `d9c5097` — clean.
3. After applying, all five touched files compare identical to that reference tree.
4. The patched tree was then rebuilt from scratch for `sitl` and for `MatekF405-Wing`
   with `hwdefs/novtol.hwdef`, to confirm the stripped tree still compiles and links
   for both targets. The ADRC code that produced the numbers above is unchanged.

## Credits and license

Patch written for ArduPlane 4.7.3; GPL-3.0, same as ArduPilot (see `LICENSE`).
Build, tuning and measurement done on a MatekF405-Wing target and ArduPlane SITL.
