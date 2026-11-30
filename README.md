# Real-time DC motor control on BeagleBone Black

Real-time closed-loop speed control of a DC motor on a **Linux PREEMPT_RT kernel**, built in three validated stages:

1. **Acquisition** — a Linux **platform driver** timestamps every edge of an incremental encoder on P9_11 and exports the period through `/proc/SpeedM_dev`. The hardware is described by a **device-tree overlay**.
2. **Validation** — without the motor, a PWM ramp generated on P9_14 is looped back into P9_11 so the driver is measured against a known signal; **cyclictest** quantifies the board's own latency.
3. **Control** — on the motor test bench, a potentiometer sets the speed, the driver measures it, and a **real-time PID** running in a `SCHED_FIFO` thread drives an L298N bridge.

Target: BeagleBone Black (AM335x), Debian 13, Linux 6.12 **PREEMPT_RT**. Everything is compiled natively on the board.

Pair project by **Rami Dridi** and **Hiba Allah Ghariani** (ENIT, real-time embedded systems).

![Driver validation](docs/validation_module.png)

## Why it is real-time

Real-time here means a **bounded, measured worst-case delay**, obtained by combining a real-time kernel with real-time scheduling:

| Mechanism | Where | Effect |
|---|---|---|
| **PREEMPT_RT kernel** (`6.12.109-bone-rt`, `/sys/kernel/realtime` = 1) | whole system | the kernel is preemptible almost everywhere; interrupt handlers run as prioritised threads, so latency is bounded |
| `SCHED_FIFO` priority 80 | PID loop, PWM ramp | the control loop pre-empts every normal task |
| Encoder IRQ thread at FIFO 90, `IRQF_NO_THREAD` handler | driver | edges are timestamped before anything else runs |
| Absolute periodic wake-up, `clock_nanosleep(TIMER_ABSTIME)` | PID loop (50 ms) | no drift, delays never accumulate |
| `mlockall`, no blocking I/O in the loop | PID loop, PWM ramp | no page faults; display and CSV logging go through a lock-free ring buffer |

Result: the 50 ms PID loop wakes up at most **367 µs** late on the bench (< 1 % of the period), and cyclictest shows a **100 µs** worst case under heavy load with `SCHED_FIFO`, against **5.2 ms** with normal scheduling on the same kernel. This is real-time demonstrated by measurement (PREEMPT_RT), not a formally certified hard real-time RTOS.

## Key results

| Measurement | Result |
|---|---|
| Wake-up latency, idle, `SCHED_FIFO` 90 (cyclictest, 60 000 cycles) | max **88 µs** |
| Wake-up latency, hackbench + CPU load, `SCHED_FIFO` 90 | max **100 µs** |
| Same load, normal scheduling | max **5 167 µs**, 1 612 wake-ups lost |
| Driver timestamp error on a 10 ms period (PWM loop-back) | ≈ ±120 µs peaks, std 62 µs — the platform latency, not the driver |
| Control loop (50 ms period) on the bench | wake-up delay ≤ 367 µs, compute time ≈ 1 ms max |

## Closed loop vs open loop on the motor bench

Same setpoint (≈ 40 Hz encoder frequency), pulley braked by hand in both runs:

![Open loop vs closed loop under braking](docs/comparaison_bo_bf.png)

| | Open loop (`-o`) | Closed loop (real-time PID) |
|---|---|---|
| Duty cycle when braked | stays at ≈ 45 %: the command ignores the speed drop | rises from ≈ 44 % to 100 % within about 0.7 s |
| Speed when braked | falls to zero and stays there until the brake is released | the controller fights back up to full duty; this brake was strong enough to stall the motor even at 100 % |
| Steady state | small offset between setpoint and measure (static map only) | measure on the setpoint, offset removed by the integral term |

**Observed limitation:** braking hard enough to stall the motor drives the PID into saturation (100 %). The integral term keeps accumulating while saturated, so on release the speed overshoots to ≈ 88 Hz before settling back in about 3 s (integral wind-up). An anti-windup scheme (freezing the integral while the output is saturated) is the next improvement.

## Repository layout

| Folder | Content |
|---|---|
| `ker_mod_speedMM/` | `speed_measure.c` (platform driver), `SpeedMmeas.dts` (overlay: pinmux + GPIO binding), kbuild `Makefile` |
| `test_pwm/` | `pwm_ramp.c`: real-time PWM ramp 10 → 100 % every 100 ms, compares setpoint and driver measurement |
| `plot_erreur/` | `extraire.sh` (awk: scaling, moving average, per-level mean / std) and `erreur.gp` (gnuplot) |
| `cyclictest/` | latency measurement in three conditions and histogram plot |
| `moteur_pid/` | `motor_pid.c`: PID speed loop with an open-loop mode `-o` (setpoint filter, dead zone, safety stop, CSV log), `motor.gp`, `compare.gp` |
| `docs/` | 33-page technical guide (French) explaining every source line by line, procedure notes |

## How it works

### Driver (`ker_mod_speedMM/`)

- The overlay muxes P9_11 (`gpio0_30`, input, pad 0x870) and P8_10 (`gpio2_4`, output) in mode 7 and declares a node `compatible = "MP_emb,sm-pulse"`.
- At `insmod`, the kernel matches that node and calls `probe()`: GPIOs are requested with `devm_gpiod_get`, an IRQ is attached to both edges with `IRQF_NO_THREAD` so the timestamp is taken as early as possible under PREEMPT_RT.
- The handler reads `ktime_get_ns()` first, then updates the period `DT` (rising → rising) and high time `HT` (rising → falling) under a `raw_spinlock` (64-bit values on a 32-bit CPU).
- `/proc/SpeedM_dev` returns `"DT HT"` in ns. When edges stop, `DT` grows with the time since the last edge, so a stopped motor is never reported as spinning.

### PID loop (`moteur_pid/`)

```
setpoint : potentiometer (AIN3) -> Tc (µs) -> inter_lin -> pwmC ─┐
                                                                  pid_update -> duty -> P9_14 -> L298N
measure  : encoder (P9_11) -> driver -> Tm (µs) -> inter_lin -> pwmM ─┘
```

Both setpoint and measurement are converted through the motor's static characteristic so the PID compares two quantities that grow with speed. The instructor's PID library is only available as a binary; it was characterised with `nm`, `objdump` and `qemu-arm` against a first-order motor model (gain width, output limits, `dt` unit) before use.

## Build and run (on the board)

```bash
# once: kernel headers + device tree compiler
sudo apt install linux-headers-$(uname -r) device-tree-compiler

# driver + overlay
cd ker_mod_speedMM && make
sudo cp SpeedMmeas.dtbo /boot/dtbs/$(uname -r)/overlays/
# add  uboot_overlay_addr6=SpeedMmeas.dtbo  to /boot/uEnv.txt, then reboot
sudo insmod speed_measure.ko
cat /proc/SpeedM_dev

# validation (wire P9_14 -> P9_11)
cd ../test_pwm && make && sudo ./pwm_ramp -n 5

# PID loop on the motor bench (needs the course library, see moteur_pid/customlib)
cd ../moteur_pid && make
sudo ./motor_pid -a 3 -o -l /tmp/bo.csv   # open loop: duty = inter_lin(setpoint), no feedback
sudo ./motor_pid -a 3 -l /tmp/bf.csv      # closed loop: real-time PID
```

The full step-by-step procedure, the troubleshooting table and the measurements are in [`docs/Guide_BBB_module_noyau_temps_reel.pdf`](docs/Guide_BBB_module_noyau_temps_reel.pdf).

## Status

- Driver, overlay and loop-back validation: done.
- Real-time PID loop: validated on the bench around 40 Hz, including the braking test above (open loop vs closed loop).
- Next steps: anti-windup, full-speed-range tests with a separate 5 V supply for the board (the motor once disturbed the board's supply and its microSD access).

## Authors

Pair project — **Rami Dridi** and **Hiba Allah Ghariani**, electrical engineering, ENIT (Tunis). Course: real-time embedded systems.
