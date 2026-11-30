# Real-time DC motor control on BeagleBone Black

Real-time closed-loop speed control of a DC motor on a **Linux PREEMPT_RT kernel**, with a **custom kernel driver** that measures the motor speed from an optical encoder.

**Pair project — [Rami Dridi](https://github.com/ramidr45) and [Hiba Allah Ghariani](https://github.com/hibaallahghariani)**, electrical engineering, ENIT (Tunis), real-time embedded systems course.

[![Demo video: open loop, closed loop and safety stop on the motor bench](docs/demo_thumb.jpg)](docs/demo.mp4)

**[▶ Watch the demo (2 min)](docs/demo.mp4)**: open loop vs real-time closed loop on the bench, both braked by hand, then the safety stop. Live terminal output zoomed in, French captions.

![Open loop vs closed loop under braking](docs/comparaison_bo_bf.png)

*Same setpoint, pulley braked by hand. Left: open loop, the duty cycle stays flat and the motor stalls. Right: real-time PID, the duty cycle rises to compensate and the speed returns to the setpoint.*

---

## Contents

1. [What the project does](#1-what-the-project-does)
2. [Hardware and pinout](#2-hardware-and-pinout)
3. [The kernel driver](#3-the-kernel-driver-ker_mod_speedmm)
4. [Validating the driver with a known signal](#4-validating-the-driver-with-a-known-signal)
5. [Why it is real-time](#5-why-it-is-real-time)
6. [The PID speed loop](#6-the-pid-speed-loop-moteur_pid)
7. [Results on the motor bench](#7-results-on-the-motor-bench)
8. [Build and run](#8-build-and-run)
9. [Troubleshooting](#9-troubleshooting)
10. [Repository layout](#10-repository-layout)

---

## 1. What the project does

The work was built in three stages, each one validated before the next relies on it:

```mermaid
flowchart LR
    A["1. Acquisition<br/>kernel driver timestamps<br/>encoder edges on P9_11"] --> B["2. Validation<br/>known PWM looped back<br/>+ latency measured with cyclictest"]
    B --> C["3. Control<br/>real-time PID drives<br/>the motor on the bench"]
```

```mermaid
flowchart TB
    subgraph US["User space - SCHED_FIFO 80"]
        PID["motor_pid<br/>50 ms loop"]
    end
    subgraph K["Linux 6.12 PREEMPT_RT"]
        ADC["IIO ADC driver<br/>in_voltage3_raw"]
        DRV["speed_measure.ko<br/>/proc/SpeedM_dev"]
        PWM["sysfs PWM<br/>EHRPWM1A"]
    end
    subgraph HW["Motor bench"]
        POT["Potentiometer<br/>P9_38 AIN3"]
        ENC["Optical encoder<br/>P9_11"]
        BR["L298N bridge + DC motor<br/>P9_14"]
    end
    POT --> ADC --> PID
    ENC -->|IRQ on each edge| DRV --> PID
    PID --> PWM --> BR
    BR -. shaft turns the encoder disc .-> ENC
```

- **Setpoint**: a 10-turn potentiometer read by the ADC.
- **Measurement**: the encoder period, timestamped in the kernel by our driver.
- **Command**: a PWM on P9_14, through an optocoupler, to an L298N bridge.

Target: BeagleBone Black (AM335x, single Cortex-A8), Debian 13, kernel `6.12.109-bone-rt-r72`. Everything is compiled **natively on the board**.

## 2. Hardware and pinout

| Pin | AM335x signal | Mode | Role |
|---|---|---|---|
| **P9_11** | gpio0_30 (pad `gpmc_wait0`, 0x870) | 7 | **encoder signal** in, 3.3 V max, IRQ on both edges |
| **P9_14** | EHRPWM1A | 6 | **PWM command** out, 100 Hz, to the optocoupler → L298N |
| P9_16 | EHRPWM1B | 6 | second bridge input, held at 0 % (fixed direction) |
| **P9_38** | AIN3 | — | potentiometer wiper (setpoint), 0 – 1.8 V |
| P9_32 / P9_34 | VDD_ADC 1.8 V / GNDA_ADC | — | potentiometer supply |
| P8_10 | gpio2_4 (pad `gpmc_wen`, 0x898) | 7 | toggled by the driver on each rising edge (scope probe) |
| P9_1 / P9_2 | GND | — | common ground with the interface board and the motor supply |

> **Electrical limits:** GPIO inputs accept **3.3 V**, ADC inputs only **1.8 V**. The encoder goes through an interface board; the potentiometer is supplied only from P9_32 / P9_34. The motor is never driven directly by a GPIO.

The encoder is **single-channel** (slotted disc + optical fork): it gives the speed, not the direction.

## 3. The kernel driver (`ker_mod_speedMM/`)

### Why in the kernel

An interrupt handled in the kernel is timestamped as soon as the edge arrives, without a context switch or waiting for a process to be scheduled. Polling a pin from user space would depend on the CPU load and waste CPU time; the driver costs nothing between two edges.

### Device-tree overlay (`SpeedMmeas.dts`)

On ARM, the hardware is not discovered automatically: the kernel reads a description, the *device tree*. Our overlay, applied by U-Boot at boot, does two things.

```dts
&am33xx_pinmux {
    speedm_pins: pinmux_speedm_pins {
        pinctrl-single,pins = <
            0x070 0x20 0x07   /* P9_11: pad gpmc_wait0, input + pull-down, mode 7 = gpio0_30 */
            0x098 0x08 0x07   /* P8_10: pad gpmc_wen,  output,            mode 7 = gpio2_4  */
        >;
    };
};
&{/} {
    SpeedM_device {
        compatible = "MP_emb,sm-pulse";          /* key matched by the driver   */
        pinctrl-names = "default";
        pinctrl-0 = <&speedm_pins>;              /* applied before probe()      */
        inputcapture-gpios    = <&gpio0 30 0>;   /* P9_11, active high          */
        inputcaptureLED-gpios = <&gpio2 4 0>;    /* P8_10                       */
    };
};
```

1. **Pin multiplexing**: each AM335x pad has up to 8 functions; we select mode 7 (GPIO). `0x070` is the pad offset, `0x20` enables the input. After boot, the pad register reads `0x27`, which we checked in `/sys/kernel/debug/pinctrl`.
2. **Device declaration**: a node whose `compatible` string the driver recognises, and the GPIOs it uses. The driver code contains **no pin number**: changing pins only means editing the overlay.

### Probe: matching and initialisation (`speed_measure.c`)

```c
static const struct of_device_id SpeedM_dt_ids[] = {
    { .compatible = "MP_emb,sm-pulse", }, { }
};
module_platform_driver(SpeedM_driver);
```

At `insmod`, the kernel finds the node with the same `compatible`, applies `pinctrl-0`, then calls `probe()`:

```c
desc_in  = devm_gpiod_get(dev, "inputcapture", GPIOD_IN);         /* -> property "inputcapture-gpios" */
desc_out = devm_gpiod_get(dev, "inputcaptureLED", GPIOD_OUT_LOW);
irq_num  = gpiod_to_irq(desc_in);
devm_request_irq(dev, irq_num, SpeedM_handler,
                 IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_NO_THREAD,
                 "SpeedM_irq", NULL);
proc_create("SpeedM_dev", 0444, NULL, &myops);
```

- The kernel appends `-gpios` to the name: `"inputcapture"` looks up `inputcapture-gpios` in the overlay.
- `devm_*` resources are released automatically when the module is removed or if probe fails.
- `IRQF_NO_THREAD`: under PREEMPT_RT, handlers normally run as kernel threads; this keeps ours as close to the edge as possible, so it must stay short and never sleep.

### Interrupt handler: the measurement

```c
static irqreturn_t SpeedM_handler(int irq, void *dev_id) {
    u64 tme   = ktime_get_ns();               /* 1. timestamp first                    */
    int level = gpiod_get_value(desc_in);     /* 2. 1 = rising edge, 0 = falling edge  */
    raw_spin_lock_irqsave(&sm_lock, flags);
    if (level) {
        if (T1) DT = tme - T1;                /* period: rising -> rising              */
        T1 = tme;
        gpiod_set_value(desc_out, !gpiod_get_value(desc_out));   /* toggle P8_10 */
    } else if (T1) {
        HT = tme - T1;                        /* high time: rising -> falling          */
    }
    raw_spin_unlock_irqrestore(&sm_lock, flags);
    return IRQ_HANDLED;
}
```

```
          ┌───────┐               ┌───────┐
P9_11 ────┘       └───────────────┘       └────
          T1      ↑               ↑ now
          ├─ HT ──┤               │
          ├────────── DT ─────────┤
```

- **DT** is the encoder period: the shorter it is, the faster the motor turns.
- **HT** is the high time; with a test PWM, HT / DT gives the duty cycle.
- The **`raw_spinlock`** matters twice: the 64-bit values are read in two instructions on this 32-bit CPU (a torn read is possible without a lock), and under PREEMPT_RT only a *raw* spinlock can be taken in hard-IRQ context.

### The `/proc/SpeedM_dev` interface

Reading the file returns one line, `"DT HT"`, in nanoseconds. If the motor stops, no edge arrives and the last period would stay frozen, so the driver returns the time elapsed since the last edge instead:

```c
since = now - T1;
if (since > dt) {                 /* no edge for longer than one period: slowing down or stopped */
    dt = since;
    ht = gpiod_get_value(desc_in) ? since : 0;
}
```

A stopped motor is therefore seen as a period that keeps growing, never as a motor still turning.

### Kbuild Makefile

```make
obj-m += speed_measure.o
KDIR ?= /lib/modules/$(shell uname -r)/build
all: dtbo
	make -C $(KDIR) M=$(CURDIR) modules
SpeedMmeas.dtbo: SpeedMmeas.dts
	dtc -@ -I dts -O dtb -o $@ $<
```

- `obj-m` declares the module; `-C $(KDIR)` uses the Makefile and configuration of the **running** kernel (package `linux-headers-$(uname -r)`); `M=` points to our sources.
- `dtc -@` keeps the symbols so the overlay can reference `&gpio0` or `&am33xx_pinmux` by name.

## 4. Validating the driver with a known signal

To test a measuring instrument, you feed it a signal you know exactly. Without the motor, `test_pwm/pwm_ramp` generates a 100 Hz PWM on P9_14 whose duty cycle rises from 10 % to 100 % in 10 % steps every 100 ms; a wire loops it back to P9_11. At the end of each step, the program compares the commanded duty with HT / DT read from the driver.

![Driver validation](docs/validation_module.png)

| | With live SSH display | Output written to a file |
|---|---|---|
| Period error, mean | −50 µs | 3 µs |
| Period error, std | 108 µs | 62 µs |
| Peaks | ≈ 190 µs | ≈ 125 µs (1.25 % of 10 ms) |

**Why there is an error at all.** DT is the difference of two timestamps, each delayed by 0 to about 100 µs (the board latency measured by cyclictest, below). The remaining peaks are the platform's own latency: the driver adds no noticeable error. For the real encoder (period 11.6 – 47.9 ms), 120 µs is 0.25 – 1 %.

**Why the live display made it worse.** The errors repeated at the same steps in every cycle: printing each line to the PC over USB networking happened at the same point of every cycle and delayed some edges. Writing the output to a file nearly halved the standard deviation.

## 5. Why it is real-time

Real-time does not mean fast: it means the **worst-case delay is bounded and known**.

| Mechanism | Where | Effect |
|---|---|---|
| **PREEMPT_RT kernel** (`/sys/kernel/realtime` = 1) | whole system | the kernel is preemptible almost everywhere; IRQ handlers run as prioritised threads |
| `SCHED_FIFO` priority 80 | PID loop, PWM ramp | the control loop pre-empts every normal task |
| Encoder IRQ thread at FIFO 90 + `IRQF_NO_THREAD` handler | driver | edges are timestamped before anything else runs |
| Absolute period, `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` | PID loop (50 ms) | no drift, delays never accumulate |
| `mlockall`, no blocking I/O in the loop | PID loop, PWM ramp | no page faults; display and CSV logging go through a lock-free ring buffer |

```c
pthread_attr_setschedpolicy(&a, SCHED_FIFO);
pthread_attr_setschedparam(&a, &sp);                       /* priority 80 */
pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);  /* otherwise the two lines above are ignored */
```

**Proof by measurement** — `cyclictest` wakes a thread every 1 ms and records how late each wake-up is (60 000 wake-ups):

| Condition | Priority | Min | Mean | **Max** |
|---|---|---|---|---|
| Idle | FIFO 90 | 12 µs | 14 µs | **88 µs** |
| hackbench + `yes` load | FIFO 90 | 13 µs | 39 µs | **100 µs** |
| Same load | normal (SCHED_OTHER) | 58 µs | 156 µs | **5 167 µs**, 1 612 wake-ups lost |

With PREEMPT_RT **and** a FIFO priority, the worst case stays near 100 µs even with the CPU saturated; without the priority, on the same kernel, it reaches 5.2 ms. On the motor bench, the 50 ms PID loop woke up at most **388 µs** late (< 1 % of its period).

This is real-time demonstrated by measurement on Linux, not a formally certified hard real-time RTOS.

## 6. The PID speed loop (`moteur_pid/`)

### The control chain

```mermaid
flowchart LR
    POT["Potentiometer<br/>adc 0..4095"] --> TC["Tc = setpoint period (µs)"] --> IC["pwmC = inter_lin(Tc)"]
    ENC["Driver /proc<br/>DT"] --> TM["Tm = measured period (µs)"] --> IM["pwmM = inter_lin(Tm)"]
    IC --> E(("error<br/>pwmC − pwmM"))
    IM --> E
    E --> PID["pid_update"] --> D["duty → P9_14 → L298N"]
```

Every 50 ms:

```c
adc  = filtered potentiometer reading;                 /* mean of 4 reads + 1st-order low-pass   */
Tc   = ((minS - maxS) * adc >> 12) + maxS;             /* 0 -> 47 854 µs (slow), 4095 -> 11 613 µs (fast) */
Tm   = DT / 1000;                                      /* from the driver                        */
pwmC = inter_lin(clamp(Tc, minS, maxS));               /* duty the motor needs for Tc            */
pwmM = inter_lin(clamp(Tm, minS, maxS));               /* duty that corresponds to Tm            */
duty = open_loop ? pwmC : pid_update(pwmC, pwmM, dt);  /* -o: open loop, otherwise closed loop   */
```

**Why convert through `inter_lin` before the PID?** A period *decreases* when the speed increases, so comparing periods directly would invert the sign of the error. `inter_lin` (the motor's static characteristic, 50 points measured on the bench) turns both into an "equivalent duty" that *increases* with speed: `pwmC − pwmM > 0` means "too slow", and the PID raises the command.

**Open loop vs closed loop.** In open loop (`-o`), the duty comes only from the table: if the motor is braked, nothing reacts. In closed loop, the measured speed is compared with the setpoint every 50 ms and the PID corrects the duty: P reacts to the current error, I removes the steady-state error, D damps the response.

### Working with a binary-only library

`inter_lin` and `pid_update` come from the instructor's `libcustomlib.a`, supplied without sources (not redistributed here). It was characterised with `nm`, `objdump` and `qemu-arm` against a first-order motor model before being trusted:

| Finding | Consequence in `motor_pid.c` |
|---|---|
| `KP`, `KI`, `KD` are 8-byte variables | declared `int64_t` |
| Library not built with `-fPIC` | linked with `-no-pie` |
| `inter_lin` returns −1 outside its table | period clamped to [minS, maxS] first |
| `pid_update` output limited to [2.16 ms, 100 ms] | output clamped to the 10 ms PWM period |
| Gains in Q16 fixed point (KP ≈ 0.93) | gains kept as given |
| `dt` in ns oscillates in simulation, `dt` in µs converges | µs by default, `-d ns` to compare |

### Safety and usability

| Feature | Why |
|---|---|
| Setpoint filter (`-f`) | the motor and PWM add ±400 counts of noise to the ADC |
| Dead zone (`-z`, adc < 100 → duty 0) | the table starts at 21.6 % duty, so the motor would otherwise never stop |
| Safety stop | no rotation measured with duty > 90 % for 2 s (disconnected sensor, stalled motor) → PWM off |
| Built-in timing statistics and CSV log | prove the real-time behaviour and plot the response |

## 7. Results on the motor bench

Both runs at the same setpoint (≈ 40 Hz encoder frequency), pulley braked by hand (figure at the top of this page):

| | Open loop (`-o`) | Closed loop (real-time PID) |
|---|---|---|
| Duty cycle when braked | stays at ≈ 45 %: the command ignores the speed drop | rises from ≈ 44 % to 100 % in about 0.7 s |
| Speed when braked | falls to zero until the brake is released | the controller fights back up to full duty; this brake was strong enough to stall the motor even at 100 % |
| Steady state | small offset between setpoint and measurement | measurement on the setpoint, offset removed by the integral term |

**Observed limitation — integral wind-up.** While the motor is stalled, the output is saturated at 100 % but the error stays large, so the integral keeps growing. On release, the speed overshoots to ≈ 88 Hz before settling back in about 3 s. The standard fix is anti-windup (freeze the integral while the output is saturated); the instructor's library does not expose it, so this is the next improvement.

## 8. Build and run

All commands run **on the board** unless stated otherwise.

```bash
# once: kernel headers and device-tree compiler
# (no internet on the board over USB: download the .deb on the PC, scp it, then sudo dpkg -i)
sudo apt install linux-headers-$(uname -r) device-tree-compiler

# driver and overlay
cd ker_mod_speedMM && make
sudo cp SpeedMmeas.dtbo /boot/dtbs/$(uname -r)/overlays/
#   in /boot/uEnv.txt, enable a free slot:  uboot_overlay_addr6=SpeedMmeas.dtbo
sudo reboot
ls /proc/device-tree/SpeedM_device          # the overlay is loaded

# after every boot
sudo date -s "YYYY-MM-DD HH:MM"             # no RTC battery; avoids "clock skew" in make
sudo insmod speed_measure.ko
cat /proc/SpeedM_dev                        # "DT HT" in ns

# driver validation (wire P9_14 -> P9_11, interface board removed)
cd ../test_pwm && make && sudo ./pwm_ramp -n 5

# motor bench (course library in moteur_pid/customlib, see its README)
cd ../moteur_pid && make
sudo ./motor_pid -a 3 -o -l /tmp/bo.csv     # open loop
sudo ./motor_pid -a 3 -l /tmp/bf.csv        # closed loop, real-time PID ('q' to stop)

# on the PC: plots
scp debian@192.168.7.2:/tmp/bo.csv debian@192.168.7.2:/tmp/bf.csv .
gnuplot compare.gp                          # -> comparaison.png
```

Latency measurement in three conditions: `cyclictest/cyclic_mesures.sh`, then `gnuplot cyclictest.gp` on the PC.

## 9. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `Impossible de recuperer les GPIOs` | overlay not loaded, or `-gpios` names inconsistent | check `/proc/device-tree/SpeedM_device` |
| `/proc/SpeedM_dev absent` | module not loaded (not automatic at boot) | `sudo insmod speed_measure.ko` |
| `Temporary failure resolving` | no internet on the board over USB | download on the PC, `scp`, `dpkg -i` |
| `Clock skew detected` | no RTC battery | `sudo date -s ...` |
| `make: 'motor_pid' is up to date` after unzip | source older than the binary | `make clean && make` |
| `recompile with -fPIC` | non-PIC library + PIE by default | `-no-pie` (already in the Makefile) |
| ADC value drifts and never reaches 0 | input not connected (floating) | find the channel that follows the knob and stays stable |
| `ARRET SECURITE` | no rotation measured at duty > 90 % | motor supply, sensor connector |
| `Input/output error`, `command not found` while the motor runs | motor disturbs the board supply, microSD access lost | separate 5 V supply for the board, common ground |

## 10. Repository layout

| Folder | Content |
|---|---|
| `ker_mod_speedMM/` | `speed_measure.c` (platform driver), `SpeedMmeas.dts` (overlay), kbuild `Makefile` |
| `test_pwm/` | `pwm_ramp.c`: real-time PWM ramp generator used to validate the driver |
| `plot_erreur/` | `extraire.sh` (awk: scaling, moving average, per-level mean / std), `erreur.gp` |
| `cyclictest/` | latency measurement script and histogram plot |
| `moteur_pid/` | `motor_pid.c` (open / closed loop), `motor.gp`, `compare.gp`, `customlib/` (course library, not included) |
| `docs/` | figures, `demo.mp4` (bench demo video) |
| `demo.sh`, `etape0_diag.sh` | driver demo in a loop, board diagnostics |

## Authors

**[Rami Dridi](https://github.com/ramidr45)** and **[Hiba Allah Ghariani](https://github.com/hibaallahghariani)** — pair project, 3rd-year electrical engineering, ENIT (Tunis).
