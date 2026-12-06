# 50 · Flight-controller timing: loops, a scheduler, and a late loop

**Big idea:** a flight controller is one small processor doing *everything*: reading the IMU, estimating, controlling, driving the motors, and in between talking to the GPS, compass, barometer, battery, radio, ground station and SD card. Flying needs the control loop to run on time, every time. This lesson is about how a flight controller shares its time, and what happens when it runs out.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **28: Flight-controller timing: loops, a scheduler, a late loop**.

## 1 · The fast loop and the scheduler
ArduCopter's main loop runs **400 times a second**: every 2.5 ms.

1. The IMU has a new sample → the **fast loop** starts: read the IMU, update the estimator, run the attitude and rate controllers, send new commands to the motors. The time from the sample to the motors is the **latency**.
2. With the time left in the 2.5 ms, a **scheduler** runs slower tasks from a table: radio input (100/s), navigation (100/s), GPS (50/s), barometer, compass, battery (10/s), MAVLink in and out (every loop), logging (50/s)...
3. If everything takes longer than 2.5 ms, the next loop starts late: a **long loop**. IMU samples that arrived meanwhile are never used.

DroneLab simulates this CPU microsecond by microsecond, with each job taking a random time around its usual cost, and flies the drone with its controller run exactly when (and as late as) the CPU manages.

Three schedulers:
- **naive**: run every task that is due, in order, whatever the time.
- **time budget** (ArduPilot's AP_Scheduler): each task in the table *promises* a maximum time. It only starts if that fits in what is left of this loop; otherwise it waits for a later loop ("slips"). Important tasks are first in the table.
- **time budget + threads**: the same, and the slow SD card writing happens in its own low-priority thread. The main loop only copies the log data into a buffer.

## 2 · Results (F4 board, 400 Hz)

| Situation | Loop really ran | Long loops | IMU → motors | What gave way |
|---|---|---|---|---|
| Normal work, budget | 400 /s | 0 % | 0.92 ms | nothing (CPU 48 % busy) |
| Busy, **naive** | 390 /s | **10 %** | 2.1 ms (3.7 worst) | the fast loop: late, 75 samples lost |
| Busy, **budget** | 400 /s | 0 % | 1.1 ms | telemetry out 28 instead of 400 /s; terrain **never ran** |
| Busy, on an **H7** | 400 /s | 0 % | 0.40 ms | nothing (37 % busy) |
| Slow SD card, budget | 398 /s | 0.2 % | 3.3 ms worst | 6 stalls: worst gap **15.7 ms** |
| Slow SD card, threads | 400 /s | 0 % | 0.92 ms | nothing |

("Busy" = a companion computer and two ground stations flooding MAVLink, an optical-flow sensor, and a terrain/obstacle database. On the F4 that is more work than time.)

What to notice:
- **With too much work, something has to give.** The naive scheduler gives up the fast loop's timing. The budget scheduler protects it and lets the *least important* tasks slow down instead. That's the whole point of a priority table.
- **A task that never fits never runs.** The terrain task promised 1.4 ms; after the fast loop and the more important tasks there was never that much left, so it was **starved**: 0 runs. ArduPilot reports scheduler slips; the fix is to split the job into small pieces or give it its own thread.
- **A budget only works if tasks keep their promises.** The logger promised to be quick, then the SD card stalled for 15 ms. No scheduler can take back time already spent. Only moving the slow I/O to its own thread fixes it (ArduPilot does exactly this).
- **A faster processor** is the other way out: on the H7 everything fits with room to spare.

## 3 · The flight: when does timing hurt?
The drone holds 5 m while its roll is stepped ±20° every second.

| Loop rate | Gentle tune: wobble | Sharp tune: overshoot | Sharp tune: wobble |
|---|---|---|---|
| 400 Hz | 0.43° | 7.6° | 0.37° |
| 200 Hz | 0.45° | 8.2° | 0.54° |
| 100 Hz | 0.48° | 9.5° | 1.07° |
| 50 Hz | 0.52° | **12.5°** | **3.77°** |

- DroneLab's own gentle tune barely notices even 50 Hz: it reacts slowly, so a few milliseconds of delay don't matter.
- A **sharp tune** reacts fast, and then the delay of a slow loop shows: the drone overshoots and keeps wobbling. That's why racing flight controllers (Betaflight) run their rate loop at 2-8 kHz, and why ArduPilot boards with fast gyros can run the rate loop faster than the main loop.
- The 15 ms SD stalls and the busy F4's late loops hardly moved this drone: the motors keep their last command during a stall. On a real drone the bigger dangers are elsewhere: an estimator that expects regular samples, filters tuned for a fixed rate (the notch filters of lesson 25), and lost IMU samples.

## 4 · On a real ArduPilot
- `SCHED_LOOP_RATE` sets the main loop rate (400 Hz on copters).
- The **PM** log message counts long loops (`NLon`), the worst loop time (`MaxT`), and the CPU load. The **log doctor** (🩺) is the place to look for them.
- `SCHED_DEBUG` prints which tasks slip.
- Logging is buffered and written by an IO thread; `LOG_FILE_BUFSIZE` sets the buffer. A slow or failing SD card shows up as dropped log blocks.
- `FSTRATE_ENABLE` (fast rate thread) runs the rate controller faster than the main loop on boards with fast gyros.

## Self-check
1. Why does a time-budget scheduler keep the fast loop on time when there's too much work?
2. The logger promised 0.3 ms and the budget scheduler let it run. Why did the loop still end up 15 ms late?
3. Why does a slow loop hurt a sharp tune much more than a gentle one?

## Answers
1. It only starts a task when that task's promised time fits before the next IMU sample. The work that doesn't fit waits, and the least important tasks wait first.
2. The SD card stalled during the write: the task broke its promise. Once a task is running, the scheduler can't stop it. Slow I/O belongs in its own thread.
3. A loop at 50 Hz adds up to 20 ms of delay. A gentle tune reacts over hundreds of milliseconds, so 20 ms is small. A sharp tune reacts in tens of milliseconds, so the same delay is a big share of its reaction time: it overshoots and wobbles.
