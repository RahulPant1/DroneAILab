# 47 · GPS spoofing: noticing a fake GPS, and staying safe

**Big idea:** GPS signals from space are extremely weak, and anyone can transmit a stronger fake. A **spoofer** makes a receiver report a position *the spoofer* chooses. A drone that holds its position by GPS will then fly wherever the spoofer leads it, while believing it hasn't moved. This lesson is about **defence**: how a drone can notice, and what it should do. (Transmitting on GPS frequencies is illegal almost everywhere; everything here is simulated.)

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **25: GPS spoofing: notice it, stay safe**.

## 1 · Three spoofers
The drone hovers 10 m up in a light wind. 20 s in, the simulated spoofer takes over:

- **Jump**: the fix suddenly moves 12 m. Crude.
- **Hasty drag**: the fake position starts exactly where the drone is, then slides away, getting up to speed in half a second.
- **Careful drag**: the same, but it speeds up very gently (0.05 m/s²), then slides steadily. Position and speed agree with each other perfectly.

The drone sees "I've drifted east!" and flies west to correct it. The real drone goes west, and keeps going.

## 2 · Three ways to notice
1. **The EKF's own gates** (every flight controller has these, lesson 24): a GPS reading more than 5 σ from the prediction is rejected.
2. **An innovation monitor**: the *innovation* is "GPS minus what the filter predicted", divided by its expected size. Squared and added up, that's the **NIS**, which should average about 2. Averaged over 2 s it stays near 2-3 on a normal flight. Much higher means the GPS keeps disagreeing with what the IMU feels.
3. **A cross-check** with a sensor the spoofer can't reach: a downward **optical-flow camera** (lesson 33) measures speed over the ground. GPS speed and flow speed must agree, and so must how far each says the drone moved in the last 10 s.

When one of these raises an alarm (for 1 s), the drone **stops using GPS**. With the flow camera it holds its spot on flow. Without one it can't know its position any more, so it does what ArduPilot does: lands straight down, level, where it is.

## 3 · Results (drag speed 0.5 m/s)

| | EKF gates only | Innovation monitor | Flow cross-check |
|---|---|---|---|
| **Jump** | ❌ rejected for 10 s, then gave in: ended **12.6 m** off | ✅ 1.3 s; landed, wind took it 17 m | ✅ 1.3 s; stayed within **0.9 m** |
| **Hasty drag** | ❌ led **30 m** away | ✅ 1.6 s; landed 7 m off | ✅ 2.7 s; within 1.9 m |
| **Careful drag** | ❌ led **28 m** away | ❌ led **28 m** away | ✅ 7.8 s; within 2.2 m |

And no false alarms: 8 normal flights with a poor, wandering GPS, for each detector.

Three things to notice:
- **The gates give in.** After 10 s of rejecting GPS, EKF3 (and DroneLab's EKF) decides "maybe *I'm* the one who's wrong" and jumps to the GPS. That's right for a real glitch after a long outage, and exactly wrong for a spoofer who simply waits.
- **A careful spoofer is invisible to the filter.** At a steady speed nothing is accelerating, so the IMU has nothing to contradict, and the GPS story is perfectly consistent. Meanwhile the drone believed it was never more than 0.2 m from its spot. **Only an independent sensor** catches it.
- **Noticing is only half the job.** Without another way to know its position, the safe reaction (land now) still ends up metres away because of the wind.

## 4 · What real drones do
- **Several independent sensors**: optical flow, visual odometry, a second GNSS antenna (a spoofer at one spot gives both antennas the same position, which real geometry can't do), a camera matching the map.
- **Receiver checks**: signal strength that is too strong or too equal across satellites, the receiver's automatic gain (AGC), clock jumps, and satellites that shouldn't be visible.
- **Signed GNSS** (Galileo OSNMA) proves the navigation messages came from the satellites.
- In ArduPilot: `EK3_SRC` sets the position and velocity sources (GPS, flow, external navigation), and the source can be switched in flight.

## Self-check
1. Why does a drone being spoofed fly *away* from the fake drift?
2. Why can't the innovation monitor catch the careful drag?
3. Your drone has a flow camera but only works up to 30 m. What happens if it's spoofed at 80 m?

## Answers
1. Position hold corrects the error it *sees*. The fake fix says "you drifted east", so it flies west, for real.
2. The monitor compares GPS with the IMU. At a steady speed there's no acceleration for the IMU to disagree with, and position and speed are faked consistently.
3. The cross-check has no data, so only the filter's checks remain: a careful spoofer would win. Know your checks' limits (height, light, texture), and keep a second one.
