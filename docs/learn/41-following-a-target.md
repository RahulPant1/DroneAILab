# 41 · Following a moving target: see it, track it, keep up

**Big idea:** a "follow me" drone does three jobs, again and again, ten times a second:
1. **See it.** Find the target in the camera picture.
2. **Track it.** Turn those sightings, which are a bit wrong and sometimes missing, into *where it is* and *how fast it's going*.
3. **Follow it.** Fly to a spot behind it, and tell the motors how fast the target is going.

In DroneLab: 🎮 Play → **🎯 Chase**. A 🚶 walker, a 🚲 cyclist or a 🚗 red car sets off along the road east of home when you take off. Keep it in your camera's picture for two minutes.

## 1 · Seeing it
The drone has a **gimbal camera** (80 × 60 pixels here). A gimbal is a motorised holder that keeps the camera steady when the drone tilts. It tilts up and down by itself to keep the target in the middle. Turning left and right is the drone's job.

The **detector** looks for the target's colour: pixels that are much redder than they are green or blue. That's the simplest detector there is. Real drones use a neural network trained on thousands of pictures of people and cars, but the idea is the same: *picture in, box round the target out*. The green box in the camera picture is what it found.

Then **geolocation**: the box's middle is a direction from the camera. Follow that ray down until it reaches the target's middle height (a car is about 1.5 m tall, so 0.75 m up) and you have its position on the map. This uses where the drone **thinks** it is, so GPS error goes straight into the answer.

## 2 · Tracking it: the Kalman filter again
Sightings jump about a little, and sometimes there are none at all: a tree, a house, or the camera looking the wrong way. The **tracker** is a Kalman filter (lesson 24) with a simple belief: *things keep going at the same speed*.
- Each sighting nudges its position, and from how the sightings move it works out the **speed** (the cyclist's 4.5 m/s, say).
- 🟢 **LOCKED**: it saw the target in the last half second.
- 🟡 **GUESSING**: hidden! It keeps moving the target along at its last speed. The dotted line in the 3D view shows where it expects the target over the next 3 seconds.
- 🔴 **LOST**: four seconds without a sighting. The guess is no good any more.

Watch the dotted line at a crossroads: the tracker thinks *"straight on"*, the car turns, and the guess is wrong until the next few sightings show the new direction.

## 3 · Following it: tell it the speed
The autopilot (🤖 Follow) aims for a spot behind the target: 7 m for a walker, 10 m for a cyclist, 14 m for a car. There are two ways (Lab experiment 20 flies both on the same route):

| | 🚶 walker 1.4 m/s | 🚲 cyclist 4.5 m/s | 🚗 car 8 m/s |
|---|---|---|---|
| 🐢 **position only** (fly to where it was seen) | keeps up (85 % in view) | falls behind (48 %) | left far behind (27-37 %) |
| ⚡ **with speed** (feedforward) | 87 % | 90 % | 92-97 % |

Why? A plain position controller has a **speed limit**: 3 m/s here (ArduPilot calls it WPNAV_SPEED). It can never catch anything faster. With **feedforward** the autopilot is *told* the target's speed, so it flies at that speed and only corrects the small leftover error. Measured: 0.3 m behind its spot at 7.6 m/s. It's the same trick as the racing autopilot in lesson 21: don't wait for an error, use what you already know.

## Playing it
- **🔦 Spotlight** (on at the start): the nose stays on the target while you fly with W/A/S/D and R/F. DJI drones have a mode with the same name.
- **⭐ 50 % · ⭐⭐ 70 % · ⭐⭐⭐ 85 %** of the two minutes in the camera's picture. Not where the target *was*, but what the picture *showed*.
- **People:** never closer than 5 m (real drone rules say keep away from people you're not with). A ⚠ shows if you do.
- Trees are up to 11 m tall: flying low by a forest road, they hide the target and they hit the drone. Higher sees further, but the target gets smaller in the picture.
- 🤖 Follow is fun to watch, but that round doesn't count for stars.

## Self-check
1. The camera saw the cyclist at 10.0 s and 10.1 s, 0.45 m apart. How fast is it going?
2. The car goes behind a house for 2 s. What does the tracker do, and what does the drone do?
3. Why can't "position only" keep up with the car, however long you wait?
4. Your drone's GPS is 2 m off to the east. Where does the drone think the car is?

## Answers
1. 0.45 m / 0.1 s = 4.5 m/s. That's how the Kalman filter learns the speed (it averages many sightings, so one bad one doesn't fool it).
2. The tracker keeps moving its guess along at the last speed (🟡 guessing); with feedforward the drone keeps flying at that speed too. When the car comes out, the next sighting corrects the guess.
3. Its controller won't go faster than 3 m/s, and the car does 8 m/s: the gap grows by 5 m every second.
4. 2 m east of where it really is: the drone works out the car's position from its own, so its own error comes along too.
