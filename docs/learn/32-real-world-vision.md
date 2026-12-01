# 32 · Real-world vision models on a laptop: depth from one camera, and photos to a 3D map

**Big idea:** two tools real drone people use every day now run inside DroneLab, on this laptop's CPU, offline:
- **Depth Anything V2** guesses depth from a single picture. It's an AI model with 25 million parameters (Apache-2.0).
- **COLMAP** turns survey photos into a 3D map. This is photogrammetry, the same maths as in commercial mapping apps (BSD licence).

The simulator knows the true depth of every pixel and the true shape of the ground, so we can **grade** both, not just admire the pictures.

## The camera
`backend/vision/render.py` is a small ray-caster written in NumPy. For every pixel it follows a ray into the scene (walls, trees, the ground, the hills) and returns two things:
- the **colour picture**, textured so the models have something to see;
- the **true depth** of every pixel, which is the answer key.

It uses the camera convention every vision library uses: x right, y down, z out of the lens.

## Part 1 · Lab 14: depth from one camera
- **What the model gives:** a number per pixel, bigger = nearer, with **no units**. A toy house close up and a real house far away give the same picture. Maths-wise its output is `a / depth + b`, with `a` and `b` unknown.
- **How a drone gets metres:**
  - It knows its height (from the barometer) and its tilt (from the IMU).
  - So for every pixel below the horizon, it knows how far away flat ground *would* be.
  - Fit `a` and `b` on those pixels, then read off every other pixel.
- **Two catches:**
  1. Some of those "ground" pixels are really a wall standing on the ground. A plain best fit gets dragged toward the wall. **RANSAC** fixes that: try 300 random pairs of pixels, and keep the scale that most pixels agree with.
  2. Sometimes there's no ground in view at all, because a wall fills the picture. The fit then locks onto the wall and gives nonsense. The drone can catch this itself: with the right scale, *nothing below the horizon can be farther away than the ground there*, because you can't see through the ground. If more than 10 % of the picture would be under the ground, it refuses.

### What it measured (24 random views, 320 × 240, 0.3 s per picture)
| | Building | Forest |
|---|---|---|
| Error of the whole depth picture (AbsRel), scaled with the **true** depth | 2.6 % | 4.1 % |
| The same, scaled from the **ground** (what a real drone can do) | 6.4 % | 4.8 % |
| Views it refused to scale | 6 of 12 | 3 of 12 |
| True distance to the obstacle in those refused views | all ≤ 2.3 m | all ≤ 2.3 m |

"It can't tell" only happens close up, so **"can't tell" = brake** is a sound rule.

### The camera brake (Lab 14 itself: flying at 1 m/s straight at an obstacle)
| Run | Distance error | Braked at |
|---|---|---|
| Forest, camera tilted 10° down | 0.29 m | 1.42 m from the tree (asked: 1.5) |
| Building, down the hall | 0.28 m | 1.41 m from the cupboard |
| Building, scaled with the true depth | 0.12 m | 1.41 m |
| Forest, camera **level** (0°) | 0.57 m | **never braked** |

The last row is the important one:
- A level camera at 1.5 m height sees no ground closer than 2.9 m.
- So close to a tree it calibrates on far ground only, and the error grows exactly where it matters: it said 1.7 m when the tree was 0.6 m away.
- That's why obstacle cameras on drones point slightly **down**.

Even tilted down, very close up the estimate stops shrinking: at 0.6 m from the tree it still said 1.3 m. The brake must fire before that, so set it well above the closest distance you care about.

### Your own photo
Lab 14 has **📷 Try it on your own photo**:
- The browser shrinks the picture and sends the pixels to the server; nothing leaves the laptop.
- You get a depth picture back, yellow = near, blue = far.
- It's *relative*: we don't know your camera's height or tilt, so it can't say metres.

## Part 2 · Lab 15: photos to a 3D map (photogrammetry)
1. **Survey:** a lawnmower pattern over the hill valley. Each photo shares **75 %** with the next and **60 %** with the next line. Every photo has a little tilt, as in wind. Each photo's **GPS tag** is wrong by about 1 m (1.5 m in height).
2. **Features:** SIFT finds about 2,500 distinctive little patches per photo.
3. **Matching:** the same patch found in two photos. Matches that break two-view geometry are thrown out.
4. **Structure from motion:** start from two photos and triangulate their shared points. Then add photos one by one, and keep re-fitting everything together (bundle adjustment).
5. **Georeferencing:** SfM gives the right shape but no metres, position or north. Line up the photo positions it found with all the GPS tags at once (scale + rotation + shift, Umeyama's method).
6. **Map:** points → a 2 m height grid → saved as the terrain **"Mapped from survey photos"**. Pick it in the terrain list and fly over your own map.

### What it measured (made-up hills, 40 m up, 640 × 480 photos)
| Run | Photos | Placed | Photo position error (GPS tags → COLMAP) | Ground height error | Area mapped | Time |
|---|---|---|---|---|---|---|
| Normal overlap, 1 m GPS | 50 | 50 | 1.98 → **0.42 m** | 0.40 m | 100 % | 64 s |
| Not told the lens | 50 | 50 | 1.98 → 0.42 m | 0.40 m | 100 % | 63 s |
| RTK GPS (2 cm) | 50 | 50 | 0.04 → **0.01 m** | **0.04 m** | 100 % | 59 s |
| Low overlap (50 % / 30 %) | 18 | 18 | 1.85 → 0.80 m | 0.36 m | **50 %** | 14 s |
| 60 m up | 28 | 28 | 2.01 → 0.51 m | 0.37 m | 98 % | 28 s |

- **Averaging beats every single GPS fix.** Each tag was about 2 m off, yet the photo positions came out 0.4 m off, because the fit uses all 50 tags at once.
- **Self-calibration:** without being told the lens, COLMAP found a focal length of 456.3 px. The true one is 457.0.
- **What remains is mostly GPS.** The error map is almost all one colour: the whole map sits about 0.36 m low, which is the average of the tags' height errors. RTK tags made the whole map ten times better. That's why survey drones carry RTK, or use ground control points.
- **Cutting overlap saves photos but leaves holes:** half the area had no points at all.
- **Memory:** COLMAP used at most 470 MB here, and Depth Anything about 320 MB (unloaded after 2 minutes unused).

### Your own photos
`python -m backend.vision.photogrammetry --photos DIR` runs steps 2–4 on a folder of your photos and writes `dronelab_points.ply` (open it in MeshLab or CloudCompare). For good photos:
- walk around something, taking a photo every few steps;
- overlap a lot;
- avoid shiny, plain or moving things.

We don't read the photos' GPS, so the cloud has COLMAP's own scale and axes.

## Honest limits
- **The pictures are simulated.** The textures are simple and there's no motion blur or lens distortion. Real photos are harder for SfM (moving shadows, wind in grass) but often easier for Depth Anything, which was trained on real photos.
- Depth runs on single frames. A real system would fuse frames over time, and use stereo or a ToF sensor close up.
- The photogrammetry here maps the made-up hills only. A real field would first need its photos' GPS tags read (EXIF); that isn't done.
- Not in this lesson: dense reconstruction (a full mesh, which needs a GPU for COLMAP's PatchMatch) and Gaussian splatting.

## Self-check
1. Why can't one picture tell how far away something is, and what does the drone use to get metres?
2. The camera says "I can't scale this picture". What's probably in front of the drone, and what should it do?
3. Every GPS tag is 2 m off, yet COLMAP's photo positions are 0.4 m off. How?
4. Why does low overlap leave holes in the map?

## Answers
1. A small thing close up and a big thing far away make the same picture. The drone knows its height and tilt, so it knows how far the flat ground in the picture is, and that sets the scale.
2. Something big and close, filling the view so no ground shows. Brake: "can't tell" only happens close up.
3. The photo positions found by SfM have the right *shape*. Fitting that shape to 50 noisy tags at once averages their errors (roughly 2 m / √50, plus the fit's own error).
4. A point can only be triangulated if at least two (here three) photos see it. With 30 % side overlap, a strip between lines is in only one photo.
