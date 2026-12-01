# 38 · Flight videos: telemetry, HUDs and sensor films

**Big idea:** real drone footage is more than a video. A DJI drone saves a **.SRT file** next to every video: a subtitle track with the drone's height, speed, position and settings for every moment. Inspection and survey work depends on it: *where was the drone when it filmed that crack?* DroneLab now records your flights the same way, using **ffmpeg** (the open-source video tool almost everyone uses, often without knowing).

## ⏺ Recording a flight
1. Press **⏺ Rec** in the bottom-left corner of the 3D view (Play or Engineer), fly, and press it again (5 minutes at most).
2. **In the browser:** the 3D view is copied 30 times a second into a smaller picture (at most 1280 pixels wide), which the browser records as a WebM video.
   - **📡** (ticked by default) also paints the sensor views you have open into the corner: the flow camera, the down camera, the minimap.
   - 10 times a second it notes the **telemetry**: height, speed, heading, battery, the scene, and a status line (deliveries, the autopilot, camera navigation…). Exciting messages become **events** ("✅ Delivered!", "💥 collided", "🔁 I know this place!").
3. **On the server, ffmpeg makes:**
   - `clean.mp4`: the video at a steady 30 frames per second, H.264, which plays anywhere;
   - `telemetry.srt`: one subtitle per telemetry sample, in the style of a DJI drone's file. Open the clean video in VLC and load the .SRT to see the numbers under the picture;
   - `hud.mp4`: the HUD burned into the picture, with a telemetry bar at the bottom, the scene and status at the top left, a REC clock, and the events in big letters for 3.5 s. It's written as an **.ASS subtitle file** (positions, fonts, colours, fades) and drawn by ffmpeg's subtitle renderer (libass);
   - **on request:** a GIF of the first 12 s, or a timelapse 2–16× faster.
4. **🎬 Videos** (a tab in Engineer, a button in Play) plays, downloads and deletes them. They're kept in `data/recordings/` (the newest 30, not in git).

## Why an SRT and a HUD, not just the HUD?
- **The HUD is baked in:** good for sharing, but the numbers can't be switched off or read back.
- **The SRT keeps the data separate:** a player can show it or hide it, and a program can read it. For example, find the moment the drone was over a field, or plot height against time. Survey software reads DJI SRTs to place photos and video frames on a map.

## 🎞 Sensor films in the Lab
Some experiments now come with a film, a ▶ player for many pictures in a row:
- **Lab 9:** the landing camera from the start of the descent (watch the marker grow and the box find it);
- **Lab 13:** the map being built (unknown → free → walls, and the path flown);
- **Lab 14:** the camera and the AI's depth, side by side, all the way to the obstacle;
- **Lab 16:** the 64 × 64 flow camera for the whole flight (try it over carpet and over water).

**🎞 Save as video** works on any set of pictures in the Lab: the browser draws each one exactly as shown (colours and caption), and ffmpeg joins them into an MP4 in 🎬 Videos.

## Bits of ffmpeg worth knowing
- `-vf fps=30`: a steady frame rate. Browser recordings have uneven timestamps, and many players dislike that.
- `-c:v libx264 -crf 23 -pix_fmt yuv420p -movflags +faststart`: the "plays everywhere" MP4 recipe (crf = quality, lower is better).
- `-vf ass=hud.ass`: draw a subtitle file into the picture.
- `setpts=PTS/8`: play 8× faster (a timelapse).
- `palettegen` / `paletteuse`: GIFs have only 256 colours, so ffmpeg first picks the best palette for the clip.

## Self-check
1. What's in a DJI .SRT file, and why keep it separate from the video?
2. Why does the recorder copy the 3D view into a smaller canvas instead of recording it directly?

## Answers
1. The drone's telemetry (position, height, speed, settings) for every moment of the video, as subtitles. Kept separate, it can be shown or hidden, and read by programs (maps, analysis), not just watched.
2. A big screen's 3D canvas can be nearly 3000 pixels wide, which means huge files and a heavy encode. And recording the 3D canvas directly gave empty videos when the scene was heavy; the copy is reliable.
