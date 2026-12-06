"""Numbers shared by the live Fly-view sim's parts."""

MIN_SPEED_M_S, MAX_SPEED_M_S = 0.3, 3.0
FARM_ID = "farm"  # the 🌾 farm: fields, buildings, no-fly zones, landing pads (site.py)
GOTO_MAX_M = 40.0  # 📍 click-to-go outside an exploration world: the lidar map is built around the drone and the spot
EXPLORE_MAP_EVERY_S = 0.5  # 🗺 the explorer's map goes to the UI twice a second (sim time)
CAMERA_SEND_EVERY_S = 0.2  # down-camera pictures go to the UI 5 times a second (sim time)
FLOW_BLIND_BELOW_M = 1.0  # 👁 below this the flow camera can't track yet: no GPS-loss failsafe while taking off with it on
TERRAIN_CRASH_M_S = 2.5  # 🏔 touching the ground faster than this away from home = a crash (a landing is ~0.5)
RETRY_AFTER_S = 2.0  # 🎮 Play: after a crash, back on the ground at a safe spot this soon (sim time)
SAFE_SPOT_EVERY_S = 0.5  # where it has flown safely, remembered this often (the last 20 s)
FX_KEEP = 24  # ✨ effect events kept for the UI (it draws each new one once, by its number)
STARS_CHECK_S = 2.0  # 🗺 how often (wall clock) to look for new ⭐ on the world map
PRECLAND_MAX_DIST_M = 12.0  # 🎯 precision landing needs a pad within this distance
TRAIL_LOCKED = ("🗺 On the trail you fly it yourself: that's how you learn! Stuck? Press 🆘 Help (it costs this "
                "chapter's third star).")
