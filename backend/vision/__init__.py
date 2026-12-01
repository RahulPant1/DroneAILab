"""Camera vision on real-world models, run locally on the CPU.

- render.py: a NumPy ray-caster: what a camera on the drone sees, plus the TRUE depth of every pixel (the answer key).
- depth.py: Depth Anything V2 small (ONNX, Apache-2.0): one picture -> relative depth; turned into metres using the
  ground in front of the drone.
- photogrammetry.py: COLMAP (pycolmap, BSD): survey photos -> camera poses + a 3D point cloud -> a height map you can fly.
"""
