# Recordings needed

Stanley and LQR on the same road at 8 m/s, for a side-by-side video that matches the results in the README.

**For every clip**
- 10 to 30 seconds, MP4, 1080p if possible, 30 fps. No sound or editing needed.
- Keep the clips out of this repository. They go on the [portfolio](https://devam-032.github.io/Portfolio/).

- [ ] `carla-stanley-8mps.mp4`
- [ ] `carla-lqr-8mps.mp4`
- [ ] The two new `run_..._ego_path.csv` files, from `~/stanley_logs` and `~/roar_lqr_logs` (only if you drive again)

If `stanley.log` and `lqr.log` are still in `tools/sim/recordings/`, start CARLA and skip to step 2.

## 1. Drive and record

From the root of this repository, after building it:

```bash
source tools/sim/env.sh
mkdir -p tools/sim/recordings tools/sim/videos
bash tools/sim/start_stack.sh
ros2 param set /road_reference junction_choice right

python3 tools/sim/rec.py start $PWD/tools/sim/recordings/stanley.log
bash tools/sim/road_run.sh stanley 45 8
python3 tools/sim/rec.py stop

python3 tools/sim/rec.py start $PWD/tools/sim/recordings/lqr.log
bash tools/sim/road_run.sh lqr 45 8
python3 tools/sim/rec.py stop

bash tools/sim/stop_ros.sh       # CARLA stays open
```

## 2. Turn the logs into video

Do this for `stanley`, then again for `lqr`:

```bash
mkdir -p tools/sim/videos
python3 tools/sim/rec.py info $PWD/tools/sim/recordings/stanley.log | grep -i vehicle    # shows the car's id
python3 tools/sim/replay_cam.py $PWD/tools/sim/recordings/stanley.log <car id> tools/sim/frames/stanley
ffmpeg -framerate 30 -i tools/sim/frames/stanley/%05d.jpg -c:v libx264 -pix_fmt yuv420p tools/sim/videos/carla-stanley-8mps.mp4
```

Keep the whole videos. They get cut to the same bend afterwards.
