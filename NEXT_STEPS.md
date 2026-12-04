# Next steps

What is left to do on the simulation, the races and the dashboards, gathered from our work
so far. Tick items off as they are done, and add new ones at the bottom of their section.
Last updated: 2 December 2026.

## Where we are

- [x] VRX simulator in Docker with our single-engine boat (`make vrx`, `make vrx-race`)
- [x] Foxglove dashboard over `foxglove_bridge` (`make race`, `make foxglove`)
- [x] Public live page with a recorded replay, on Vercel, with a Cloudflare quick tunnel for live data
- [x] Slalom race: the boat drives it by itself on GPS and IMU, and a referee scores time, gates and touches
- [x] Two cameras, front and rear, in the race simulator (`wamv_two_cameras.yaml`)
- [x] Perception nodes from `perception/first-nodes` run during the race (lidar boxes, YOLO, water segmentation)
- [x] **All four races in one command:** `make races` runs slalom, figure of 8, docking and
      sprint one after another; `foxglove/race_day_layout.json` has a tab for each race

## Races

- [ ] Run `make races` in Gazebo and tune the gains in `boat/config/race_day.yaml`: the
      figure of 8 loops, the docking stop and the turn between races were only tested on a
      toy boat model (`boat/test/test_race_logic.py`), not in VRX
- [ ] Slalom variant "around a moving object" (MEBC 2026 description)
- [ ] Fleet variant: 2 to 5 other boats moving on the water, which our boat must avoid
- [ ] Sprint at the real distance (up to 740 m): needs a bigger world than `sydney_regatta`
- [ ] Replace the guessed sizes with the 2027 ones once published: figure of 8 mark
      distance, berth size, buoy sizes and colours
- [ ] Textured MEBC buoys (models on branch `perception/sim-buoys`) instead of plain cylinders
- [ ] Our own Monaco harbour world: quay walls, moored boats, sun glitter

## Autonomy

- [ ] Steer from detections instead of known buoy positions: combine camera and lidar into
      buoy positions, then plan the path from them
- [ ] Race route made of waypoints in a config file, and a `waypoint_follower` node; test it
      in the `wayfinding_task` world
- [ ] Mission state machine from the AI Class rules: race picked before the start and locked
      while racing (REQ_8), stop at the end and wait for two physical actions (REQ_10)
- [ ] Link-loss watchdog (REQ_64): stop after 5 s without the link, carry on if it is back
      within 15 s, shut down after that; with a test scenario
- [ ] Pre-race check node: actuators at 0°, motor at 0 rpm, GPS and perception alive (REQ_18-27)
- [ ] Two steering-angle signals with different scaling, and the switch to manual when they
      disagree by more than 5 % (REQ_14, REQ_22)
- [ ] State topic for the LEDs: ready, racing, done, fault with an error code (REQ_37-43)
- [ ] Remote override and emergency stop topics (REQ_45-47, REQ_61)

## Perception

- [ ] Use the team's trained models: `buoys_best.pt` (buoy detector) and
      `ewasr_resnet18_lars.onnx` (water segmentation)
- [ ] Measure how many buoys are detected, and from how far, against `/obstacles/markers`
- [ ] Merge the perception and Foxglove branches

## Making the simulation realistic

- [ ] GPS noise and a 1 Hz position rate, as on the GNSS module we used in 2026
- [ ] Our boat's mass and forward drag instead of the stock WAM-V values (`boat_params.yaml`)
- [ ] Real sensor models and mount positions once the hardware is chosen
- [ ] Remove the three old front cameras everywhere (`wamv_sensors.yaml`, `public_camera.py`,
      `dashboard_layout.json`, the live page, `ROS_CHEATSHEET.md`, `SIMULATION.md`)
- [ ] Failure tests: lost GPS, dead camera, lost link, propulsion loss mid-race
- [ ] Simulated battery: integrate thrust into energy used and charge left

## Dashboards and telemetry

- [ ] Race panel: speed, heading, distance to the next waypoint and battery left, as a
      custom Foxglove extension panel in the `Race` tab
- [ ] Show the other races on the public live page (it shows the race being run, with the
      slalom's figures today)
- [ ] Telemetry from the boat over LTE through Cloudflare (branch `feature/telemetry`):
      test it on two computers
- [ ] The AI dashboard the rules ask for (REQ_60): boxes, labels, distances, point cloud,
      position

## Simulation tests in CI

- [ ] A headless VRX run in CI that drives one race and checks the result
