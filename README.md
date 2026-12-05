# Object tracking in ROS2

We built a moving-average filter in C++ to estimate the position and heading of stationary load carriers from noisy laser detections. As the robot moves, its scans place the same carrier at slightly different positions. Heading is trickier. Both ends of a carrier look the same, so one scan can report +90° and the next −90° for an object that never turned. Averaging those two angles gives 0°, perpendicular to the carrier, which is obviously wrong.

The filter aligns each heading with the station’s previous estimate before averaging. In this example, adding 180° to −90° gives +90°, so both readings agree.

[![Watch the recorded replay of measured and estimated station poses](docs/media/station-tracking.gif)](docs/media/station-tracking.mp4)

## Prerequisites

- A running Docker engine and the standalone `docker-compose` command.
- A local copy of a ROS 2 bag in `data/stations/`, with `metadata.yaml` and its storage file.

## Run the replay

From the project folder, run

```sh
./replay.sh
```

The script builds the Docker image, starts ROS 2 Jazzy on Ubuntu 24.04, and plays the recording. If the viewer doesn't open automatically, open `artifacts/station-replay.html` in your browser.

## How the tracker works

To put a reading on the map, the tracker uses the last known position and heading of the robot at the time of the scan. If the robot faces east and sees a carrier two metres ahead, the carrier goes on the map two metres east of the robot.

If the robot is at position $r$ with heading $\psi$, we rotate the measured offset $p_{\mathrm{scan}}$ by $\psi$ and add it to $r$. We also add the robot's heading to the angle measured by the scan.

$$
p_{\mathrm{map}} = r + R(\psi)\,p_{\mathrm{scan}}, \qquad
\theta_{\mathrm{map}} = \psi + \theta_{\mathrm{scan}}.
$$

The tracker gives a carrier a station ID after two scans within one second place it near the same spot. If a reading could belong to two nearby stations, or two readings could belong to one station, it skips that match. When the robot comes back, it can pick up the same ID again.

A half-turn is $\pi$ radians. Because the carrier is symmetric, adding a multiple of that angle keeps the reading on the same line.

$$
\theta_{\mathrm{aligned}} = \theta_{\mathrm{map}} + k\pi.
$$

We choose the integer $k$ that brings the reading closest to the previous estimate. In the example above, $k=1$ turns −90° into +90°.

The filter keeps the last $N$ matched readings for each station, up to ten. It averages their map positions and their aligned headings separately.

$$
\hat p = \frac{1}{N}\sum_{i=1}^{N} p_{\mathrm{map},i}, \qquad
\hat\theta = \frac{1}{N}\sum_{i=1}^{N} \theta_{\mathrm{aligned},i}.
$$

A missed scan leaves the average unchanged. The purple oval shows how spread out those positions are.

We chose a moving average because the stations stay still. A Kalman filter would make sense if the stations moved and we knew how to model their motion.
