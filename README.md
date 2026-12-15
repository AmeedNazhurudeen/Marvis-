<p align="center"><img src="images/diagrams/banner.svg" alt="MARVIS: coral reef survey without GPS" width="100%"></p>

<p align="center">
<b>Give it an area. It lowers itself over the reef, photographs it in lanes, maps healthy and bleached coral,<br>
and on the next visit it recognises the same reef. No GPS under water. No markers left on the coral.</b>
</p>

<p align="center">
<img alt="status: simulation" src="https://img.shields.io/badge/status-simulation%20only-ffb454">
<img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314E">
<img alt="ArduSub SITL" src="https://img.shields.io/badge/ArduSub-SITL%204.7-1f6feb">
<img alt="Gazebo 11" src="https://img.shields.io/badge/Gazebo-11-f58113">
<img alt="OpenCV 4.5" src="https://img.shields.io/badge/OpenCV-4.5-5C3EE8">
<img alt="Python 3.10" src="https://img.shields.io/badge/Python-3.10-3776AB">
</p>

<p align="center">
<a href="#-watch-it-work">Videos</a> ·
<a href="#-coming-back-to-the-same-reef">Coming back</a> ·
<a href="#-the-control-screen">Screen</a> ·
<a href="#-how-it-works">How it works</a> ·
<a href="#-inside-the-code">Code</a> ·
<a href="#-the-data">Data</a> ·
<a href="#-run-it-yourself">Run it</a> ·
<a href="#-not-done-yet-and-what-could-go-wrong">Limits</a>
</p>

> [!IMPORTANT]
> **Everything on this page was recorded in a simulator.** MARVIS has not yet run on a real vehicle, camera or DVL.

---

## 🎬 Watch it work

<p align="center"><img src="media/survey.webp" alt="The vehicle surveying a coral reef, seen from behind, from above, through its bottom camera and as the coverage map" width="100%"></p>
<p align="center"><i>Follow camera · overhead view · bottom camera · coverage map · live position error</i></p>

| Full video (click to download, then play) | What is in it |
|---|---|
| ⬇ [**Simulation video** (MP4, 11 MB)](media/marvis_simulation.mp4?raw=true) | two complete visits from start to surface, with the position error on screen (6× speed) |
| ⬇ [**Control screen video** (MP4, 11 MB)](media/marvis_screen.mp4?raw=true) | the same two visits exactly as the operator sees them (6× speed) |

### One mission in six pictures

<p align="center"><img src="images/storyboard.jpg" alt="Six steps: launch, lower, photograph, correct, return, come up" width="100%"></p>

---

## 📍 The problem

A reef survey needs to know **where every photo was taken**, or it cannot say what changed between two visits.

| Under water… | So MARVIS… |
|---|---|
| GPS does not reach | uses the **boat's GPS once**, for the launch point, which becomes **(0, 0, 0)** |
| DVL + IMU position slowly **drifts** | **recognises ground** it has photographed before and corrects itself |
| you cannot stick markers or tags on a living reef | uses the **reef itself** as the landmark |
| new sensors cost money | uses only **cameras, DVL, IMU, depth, Ping360 and lamps**. No lidar |

The aim is not survey-grade accuracy. It is to make a GPS-denied reef survey **work with the equipment already on the vehicle**.

---

## 🧭 Coming back to the same reef

<p align="center"><img src="images/diagrams/drift_correction.svg" alt="Remember, drift, recognise: how pictures correct the position" width="100%"></p>

On the second visit below, the boat's GPS is **deliberately wrong by 1.8 m** and the vehicle goes in at a different spot.
As soon as the bottom cameras see coral from the first visit, the position snaps into place:

<p align="center"><img src="media/recognised.webp" alt="On the second visit the position error drops as soon as the reef is recognised" width="100%"></p>

### Position error over time

<p align="center"><img src="images/position_error.png" alt="Position error over time for both visits, with and without picture matching" width="100%"></p>

### Seen from above

<p align="center"><img src="images/tracks.png" alt="True path, uncorrected estimate and corrected estimate for both visits" width="100%"></p>

### The numbers (6 × 6 m, 0.8 m above the bottom)

| | Visit 1 | Visit 2 |
|---|---|---|
| Launch | at (0, 0) | 1.44 m away, boat GPS 1.8 m wrong |
| Error at the start | 0.01 m | 1.79 m |
| **With picture matching**, during lanes and return: average | **0.10 m** | **0.18 m** |
| With picture matching: worst sample | 0.26 m | 0.34 m |
| With picture matching: at the end | 0.03 m | 0.06 m |
| Without picture matching: average | 0.23 m | 1.94 m |
| Without picture matching: worst sample | 0.52 m | 2.06 m |
| Area photographed | 93 % | 98 % |
| Picture fixes | 153 | 253 |
| Mission time | 5.5 min | 5.6 min |

*Position error* = distance between where MARVIS believes it is and the simulator's true position. Raw 1 Hz logs:
[`visit1_log.csv`](data/results/visit1_log.csv), [`visit2_log.csv`](data/results/visit2_log.csv).

**What "Been here before?" does**

```mermaid
sequenceDiagram
  participant B as Boat
  participant M as MARVIS
  participant S as Site memory (reef-1)
  B->>M: GPS of the launch point (visit 1)
  M->>S: pictures + positions + coral per square
  Note over B,S: days or months later
  B->>M: GPS of where it goes in now (a few metres out is normal)
  S->>M: the stored pictures
  M->>M: match bottom camera against stored pictures
  M-->>M: position corrected, "yes, seen on visit 1"
  M->>S: new pictures, coral per square for visit 2
```

---

## 🖥 The control screen

One web page served by the vehicle software. Nothing to install on the operator's computer.

<p align="center"><img src="media/screen.webp" alt="The control screen during a survey" width="100%"></p>

### 1 · Planner
Set the launch point and the area. Time, distance, photo count, storage and number of dives appear **before** starting,
with the same area at other heights for comparison.

![Planner page](images/screens/planner.png)

### 2 · Survey
Mission steps across the top, the coverage map filling in, both bottom cameras and the distance measured by the stereo pair.

![Survey page](images/screens/survey.png)

### 3 · Coral health map
Green is healthy, white is bleached, brown is sand. Squares the model is unsure about can be corrected by hand. One button
writes the report.

![Coral page](images/screens/coral.png)

### 4 · Coming back
Squares from the earlier visit are drawn faded and the screen answers **Been here before? yes**.

![Second visit](images/screens/revisit.png)

| Plan and coverage after visit 2 | Coral map after visit 2 |
|---|---|
| ![Planner after](images/screens/planner_after.png) | ![Coral after](images/screens/coral_revisit.png) |

### 5 · The other pages

| Dashboard | Pilot (drive by hand) |
|---|---|
| ![Dashboard](images/screens/dashboard.png) | ![Pilot](images/screens/pilot.png) |
| **Navigate (3D view)** | **Sonar (Ping360)** |
| ![Navigate](images/screens/navigate.png) | ![Sonar](images/screens/sonar.png) |
| the reef painted in 3D from the pictures | taken at the surface after the mission, so little is in range |
| **Photo map (stitched pictures)** | **Sensors** |
| ![Photo map](images/screens/photomap.png) | ![Sensors](images/screens/sensors.png) |
| **Data (reports and recordings)** | |
| ![Data](images/screens/data.png) | |

> **Safety.** **STOP** (or the space bar) pauses the mission at once. Any manual command takes over from the mission. If the
> page is closed, the vehicle holds position and the mission pauses.

---

## ⚙ How it works

<p align="center"><img src="images/diagrams/mission.svg" alt="Lawnmower survey with height held above the reef" width="100%"></p>

```mermaid
flowchart LR
  subgraph S[Sensors]
    CAM[2 bottom cameras<br/>+ front camera]
    DVL[DVL]
    IMU[IMU + depth]
    PING[Ping360 sonar]
  end
  subgraph A[Autopilot]
    AP[ArduSub<br/>position, depth and heading]
  end
  subgraph M[MARVIS]
    MIS[mission_node<br/>steps of the survey]
    SUR[survey_node<br/>pictures, map, coral]
    VIS[vismap<br/>recognise ground]
  end
  GUI[Web screen]
  GPS((Boat GPS<br/>once)) --> SUR
  DVL --> AP
  IMU --> AP
  CAM --> SUR
  SUR <--> VIS
  SUR -- position correction --> MIS
  MIS -- go to / hold height --> G[guidance_node] --> AP --> T[8 thrusters]
  PING --> G
  DVL --> G
  SUR --> GUI
  GUI -- plan, start, stop --> MIS
```

### The mission

```mermaid
stateDiagram-v2
  direction LR
  [*] --> Planned
  Planned --> GoToStart: Start
  GoToStart --> LowerSlowly
  LowerSlowly --> LookForCoral
  LookForCoral --> PhotographLanes
  PhotographLanes --> Return: lanes done or battery limit
  Return --> ComeUp
  ComeUp --> Done
  PhotographLanes --> Paused: STOP
  Paused --> PhotographLanes: Resume
```

1. **Launch point.** A site name and the boat's GPS. That spot is `(0, 0, 0)`.
2. **Plan.** Width, length, height above the bottom and overlap give the lanes.
3. **Lower slowly**, using the DVL's distance to the bottom.
4. **Photograph in lanes.** The DVL keeps the same height over bumps, so every picture has about the same scale.
5. **Recognise and correct.** Each bottom picture is compared with stored ones.
6. **Judge.** The picture is cut into 0.25 m squares: sand, healthy or bleached. The best view of a square wins.
7. **Return** to the launch point at survey height, so the first pictures are seen again, then come up.
8. **Remember.** The site keeps its pictures and coverage for next time.

### What a bigger area costs

From the planner itself, at the default 50 % side overlap and 70 % forward overlap, 0.3 m/s:

| Area | Height | Lanes | Distance | Time | Photo pairs | Storage | Dives (60 min) |
|---|---|---|---|---|---|---|---|
| 6 × 6 m | 0.8 m | 8 | 53 m | 5 min | 175 | 0.7 GB | 1 |
| 20 × 20 m | 0.8 m | 29 | 0.6 km | 41 min | 1,982 | 7.7 GB | 1 |
| 50 × 50 m | 0.8 m | 74 | 3.7 km | 3.8 h | 12,410 | 48 GB | 5 |
| 100 × 100 m | 0.8 m | 148 | 14.9 km | 14.4 h | 49,321 | 193 GB | 17 |
| 100 × 100 m | 1.5 m | 79 | 8.0 km | 7.8 h | 14,121 | 55 GB | 10 |
| 100 × 100 m | 2.5 m | 47 | 4.8 km | 4.6 h | 5,081 | 20 GB | 6 |

Only the 6 × 6 m plot has actually been driven.

---

## 🪸 Judging the coral

| Question | Method | State |
|---|---|---|
| Is this square coral or sand? | texture rule (a **stand-in**) | ⚠ works only on the simulator's smooth sand; a real reef needs a trained model |
| Is this coral healthy or bleached? | **YOLOv8n-cls** trained on NOAA photos, run with OpenCV | ✅ tested on 1,565 photos it never saw |

| NOAA test photos | model says healthy | model says bleached |
|---|---|---|
| **really healthy** (974) | **887** | 87 |
| **really bleached** (591) | 98 | **493** |

**88.2 %** right overall · finds **83.4 %** of bleached coral · **85 %** of its "bleached" calls are correct
([full numbers](models/healthy_bleached_test.json)). Unsure squares are shown to a person, whose answer is final.

The simulated reef is skinned with photos from the **test** set, so the model is not marked on pictures it learned from.

**Inside the simulator map**, checked against what is really on the seabed (from the Coral page):

| | After visit 1 | After visit 2 |
|---|---|---|
| Coral or sand (stand-in rule) | 80.8 % of 495 squares | 78.9 % of 653 squares |
| Healthy or bleached (model) | 75.5 % of 139 coral squares | 75.4 % of 167 coral squares |

This is lower than on the plain NOAA photos. Here the photos are wrapped onto 3D shapes and cut into 0.25 m squares; how much
each of those matters has not been measured.

---

## 🤖 The simulated vehicle and reef

| Part | In the simulator |
|---|---|
| Vehicle | **BlueROV2 Heavy**, 8 thrusters |
| Bottom cameras | two, 12 cm apart (stereo), 640 × 480, 80° |
| Front camera | one |
| DVL | 4-beam, with a small deliberate error (1 % scale, 0.5° misaligned) |
| Other | IMU, depth sensor, Ping360 scanning sonar, 4 lamps |
| Autopilot | ArduSub software-in-the-loop |
| Reef | 10 × 10 m, 6 × 6 m survey plot, about 200 raised coral heads in colonies, 3 boulders |

---

## 🧩 Inside the code

| File | Lines | What it does |
|---|---|---|
| [`marvis/vismap.py`](ros2_ws/src/marvis/marvis/vismap.py) | 101 | recognises ground seen before; GPS ↔ metres |
| [`marvis/survey.py`](ros2_ws/src/marvis/marvis/survey.py) | 168 | lane planning, time and storage estimates, the 0.25 m square map |
| [`marvis/coral.py`](ros2_ws/src/marvis/marvis/coral.py) | 56 | sand / healthy / bleached |
| [`marvis/nodes/mission_node.py`](ros2_ws/src/marvis/marvis/nodes/mission_node.py) | 342 | the steps of a survey, pause, stop, battery limit |
| [`marvis/nodes/survey_node.py`](ros2_ws/src/marvis/marvis/nodes/survey_node.py) | 501 | pictures, stereo, map, drift correction, site memory, reports |
| [`marvis/nodes/gui.py`](ros2_ws/src/marvis/marvis/nodes/gui.py) | 114 | web server for the screen |
| [`web/marvis.js`](ros2_ws/src/marvis/web/marvis.js) | 131 | planner, survey and coral pages |
| [`sim/make_world.py`](ros2_ws/src/marvis/sim/make_world.py) | 247 | builds the reef |
| [`launch/marvis.launch.py`](ros2_ws/src/marvis/launch/marvis.launch.py) | 67 | starts everything |
| [`test/`](ros2_ws/src/marvis/test) | 114 | 12 tests |
| [`base/`](base) | | drivers, guidance, screen server and vehicle model from [AMROV](https://github.com/AmeedNazhurudeen/AMROV) |

### Recognising the reef (the core idea)

```python
def register(centre, ground, desc, view):
    """how the new picture (features at `ground` by the present estimate) lies on a stored one -> dict or None"""
    pairs = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(desc, view["desc"], k=2)
    good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]        # ratio test
    ...
    src = np.float32([ground[m.queryIdx] for m in good])            # metres on the seabed, not pixels
    dst = np.float32([view["ground"][m.trainIdx] for m in good])
    move, mask = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=INLIER_M)
    ...
    # the same ground from the same vehicle: it cannot look much bigger, smaller or rotated, or else the match is wrong
    if inliers < MIN_INLIERS or inliers < 0.35 * len(good) or not 0.85 < scale < 1.18 or abs(turn) > math.radians(20):
        return None
    shift = move @ np.array([centre[0], centre[1], 1.0]) - np.array(centre)
    return dict(dx=float(shift[0]), dy=float(shift[1]), ...)          # = how far the position has drifted
```

Matching is done in **metres on the seabed** (each feature is projected down using the camera pose and the DVL height), so the
answer is directly the drift.

### Covering an area with lanes

```python
def lane_offsets(width, swath, spacing):
    """centre lines across the area so that the strips cover all of `width`"""
    if width <= swath:
        return [width / 2]
    n = int(math.ceil((width - swath) / spacing - 1e-9)) + 1
    step = (width - swath) / (n - 1)
    return [swath / 2 + i * step for i in range(n)]
```

### Messages between the parts (ROS 2)

| Topic | From → to | Carries |
|---|---|---|
| `/marvis/cmd` | screen → mission | plan, start, pause, resume, stop, return |
| `/marvis/survey_cmd` | screen → survey | set launch point, correct a square, record, report |
| `/marvis/mission` | mission → all | step, waypoint, time left, plan |
| `/marvis/survey` | survey → screen | coverage, coral cover, site, fixes |
| `/marvis/cells` | survey → screen | changed map squares |
| `/marvis/fix` | survey → mission | position correction |
| `/marvis/depth/compressed` | survey → screen | stereo distance picture |

---

## 📦 The data

### Stereo pairs
Every photo is saved as a left and right picture with its position, height and heading. Four pairs from the sample dive:

<p align="center"><img src="images/stereo_pairs.jpg" alt="Four stereo pairs from a simulated dive" width="100%"></p>

[`data/sample_dive/frames.csv`](data/sample_dive/frames.csv):

```csv
frame,time,site,visit,x_m,y_m,lat,lon,depth_m,height_m,heading_deg,right_image,stereo_height_m
1,1797306305.3,demo-reef,1,0.187,0.736,8.5000066,79.5000017,2.63,0.862,90.6,1,0.859
16,1797306332.6,demo-reef,1,5.375,0.736,8.5000066,79.5000488,2.657,0.81,90.8,1,0.874
31,1797306355.13,demo-reef,1,2.534,1.13,8.5000102,79.500023,2.663,0.787,279.4,1,0.902
46,1797306376.15,demo-reef,1,1.287,1.785,8.500016,79.5000117,2.694,0.831,79.4,1,0.6
```

### Health map and report

| Health map written by the report button | First lines of [`coral_report.csv`](data/results/coral_report.csv) |
|---|---|
| <img src="images/healthmap.png" width="380"> | <code>MARVIS coral report,2026-12-15_04-57-54</code><br><code>site,demo-reef,visit,2</code><br><code>cells,882</code><br><code>area_m2,55.12</code><br><code>coral_cover_pct,49.5</code><br><code>bleached_pct,39.4</code><br><code>healthy,265</code><br><code>bleached,172</code><br><code>sand,445</code><br><code>unsure,100</code><br><code>x_m,y_m,lat,lon,label,confidence,first_visit,last_visit,checked_by_person</code><br><code>-0.375,1.125,8.5000101,79.4999966,sand,0.99,1,1,0</code><br><code>-0.375,1.375,8.5000124,79.4999966,sand,0.99,1,1,0</code><br><code>-0.375,1.625,8.5000146,79.4999966,sand,0.99,1,1,0</code> |

### Everything in the repository

| Folder | Contents |
|---|---|
| [`ros2_ws/src/marvis`](ros2_ws/src/marvis) | all MARVIS code, screen, simulator and tests |
| [`base/`](base) | the AMROV base it runs on |
| [`models/`](models) | healthy / bleached model (ONNX) and its test result |
| [`data/sample_dive`](data/sample_dive) | 12 stereo pairs with positions |
| [`data/results`](data/results) | position logs of both visits, coral report, health map |
| [`data/reef_skins`](data/reef_skins) | NOAA test photos used to build the reef |
| [`tools/`](tools) | set up, build, start, stop, download data, train, evaluate |
| [`images/`](images) · [`media/`](media) | pictures and videos on this page |

---

## ▶ Run it yourself

Ubuntu 22.04, ROS 2 Humble, Gazebo 11.

```bash
sudo apt install gazebo libgazebo-dev ros-humble-{gazebo-ros-pkgs,xacro,robot-state-publisher,joint-state-publisher,laser-geometry,tf2-geometry-msgs} \
                 python3-opencv python3-numpy python3-pip libeigen3-dev protobuf-compiler libprotobuf-dev git

git clone https://github.com/AmeedNazhurudeen/Marvis-.git marvis && cd marvis
tools/setup.sh        # downloads ArduSub and the simulator plugins into base/third_party, then builds (the first time takes a while)
tools/start.sh        # with the Gazebo 3D window    (tools/start.sh gui:=false for none)
# open http://127.0.0.1:8082
tools/stop.sh
```

On the screen: **Arm** → **Planner** → **Set launch point here** → **6 × 6 m** → **1 · Plan survey** → **2 · Start**.

**Try coming back** after the first survey has finished:

```bash
tools/stop.sh && tools/start.sh spawn_x:=1.2 spawn_y:=-0.8    # goes in somewhere else
```

Use the same site name. Delete `data/sites/<name>/` to make it forget a site.

```bash
source env.sh && cd ros2_ws && python3 -m pytest src/marvis/test    # tests
python3 tools/get_data.py                                          # the full NOAA photo set (optional)
tools/setup_training.sh                                            # only to retrain the model
```

---

## 🚧 Not done yet, and what could go wrong

- **No real-vehicle run.** A launch file for real hardware is not written.
- **Easy water.** Clear, still light, nothing moving, nothing changed between visits. Murk, sun ripples, fish, swaying soft
  coral and months of growth or bleaching are **untested** and could stop the matching.
- **A later visit searches 6 m** around the boat's GPS, and only within 2 m of the bottom. A small boat's fix plus the
  distance to where the robot goes in can be more than that.
- **Drift is corrected only where ground is seen twice**, so lanes must overlap. This is picture-based correction, not full
  SLAM: earlier positions are not re-adjusted.
- **Coral-or-sand needs a real trained model.**
- **Large areas are planned, not proven.**
- Camera and DVL mounting positions are assumed.

**Next steps towards the water:** calibrate the real cameras in a tank → write the real-vehicle launch file → dry run of DVL
and cameras → pool test with printed reef pictures on the floor → shallow reef with a diver watching.

---

## 🙏 Credits and licences

- **NOAA PIFSC ESD** coral bleaching dataset (public domain): training and reef textures.
- **ArduPilot / ArduSub** (GPL-3.0) and **Plankton / UUV Simulator** (Apache-2.0): downloaded by `tools/setup.sh`.
- Vehicle model: **CLASS-Lab BlueROV2Heavy-Gazebo** (MIT) and **Honu Robotics** meshes (Apache-2.0).
- The model weights were trained with **Ultralytics YOLOv8** (AGPL-3.0).

Details in [NOTICE](NOTICE). BlueROV2 and Ping360 are products of Blue Robotics; this project is not affiliated with them.

© 2026 Ameed Nazhurudeen. No open-source licence has been chosen for the MARVIS code yet: please ask before reusing it.
