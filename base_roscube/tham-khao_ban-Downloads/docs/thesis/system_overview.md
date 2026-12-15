# X. System Overview

## X.1 Purpose and Scope

iVASTBot is an autonomous indoor **receptionist robot** built for the Institute of Physics on the third floor of building A25, Vietnam Academy of Science and Technology (VAST). It does two things in combination: it moves itself safely around a known office floor, and it holds a natural, spoken Vietnamese conversation with the visitors it meets. The robot can stand at a reception point, greet a guest, answer questions about the institute and its rooms, and — when asked — physically lead the guest to a requested room before returning to its post. It is therefore neither "a mobile base that happens to talk" nor "a chatbot on wheels," but a fusion of the two in which spoken language is the interface that commands autonomous motion.

The whole system is built on **ROS 2 Humble** and decomposed into many small, independent *nodes* that communicate only through typed messages over topics, services, and actions. Two design choices shape everything that follows. First, the navigation half reuses the standard, field-proven ROS 2 stack — SLAM Toolbox, Nav2, AMCL — close to its defaults; the project's real contribution is *integration* rather than new navigation algorithms. Second, heavy work (model inference, audio playback, low-level I/O) is kept off the ROS callback threads, so the robot stays responsive even while a language model is generating a long answer or the navigation stack is replanning.

## X.2 The Two Subsystems and the Bridge

The system has two halves. The **navigation subsystem** owns the robot's body and its place in the world: it builds a map of the floor, localizes within it, and drives to goals while avoiding obstacles. The **conversation subsystem** owns spoken interaction: it turns a visitor's speech into understanding and understanding back into speech, as a streaming pipeline that can begin replying before it has finished thinking.

The two halves are kept **separable but behaviorally integrated**, joined through a single deliberately narrow seam. The language model is given exactly one navigation *tool*, `navigate_to_room`, whose list of valid destinations is generated automatically from the navigation stack's own waypoint map — so the language layer can never name a place the robot cannot reach, and adding a room to the map teaches the chatbot about it with no code change. When the model decides a guest has genuinely asked to be *guided* somewhere, it calls this one tool; a small bridge node confirms aloud and dispatches the corresponding goal into Nav2. Through this one connection — and only this one — a spoken Vietnamese sentence becomes an autonomous trip across the building. The detailed flow through both halves is the subject of the next section.

## X.3 End-to-End Data Flow and Modes of Operation

Figure X.1 traces how information moves through the complete robot. The world enters through two sensory inputs — the lidar on the navigation side (top) and the microphone on the conversation side (bottom) — and the two subsystems process their streams in parallel. They meet only at the `guide_node` bridge in the middle, where a language-model tool call becomes a navigation goal. The robot's two physical outputs are likewise split between the halves: motion at the wheels, and speech at the loudspeaker.

```
                          ┌───────────────────────── NAVIGATION SUBSYSTEM ─────────────────────────┐
                          │                                                                        │
     Lidar ──/scan_raw──►  scan_filter ──/scan──►  ┌── SLAM Toolbox  (mapping, run once) ──► map    │
                          │  (self-scan removal)   └── Nav2 / AMCL   (localization) ◄──── map       │
                          │                                   │                                     │
   Teleop ────────────────────────────────┐                  │ navigation goal                     │
                          │                ▼                  ▼                                     │
                          │            /cmd_vel ──►  diff_drive_controller (ros2_control)            │
                          │                                   │ wheel speeds                        │
                          │                                   ▼                                     │
                          │            motor_hw  ──────────►  wheel motors ──encoders──► odometry    │
                          │                                   └──────────────► (closes localization)│
                          └────────────────────────────────────────▲───────────────────────────────┘
                                                                    │ NavigateToPose goal
                                                          ┌─────────┴─────────┐
                                                          │     guide_node     │  ◄── navigate_to_room
                                                          │ (navigation bridge)│      (LLM tool call)
                                                          └─────────▲─────────┘
                          ┌──────────────────────────────────────── │ ──── CONVERSATION SUBSYSTEM ──┐
                          │                                          │                               │
   Visitor ──speech──►  mic + VAD ──utterance──►  STT ──text──►  LLM ──tokens──►  TTS ──audio──► speaker
                          │                       (Vietnamese ASR) (LLM, streaming) (Vietnamese TTS) │
                          │                                          ▲                               │
                          │                            session_node  │ filtered utterances           │
                          │                        (dialogue FSM, reflex shortcuts,                  │
                          │                         echo guard, status + kiosk UI)                    │
                          └────────────────────────────────────────────────────────────────────────┘
```
*Figure X.1 — End-to-end system overview. The navigation subsystem (top) and the conversation subsystem (bottom) run in parallel and meet at `guide_node`, where a language-model tool call becomes a Nav2 navigation goal. Solid arrows are ROS 2 topics, services, and actions; the lidar and microphone are the system's two sensory inputs, and the wheels and loudspeaker its two outputs.*

**The navigation path (top of the figure).** The lidar publishes raw scans on `/scan_raw`. These first reach `scan_filter`, which removes the returns that strike the robot's own chassis — without this step the body would appear as a permanent ring of false obstacles — and republishes the cleaned scan on `/scan`. From there the scan feeds one of two consumers depending on the operating phase. During an initial teleoperated run it feeds **SLAM Toolbox**, which incrementally builds a 2D occupancy `map` of the floor; in all later operation that saved map is loaded and the same `/scan` feeds **Nav2 / AMCL**, which matches live scans against the map to localize the robot. Motion is commanded as a single velocity that can come from two sources — the operator's `Teleop` input on `/cmd_vel`, or a `goal` produced by Nav2 — and `diff_drive_ctrl` (a `ros2_control` controller) converts that velocity into left/right wheel `speeds`. The `motor_hw` interface drives the `wheel motors` and reads their `encoders` back to compute `odometry`, which loops back into AMCL (the upper return arrow) so the robot always knows how it has moved. The net effect: given a map, this half turns an abstract goal — a coordinate or a named room — into safe physical motion, replanning if the path is blocked.

**The conversation path (bottom of the figure).** A `Visitor`'s `speech` reaches `mic + VAD`, a microphone front-end with voice-activity detection that segments continuous audio into discrete `utterance`s. Each utterance flows through three inference stages left to right: `STT` (a local Vietnamese ASR model) transcribes it to `text`; the `LLM` interprets that text — with a short conversation memory, a fixed receptionist persona, and live knowledge of where the robot is — and streams back a reply as `tokens`; and `TTS` (local Vietnamese synthesis) turns those tokens into `audio`, beginning to speak the first sentence while the LLM is still producing the rest, which hides most of the latency. Below the pipeline, `session_node` is the orchestrator: it owns the dialogue state machine, decides which utterances are forwarded (the `filtered` arrow into the LLM), implements fast reflexes that must never wait on the network — answering a greeting, ending on a farewell, honoring a spoken "stop" — and drives the status indicator and kiosk UI so that thinking time reads as visible attention.

**The bridge (middle of the figure).** The two halves touch only at `guide_node`. When the LLM determines a guest wants to be guided, it emits the `navigate_to_room` tool call, which travels up to `guide_node`; the bridge confirms aloud and dispatches a `NavigateToPose` goal into the navigation stack. This single arrow is where a spoken sentence becomes an autonomous trip — the central integrative result of the project.

**Hardware as abstract I/O.** The robot is a differential-drive platform whose software treats the physical hardware purely as the I/O channels shown at the edges of the figure: a lidar and a microphone as inputs, wheels and a loudspeaker as outputs, plus an optional status indicator and a teleoperation input. Onboard compute hosts the full ROS 2 graph and all local models, so the robot is self-contained except for one external dependency: the LLM is the system's only cloud service, while speech recognition and synthesis both run locally to keep the latency-sensitive parts of the conversation independent of network conditions.

## X.4 The ROS 2 Transform Tree

All spatial reasoning in iVASTBot is mediated by the ROS 2 **TF2 transform library**, which maintains a directed graph of named coordinate frames and answers, on demand, the question "where is frame A relative to frame B at time T?" Every sensor reading, every planned path, and every obstacle in a costmap is expressed in one of these frames; the navigation stack, the localization filter, the scan pre-processor, and the conversation layer's pose lookup all work by querying this tree rather than by exchanging raw coordinates directly. This single shared mechanism is what allows the navigation and conversation subsystems — implemented as independent ROS 2 nodes — to reason about space coherently without any direct coupling to one another.

Three frames form the backbone of the system's spatial reasoning:

| Frame | Meaning | Who publishes the transform leading to it |
|---|---|---|
| `map` | Fixed world frame; origin at the map reference point; never drifts | Root — no publisher needed |
| `odom` | Odometry frame; continuous but drifts with encoder error over distance | `diff_drive_controller` publishes `odom → base_link` |
| `base_link` | Robot body frame; origin at the centre of the drive axle | Leaf of the chain |

These three frames are connected by exactly two dynamic transforms, each published by a different component:

- **`odom → base_link`** is always published by the `diff_drive_controller` at 100 Hz by integrating wheel encoder data — the wheel odometry stage described in Section X, *Localization*, §X.2. It is continuous and low-latency but accumulates drift over distance.
- **`map → odom`** corrects that drift using an external sensor reference. Crucially, *which component publishes this transform changes with the operating mode*: during the mapping phase **SLAM Toolbox** publishes it, tracking the robot's trajectory against the growing scan-match graph; during autonomous navigation **AMCL** takes over, correcting drift against the saved occupancy map. Only one publisher of `map → odom` is ever active at a time, and switching operating modes simply means launching a different set of nodes.

Any component that needs the robot's best global pose queries TF2 for `map → base_link`. TF2 computes this automatically by composing the two transforms above — the caller never needs to know whether SLAM Toolbox or AMCL is currently responsible for `map → odom`. This is what makes the localization handoff between mapping and navigation modes transparent to the rest of the system.

Beyond these three navigation frames, the *static* part of the TF tree — `base_link → laser_frame`, wheel joint frames, and other fixed sensor offsets — is generated from the robot's **URDF** (Unified Robot Description Format) model and broadcast once at start-up by `robot_state_publisher`. These static transforms encode the robot's physical geometry (where the lidar is mounted relative to the drive axle, etc.) and are described in the hardware section of this report. What matters here is that they are always present in the tree, so any node that needs to transform a laser scan point into the robot body frame — including the scan pre-processor and the localization filter — can do so with a single TF2 lookup without any hardcoded geometry.

Finally, the system is brought up in one of three **operating configurations**, layered so that each builds on the one beneath it. In the *mapping* configuration the robot base and lidar are started and the operator teleoperates the robot once around the floor while SLAM Toolbox builds and saves the occupancy map; this is a one-time setup step performed whenever the environment changes. In the *autonomous navigation* configuration that saved map is loaded, AMCL localizes the robot within it, and Nav2 drives the robot to goals — set either manually in the visualization tool or programmatically by the conversation layer. In the full *conversational service* configuration the conversation pipeline is activated on top of running navigation, giving the complete receptionist behavior in which the robot greets visitors, answers questions, and guides guests to rooms. This layering is a direct reflection of the architecture itself: the finished receptionist robot is simply the composition of the navigation and conversation subsystems described above, running in parallel and joined at the single `navigate_to_room` seam.
