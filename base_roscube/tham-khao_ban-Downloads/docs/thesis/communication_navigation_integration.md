# X.V Integrating the Communication System with the Navigation Stack

The two largest subsystems of iVASTBot — the spoken **conversation** layer (Section X.Y) and the **Nav2 navigation** stack — are developed and evaluated independently, yet the whole point of a receptionist robot is that they act as one: a visitor *says* where they want to go, and the robot *drives* them there. This section describes exactly how the spoken intent on one side becomes a metric goal on the other, and back again as spoken feedback.

The integration is deliberately narrow. The conversation half and the navigation half of the system meet at **exactly two seams**, and nowhere else:

1. the LLM's `navigate_to_room` **function (tool) call**, which converts a free-form Vietnamese request into a single structured room key; and
2. the `guide_node` **bridge**, which converts that room key into a Nav2 `NavigateToPose` goal and owns the small finite-state machine of the trip.

Keeping the interface this thin is what lets the "communication" and "navigation" chapters of this thesis stay separable while the robot behaves as an integrated whole. Everything below elaborates these two seams, the shared map they both depend on, and the end-to-end flow that ties them together.

## X.V.1 The Shared Map and the Five Waypoints

Both halves of the system are anchored to a single shared artefact: the **occupancy-grid map of the 3rd floor of building A25** and a small set of named **waypoints** placed on it. The map is the common coordinate frame (`map`) in which the conversation layer reads the robot's pose and the navigation layer drives.

**Map choosing.** The SLAM phase (Section X.W.2) produced several candidate maps of the same corridor across different recording runs (for example `ivastbot_map4`); the run with the cleanest, loop-closed geometry was kept as the deployment map, `best_map`. The two halves of the system both load this one file, so there is never any disagreement about where a room is. The map metadata is:

| Field | Value | Meaning |
|---|---|---|
| `resolution` | 0.05 m / pixel | Each grid cell is 5 cm |
| `origin` | `[-21.6, -9.01, 0]` | World coordinate of the map image's bottom-left corner |
| `mode` | trinary | Cells are free / occupied / unknown |
| `occupied_thresh` / `free_thresh` | 0.65 / 0.25 | Occupancy probability cut-offs |

At run time the same map file is consumed twice: the navigation stack's `map_server` + AMCL use it for localization and planning (Section X.W.3–X.W.4), while the LLM worker uses the *waypoints* defined on it as the only legal set of destinations.

**The five waypoints.** Destinations are not free coordinates — they are five fixed, human-meaningful points captured once by driving the robot to each spot under teleoperation and saving its localized `map → base_link` pose (`navigation/scripts/waypoint_saver`). They are stored in `navigation/maps/my_map_waypoints.yaml`, each as a full 2-D pose (position **and** orientation), so that the robot not only reaches a room but finishes *facing* the way a guide should:

| Key | Room | x (m) | y (m) | Guest-guidable |
|---|---|---|---|---|
| `diem_don_khach` | Reception / waiting point (robot's home) | 0.00 | 0.00 | yes ("take me back") |
| `phong_robot` | Robot research room | −5.10 | −0.78 | yes |
| `phong_thay_tien` | Office of Dr. Ngô Mạnh Tiến (group lead) | −8.89 | −1.58 | yes |
| `phong_plc` | Automation / "PLC" research room | −12.56 | −2.12 | yes |
| `nha_ve_sinh` | Restroom | −15.91 | −2.67 | yes |

*Table X.? — The five mapped waypoints. The orientation quaternion of each (omitted here for brevity) sets the robot's final heading on arrival.*

Two things are worth noting from the coordinates. First, the home point `diem_don_khach` is the map origin `(0, 0)` — the robot's reception post and the place it returns to after every trip. Second, the five points string out along a single near-straight line (x decreasing from 0 to −16 while y stays near 0 to −2.7): they sit along **one corridor**. This is the same geometry that the navigation evaluation identifies as weakly constrained along the corridor axis (Section X.W.3), and it is the direct reason a goal's *final heading* is harder to hit than its *position* — a fact that surfaces again in the guide flow.

**Figure X.? (to be added)** will visualize these five waypoints overlaid on the `best_map` occupancy grid, with each point labelled by its room and its arrival heading drawn as an arrow.

```
   reception                                                     restroom
   (home, 0,0)   phong_robot   phong_thay_tien   phong_plc      nha_ve_sinh
       ●─────────────●──────────────●───────────────●───────────────●──►  x (−)
       0           −5.1           −8.9            −12.6           −15.9
              ← single corridor, waypoints strung along its axis →
```
*Figure X.? placeholder — the five waypoints lie along one corridor; the real figure overlays them on the map image.*

## X.V.2 The Navigation Function Exposed to the LLM

The first seam is a single OpenAI **function-calling tool**, `navigate_to_room(room_name)`, exposed to the LLM by the `llm_worker`. It is the *only* tool the model has, and it is the only way the language layer can ever move the robot.

**The tool is generated from the map, not hard-coded.** At start-up the worker reads the waypoint YAML, takes its keys, and builds the tool definition so that the `room_name` parameter is an `enum` of exactly those keys:

```python
self._waypoints = _load_waypoints()
self._room_keys = list(self._waypoints.keys())
self._tools = [_build_nav_tool(self._room_keys)] if self._room_keys else []
```

This dynamic construction has an important safety consequence: **the language layer can never name a destination the navigation layer cannot reach.** Adding a room to the map (a new waypoint key) automatically teaches the chatbot about it on the next launch, and removing one removes it from the model's choices — the two layers cannot drift out of sync. Each enum value is paired with a Vietnamese description (`_ROOM_DESCRIPTIONS`) so the model can map ambiguous wording to the right key, and if *no* waypoints are found the tool is disabled entirely and the robot simply never offers to guide.

**The prompt draws a sharp line between "tell me about" and "take me to".** The system prompt instructs the model to call `navigate_to_room` **only** when the guest actually asks to be *guided* ("dẫn tôi đến phòng X", "đưa mình đi…", "cho mình về sảnh"), and explicitly **not** to call it when the guest merely asks *where* a room is ("phòng X ở đâu") — in that case it answers in one or two sentences and does not move the robot. This distinction is the difference between an information request and a physical action, and getting it wrong (driving off when someone only asked a question) would be a serious usability failure.

**When the model decides to guide, it stays silent.** The prompt requires that when the model emits the tool call it produces **no accompanying text**, because `guide_node` speaks its own confirmation sentence; the worker enforces this defensively at the stream level as well — once a tool-call delta is seen, any stray reply text in the same response is suppressed:

```python
if delta.tool_calls:
    saw_tool_call = True
...
if text_delta and saw_tool_call:
    text_delta = ''      # guide_node owns the spoken confirmation
```

Without this, the guest would hear two overlapping confirmations of the same trip.

**Dispatch.** The answer arrives as a stream (Section X.Y.6), so the worker accumulates the tool call's streamed `arguments` fragments, and only when the stream ends with `finish_reason == 'tool_calls'` does it parse the JSON and issue a `StartGuide` service request to `guide_node`:

```python
if name == 'navigate_to_room':
    room = (args.get('room_name') or '').strip()
    ...
    req = StartGuide.Request(); req.room_name = room
    self._cli_guide_start.call_async(req)
```

That service call is the hand-off across the seam: from here on, the navigation half owns the trip.

## X.V.3 Two-Layer Room Resolution

Spoken language is messy — a guest may say "phòng tự động hóa", "phòng PLC", or just "PLC" for the same room. Resolution from words to a waypoint key therefore happens in **two independent layers**, which makes the system robust even if one layer is wrong:

1. **At the LLM (semantic).** The model maps the guest's phrasing to one of the enum keys using the Vietnamese descriptions. This handles paraphrase, context, and follow-ups ("and the other one?") that a literal matcher cannot.
2. **At `guide_node` (lexical fallback).** The `StartGuide` request is *still* passed through a `WaypointMatcher` before becoming a goal. The matcher loads `waypoint_aliases.yaml` — a per-room list of literal Vietnamese phrases — and does a **longest-substring** match against the incoming text (so "phòng nghiên cứu robot" beats the bare "robot" when both could match). If the LLM already sent a clean key, the matcher passes it straight through; if instead a raw spoken phrase arrives, the matcher still resolves it.

This belt-and-braces design means the same alias table (`conversation_pipeline/config/waypoint_aliases.yaml`) is the shared dictionary for both `session_node` (which uses the matcher to recognize the *return-home* and cancel intents) and `guide_node` (which uses it to resolve goals) — so the two nodes can never disagree about what counts as a known room. A request that matches nothing in either layer is rejected cleanly with `no waypoint matched`, and the robot does not move.

## X.V.4 The Guide Bridge and Its Finite-State Machine (`guide_node`)

The second seam is `guide_node`, the bridge that turns a resolved room key into actual motion. It owns the **`NavigateToPose` action client** — the single connection from the whole conversation system into Nav2 — and a small FSM for the trip:

```
 IDLE ──StartGuide(room)──► NAVIGATING ──Nav2 success──► ARRIVED
   ▲                            │                           │
   │                            ├─cancel──► CANCELLED       │ StartGuide(home)
   │                            └─reject/fail──► FAILED      ▼
   └──────────────── Nav2 success ◄──────────────── RETURNING
```

**Building the goal.** For a resolved key, the node reads the waypoint's full pose from the YAML and constructs a `NavigateToPose` goal in the `map` frame — position **and** orientation — so Nav2 plans to the exact spot and final heading recorded for that room.

**Nav2 is gated *before* anything else happens.** The handler checks that the Nav2 action server is actually up (`wait_for_server`) **before** it changes any state, sends any goal, or speaks any intro. If Nav2 is down, the robot changes nothing and says one short sentence ("hệ thống dẫn đường chưa được bật") instead of announcing — or attempting — a trip it cannot make. Because `guide_node` is the *single chokepoint* into Nav2, this one gate protects every caller: the LLM's `navigate_to_room`, and the session node's end-of-session return-home.

**Busy and rejection handling.** If a trip is already running (`NAVIGATING`/`RETURNING`), a new request is refused with `already busy` rather than interrupting the current one. If Nav2 accepts the goal, the node tracks the `ClientGoalHandle` so the trip can later be cancelled; if Nav2 *rejects* it, the node apologizes and drops to `FAILED`.

**Terminal outcomes drive both state and speech.** When the action result returns, the status decides the outcome: `SUCCEEDED` on an outbound trip → speak "đã đến … rồi nhé" and enter `ARRIVED`; `SUCCEEDED` on a return trip → silently re-enter `IDLE` at home; `CANCELED` → "tôi đã dừng lại", `CANCELLED`; anything else → an apology and `FAILED`. Every transition is republished on `/conversation/guide/state` (latched), which is what lets `session_node` suppress the LLM while the robot is moving and drive the navigation-blue status LED.

## X.V.5 End-to-End Flow: "Dẫn tôi đến phòng PLC"

Putting the pieces together, here is a complete guided trip from spoken request to arrival and back, tracing both seams:

```
1. Guest speaks   ──► blink500 VAD segments the utterance ──► /speech_audio
2. stt_worker     ──► PhoWhisper transcript ──► /conversation/stt/final
3. session_node   ──► keyword filter: not a greeting/farewell/cancel
                       ──► republish on /conversation/stt/filtered_final
4. llm_worker     ──► GPT decides this is a GUIDE request (not a question)
                       ──► emits navigate_to_room(room_name="phong_plc"), NO text
                       ──► StartGuide service call ───────────────┐  [SEAM 1]
5. guide_node     ──► WaypointMatcher confirms key  [SEAM 2]      │
                       ──► gate: Nav2 server up? yes               ◄┘
                       ──► state IDLE→NAVIGATING (latched)
                       ──► speak "Mình sẽ dẫn bạn đến phòng tự động hóa ngay."
                            (one LlmToken on /conversation/llm/tokens → TTS)
                       ──► NavigateToPose goal @ (−12.56, −2.12, heading)
6. Nav2           ──► plans + drives the robot down the corridor
   session_node   ──► sees guide/state=NAVIGATING → suppresses LLM,
                       listens ONLY for cancel keywords, LED = cyan
7. Nav2 result    ──► SUCCEEDED
   guide_node     ──► speak "Đã đến phòng tự động hóa rồi nhé." → state ARRIVED
8. Guest says     ──► "quay lại" / "tạm biệt" at destination
   session_node   ──► StartGuide(diem_don_khach) ──► guide_node RETURNING
                       ──► Nav2 drives home, silently → IDLE at (0,0)
```

The same `LlmToken` topic carries the LLM's generated answers, the guide node's scripted trip sentences, and any error apologies — one **universal speech bus** (Section X.Y.2), so every spoken output of the robot, generated or scripted, reaches the visitor through the identical TTS path.

## X.V.6 Safety, Suppression, and Edge Cases

Several behaviours exist specifically because the two layers are wired together and a naive coupling would be unsafe or annoying:

- **Cancellation never depends on the cloud.** While the robot is moving (`NAVIGATING`/`RETURNING`), `session_node` suppresses the LLM entirely and listens only for local cancel keywords ("dừng lại", "thôi", "quay lại"). A "stop" command must act immediately, so it must not wait on an LLM round-trip; it goes straight to `guide_node`'s cancel service, which cancels the live Nav2 goal.
- **No double confirmation.** As described in X.V.2, the LLM is silenced on the turn it triggers a trip, because `guide_node` speaks the confirmation. The guest hears exactly one "I'll take you there."
- **Nav2-down is graceful, not silent failure.** The pre-goal gate means a guide request with navigation off produces one honest sentence and no phantom motion.
- **Return-to-base is just another guide.** Ending a session, or saying farewell at a destination, dispatches a `StartGuide` for the home waypoint — so the return trip reuses the exact same gated, cancellable path as an outbound trip, rather than a separate code path.
- **The robot never invents a route.** Critically for an integrated system, the LLM is forbidden from describing turn-by-turn directions (Section X.Y.6); when a guest wants to *get* somewhere, the only thing the language layer can do is call the function and let Nav2 — which actually knows the map — do the driving. The conversation layer talks; the navigation layer moves; neither pretends to do the other's job.

## X.V.7 Summary

The communication and navigation stacks integrate through a deliberately thin, two-seam interface built on a single shared map. The LLM converts free Vietnamese speech into one structured `navigate_to_room` call whose legal destinations are generated directly from the waypoint map, so the language layer can never name an unreachable room. `guide_node` converts that call into a `NavigateToPose` goal, owns the trip's finite-state machine, and acts as the single, Nav2-gated chokepoint shared by every caller. A second lexical layer (`WaypointMatcher` over an alias table) makes room resolution robust, the universal token bus makes all spoken feedback uniform, and a local keyword path keeps the "stop" command independent of the network. The result is that a visitor can simply say where they want to go and be walked there — with the spoken half and the driving half of the robot each doing only the job it is good at.
