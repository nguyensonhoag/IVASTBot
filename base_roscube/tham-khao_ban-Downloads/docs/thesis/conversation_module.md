# X.Y Conversation Module

## X.Y.1 Overview and Design Goals

The Conversation Module is the subsystem that enables iVASTBot to hold a natural, spoken Vietnamese dialogue with visitors. It implements a complete speech-interaction loop — **Voice Activity Detection (VAD) → Speech-to-Text (STT) → Large Language Model (LLM) → Text-to-Speech (TTS)** — built entirely on the ROS 2 publish/subscribe architecture, so that each processing stage runs as an independent node and the stages are decoupled in time.

The central design problem is **latency and naturalness**. A naive serial pipeline (record the full utterance → transcribe → wait for the complete LLM answer → synthesize the complete answer → play it) would leave the visitor waiting in silence for many seconds, which immediately breaks the illusion of a conversation. The module attacks this problem at two different levels, and it is worth separating them clearly because they are often conflated:

- **Process level (start-up cost).** The three heavy models — PhoWhisper for STT, GPT for the LLM, and VieNeu for TTS — are each expensive to bring online. They are loaded as **three independent operating-system processes that boot at the same time**, not one after another, and each is warmed up at boot so that the *first* visitor never pays a cold-start penalty (Section X.Y.3).
- **Turn level (per-answer cost).** During a live turn the module overlaps the three stages — the robot begins *speaking the first sentence of its answer while the LLM is still generating the rest* — so that most of the LLM's generation time is hidden behind the robot's own voice (Sections X.Y.6, X.Y.7).

On top of these two, the module applies four further techniques, each described in detail in the following subsections:

1. **Token-level streaming with incremental sentence-chunked synthesis** — converts the answer from one blocking string into a stream, which is what allows the turn-level overlap above (Sections X.Y.6, X.Y.7).
2. **Prosody-aware prompt engineering** — the LLM is explicitly constrained to produce punctuation that the TTS engine can render as natural pauses (Section X.Y.6).
3. **Reflex shortcuts** — high-frequency social utterances (greeting, farewell, cancel-navigation) are intercepted by a finite-state machine and answered instantly, without ever invoking the LLM (Section X.Y.8).
4. **Acoustic echo guarding** — the robot mutes its own ears while it speaks, so it never transcribes and answers its own voice (Section X.Y.8).

The module consists of four ROS 2 packages:

| Package | Role |
|---|---|
| `blink500_ros` | Microphone driver + energy-based VAD; segments the audio stream into complete utterances |
| `conversation_msgs` | Custom message and service definitions (the data contracts between all stages) |
| `conversation_workers` | The three heavy "worker" nodes: `stt_worker`, `llm_worker`, `tts_worker` |
| `conversation_pipeline` | The `session_node` orchestrator (dialogue FSM), the `guide_node` navigation bridge, and a PyQt5 kiosk UI |

Figure X.1 shows the overall data flow.

```
                         ┌──────────────────────────────────────────────┐
                         │                session_node                  │
                         │  (dialogue FSM, shortcuts, echo guard, LED)  │
                         └──┬─────────▲──────────▲──────────────▲───────┘
                            │filtered │/stt/final│/tts/status   │/guide/state
                            ▼         │          │              │
 Blink500 mic ─/speech_audio─► stt_worker        │          guide_node ──► Nav2
      │                       (PhoWhisper)       │              ▲
      └──/vad, /doa_raw            │             │              │ navigate_to_room
                                   ▼             │              │ (LLM tool call)
                 /conversation/stt/filtered_final│              │
                                   ▼             │              │
                              llm_worker ────────┼──────────────┘
                              (GPT, streaming)   │
                                   │ /conversation/llm/tokens (token stream)
                                   ▼             │
                              tts_worker ────────┘
                              (VieNeu-TTS, sentence-chunked playback)
```
*Figure X.1 — Conversation Module data flow. Solid arrows are ROS 2 topics; the LLM additionally dispatches navigation via a service call to `guide_node`.*

## X.Y.2 Message Contracts (`conversation_msgs`)

All inter-node communication uses a small set of purpose-built ROS 2 interfaces. Defining these as first-class message types (rather than ad-hoc strings) makes every stage independently testable and replaceable:

| Interface | Fields | Purpose |
|---|---|---|
| `SttFinal` (msg) | `stamp, text, duration_s, audio_path, doa_deg` | One finished transcription, with inference time, the saved WAV path (for offline analysis), and direction-of-arrival |
| `SttPartial` (msg) | `stamp, speaking, status_vi` | Live UI feedback ("Đang nghe…" / "Đang xử lý…") |
| `LlmToken` (msg) | `stamp, seq, delta, is_first, is_last` | **One streamed text fragment** of the LLM answer; `is_last` is the end-of-response sentinel |
| `LlmFinal` (msg) | `stamp, user_text, bot_text` | The completed turn (for UI and logging) |
| `TtsStatus` (msg) | `stamp, state, chunk_text` | `speaking` / `idle` / `error` — drives the echo guard and the status LED |
| `SessionState` (msg) | `active, reason` | Global on/off state of the dialogue session |
| `GuideState` (msg) | `state, room_name` | Navigation FSM state (`IDLE, NAVIGATING, ARRIVED, RETURNING, FAILED, CANCELLED`) |
| `StartSession`, `StopSession` (srv) | → `ok, message` | Session control (called by the kiosk UI buttons) |
| `StartGuide` (srv) | `room_name` → `ok, message` | Dispatch a guided trip to a named room |

The `LlmToken` message is the key abstraction of the whole module: it turns the LLM's answer from a single blocking string into an **ordered stream of deltas**, which is what allows speech synthesis to start before generation has finished. Notably, it is also used as a *universal speech bus*: the session node and the guide node inject their own pre-scripted sentences (greeting, farewell, "I will guide you to room X") as a single token with `is_first = is_last = true`, so every spoken output of the robot — generated or scripted — flows through one identical TTS path.

`SessionState`, and every worker's `ready` flag, are published with **`TRANSIENT_LOCAL` (latched) QoS**, depth 1. This ROS 2 durability setting means the last published value is cached and automatically delivered to any subscriber that joins later. Its importance is directly tied to the parallel-loading design of the next section: a worker that finishes loading its model a minute after start-up immediately learns whether a session is already active, and the orchestrator immediately learns that worker is ready, *without any polling protocol* — even though nobody can predict the order in which the three workers will finish loading.

## X.Y.3 Process Architecture, Parallel Model Loading, and the Readiness Handshake

This section answers a question that the data-flow diagram alone does not: how the module is brought online, and *why bringing it online the way it does is what keeps the latency low*. The short answer is that the module is a set of independent processes that load their models concurrently and then announce themselves through latched topics, rather than a single program that loads everything in sequence.

**Multi-process layout.** The launch file (`full_pipeline.launch.py`) starts **six independent ROS 2 nodes — six separate operating-system processes — in one shot**: the microphone driver, the three workers (`stt_worker`, `llm_worker`, `tts_worker`), the `session_node` orchestrator, and the `guide_node` navigation bridge. Because they are separate processes, the operating system schedules them concurrently from the very first instant; there is no "main thread" that has to finish initializing one model before it can begin the next.

**Why concurrent loading matters for start-up latency.** The three models have very different and substantial load costs. PhoWhisper-medium must be pulled into GPU memory and converted to fp16; VieNeu-TTS must JIT-compile its ONNX/GGUF graphs; the LLM worker is comparatively light, since it holds no local model and only needs to construct an API client and read the waypoint list. If these were loaded sequentially inside one process, the time before the robot could answer would be the **sum** of the three load times. Because they load in parallel processes instead, the wall-clock time to readiness is approximately the **maximum** of the three — dominated by whichever single model is slowest to load, not by their total. The practical effect is that the robot is ready to converse in roughly the time of its heaviest single component rather than several components stacked end to end.

**Warm-up folded into boot.** Loading a model is not the same as it being fast. Both the STT and the TTS worker run a throw-away inference immediately after loading — the STT worker transcribes one second of silence, the TTS worker synthesizes "Xin chào." — *while still in their boot phase*. This forces each framework's lazy (JIT) graph initialization to happen now, in parallel with the other workers' loading, rather than on the visitor's very first question. The consequence is important and easy to overlook: **the first real exchange is as fast as every later one**, because the cold-start cost has been pushed entirely into the (already parallelized) boot window and is paid before any visitor arrives.

**Readiness handshake.** Loading finishes at an unpredictable, per-worker time, so the module needs a way to know when *all* of it is done without busy-waiting. Each worker publishes a single latched `Bool(true)` on its own topic — `/conversation/{stt,llm,tts}/ready` — the moment its model is loaded and warmed up. The `session_node` subscribes to all three, keeps a small readiness table, and holds the whole pipeline in a "loading" state (amber status LED) until every entry is true; only then does it publish `/conversation/pipeline/ready = true` and turn the LED to its idle colour. Two details make this robust:

- **Order-independence via latched QoS.** Because the three `ready` flags use `TRANSIENT_LOCAL` durability, it does not matter whether a worker finishes before or after the orchestrator subscribes — the last value is always delivered. This is exactly why the workers can be allowed to load in parallel at unpredictable speeds.
- **Deferred auto-activation.** If a "start session" request arrives from the kiosk *before* the pipeline is ready, the orchestrator does not reject it; it records the request as pending and **auto-activates the session the instant the last worker reports ready**. From the operator's point of view, pressing start during loading simply means "start as soon as you can." A 2-second heartbeat re-publishes the session and readiness state so that user interfaces on other machines converge even if a latched message is missed across the network.

**Resident, concurrent nodes at run time.** The same fact that gives the fast start — three heavy models all loaded at once — is also what makes each *turn* fast. All three workers stay resident for the whole session, so a turn never triggers a model reload: the audio flows STT → LLM → TTS through processes that are already hot. And because the three stages are independent processes communicating over topics, they can be busy on *different* turns' work at the same moment (the TTS worker speaking sentence *n* while the LLM worker is still generating sentence *n+2*). This pipeline overlap, detailed in Section X.Y.7, is only possible because the producers and consumers are decoupled, always-on nodes rather than calls in a single blocking function.

**Non-blocking concurrency inside each node.** Within every worker, heavy inference must never stall the ROS event loop, or latched-QoS delivery, timers, and readiness publishing would freeze while a model runs. Each worker therefore spins on a `MultiThreadedExecutor` (two threads) with its subscriptions on a `ReentrantCallbackGroup`, and uses a **non-blocking lock** as its concurrency guard: if a new utterance arrives while an inference is already running, the lock acquisition fails immediately and the utterance is dropped rather than queued (Sections X.Y.5, X.Y.6). The robot prefers to answer the *current* question, or ask the visitor to repeat, over building a backlog of stale answers — a queued reply to a question asked fifteen seconds ago feels far less natural than no reply at all.

**Physical distribution (optional split).** The same process decomposition allows the heavy front-end to be moved off the robot's onboard computer. An alternative launch (`conversation_laptop.launch.py`) runs the microphone driver, `stt_worker`, and `llm_worker` on a laptop, while `tts_worker`, `session_node`, and `guide_node` run on the roscube alongside Nav2. This was a deliberate latency decision in the opposite direction: a fully loaded roscube was starving Nav2's `controller_server` and `amcl` of CPU, costing their lifecycle heartbeats, so the speech models were relocated to keep navigation responsive. Because every stage already communicates over typed topics with explicit QoS, this split required *no code change* — only matching `ROS_DOMAIN_ID`, a shared clock, and keeping raw audio local to the laptop that owns the microphone.

The two timelines below contrast the start-up cost and the per-turn cost.

```
Boot (parallel, ≈ max of the three):                 Per turn (overlapped stages):
  t0 ── launch (6 processes start together)            STT:  ▓▓
        │                                               LLM:     ▓▓▓▓▓▓▓▓▓▓▓▓ (generating)
   STT  │■■■■■■■■ load+warmup ──► ready                 TTS:        ▓▓▓▓ ▓▓▓▓ ▓▓▓▓
   LLM  │■■ client+waypoints ──► ready                 play:          ◄═══►◄═══►◄═══►
   TTS  │■■■■■■ load+warmup ────► ready                        ▲ robot already speaking
        ▼                                                        while LLM still generating
   pipeline ready = max(STT,LLM,TTS), not the sum
```
*Figure X.2 — Left: the three models load and warm up in parallel processes, so time-to-ready is the slowest single model, not the sum. Right: at run time the stages overlap, so the visitor hears the first sentence while later sentences are still being generated and synthesized.*

## X.Y.4 Audio Front-End and Voice Activity Detection (`blink500_ros`)

Audio is captured by a **Saramonic Blink500 B2+ wireless USB microphone**, worn or held near the visitor. The `blink500_node` driver was written as a drop-in replacement for a microphone-array driver: it publishes the exact same three-topic interface (`/vad`, `/doa_raw`, `/speech_audio`), so the rest of the pipeline is microphone-agnostic and a multi-microphone array can be substituted later without changing a single downstream node.

The node performs **utterance segmentation** with an energy-based VAD, processing the input in 30 ms frames:

- Each frame is converted to 16-bit PCM at 16 kHz (with automatic polyphase resampling, since the Blink500B2+ only opens at 48 kHz), and its RMS energy is compared against a configurable threshold.
- **Speech onset:** when energy first exceeds the threshold, the node prepends a **0.5 s pre-speech ring buffer** to the utterance. This is an important naturalness detail: without it, the first phoneme of the visitor's sentence — the part spoken *before* the detector triggered — would be clipped, and the STT would systematically lose word onsets ("ạn" instead of "bạn").
- **Speech offset:** the utterance is closed only after **0.5 s of continuous silence** (the *continuation window*), so short intra-sentence pauses do not split one question into two fragments.
- **Sanity limits:** utterances shorter than 0.3 s are discarded as noise; utterances are truncated at 10 s.

Only when an utterance is complete is it published as a single `AudioData` message on `/speech_audio`. The binary `/vad` flag is published at onset/offset and drives the "Đang nghe…" indicator. Because the Blink500 is a single-channel device, `/doa_raw` is latched at 0; the field exists so that a future microphone array can provide real direction-of-arrival without interface changes.

Two threading details matter for real-time correctness: the PortAudio callback runs on a real-time audio thread and therefore does nothing except copy the frame into a bounded queue (dropping frames under overload rather than blocking), and all VAD logic runs on a dedicated processing thread.

## X.Y.5 Speech Recognition Worker (`stt_worker`)

The STT worker transcribes Vietnamese speech using **PhoWhisper** (VinAI), a Whisper model fine-tuned for Vietnamese, loaded through the HuggingFace `transformers` ASR pipeline and run on GPU (cuda:0, fp16) when available. The model id is a launch parameter; evaluation used PhoWhisper-medium. Three engineering measures keep it responsive and robust:

1. **Warm-up inference.** Immediately after loading, the node transcribes one second of silence. As described in Section X.Y.3, this happens during the parallel boot window, so the framework's lazy (JIT) initialization is paid before the visitor's first question rather than on it.
2. **Energy re-validation.** Before transcription, the utterance's overall RMS is checked against a second, higher threshold. This filters out segments that passed the frame-level VAD but are actually background noise — Whisper-family models are known to hallucinate text on silent or noisy input, so rejecting low-energy audio prevents the robot from "answering" sounds nobody made.
3. **Non-blocking concurrency guard.** The audio callback acquires an inference lock *without blocking*; if a transcription is already running, the new utterance is simply dropped and the UI shows "Đang xử lý…". As argued in Section X.Y.3, the robot prefers to miss one utterance over building a queue of stale ones.

The worker only listens at all when (a) a session is active (tracked via the latched `SessionState` topic) and (b) it is not muted by the echo guard (Section X.Y.8). Each accepted utterance is also archived as a timestamped WAV file, giving every conversation turn a reproducible audio trace for offline evaluation. The result is published as `SttFinal` on `/conversation/stt/final`, with the measured inference time carried in `duration_s` — which is what makes the offline latency analysis in the evaluation chapter possible without extra instrumentation.

## X.Y.6 Language Understanding and Response Generation Worker (`llm_worker`)

The LLM worker is the cognitive core of the module. For each filtered utterance it issues a **streaming** chat-completion request to an OpenAI GPT model (model id `gpt-5`, capped at 1200 completion tokens, minimal reasoning effort to minimize time-to-first-token) and republishes the answer *as it is generated*, token by token, on `/conversation/llm/tokens`. Each delta is wrapped in an `LlmToken` with a monotonically increasing `seq`, and a final empty token with `is_last = true` acts as the end-of-stream sentinel for the TTS stage. As in the STT worker, a non-blocking lock drops new utterances while a response is still streaming.

Because the worker holds no local model, it is the cheapest of the three to bring online (it only builds the API client and loads the waypoint list at boot); the speed cost it carries is instead at *run time*, in the network round trip to the LLM service — which the evaluation chapter identifies as the dominant component of the per-turn wait.

Several layers of context and constraint shape the generation:

**(a) Persona and grounding (system prompt).** The system prompt fixes the robot's identity (a receptionist robot on the 3rd floor of building A25, Institute of Physics, VAST), enumerates exactly the rooms that exist on the floor, and fixes a register: cheerful, lightly humorous, addressing the guest as *"bạn"* and itself as *"mình"/"tớ"*. Crucially, it also contains explicit **anti-hallucination rules**: the model is forbidden from inventing turn-by-turn walking directions ("rẽ trái, đi thẳng…"), because it has no model of the corridor layout — when a guest wants to reach a room, the model must use the navigation function instead of describing a route.

**(b) Conversation memory.** A `ConversationMemory` ring buffer stores the last 10 user/robot turn pairs and is rendered into the prompt as a dialogue history. This gives the conversation *referential continuity* — the visitor can ask "thế còn phòng kia?" ("and what about the other room?") and be understood — which is one of the strongest single contributors to perceived naturalness.

**(c) Spatial self-awareness.** On every turn the worker reads the robot's live pose from the TF tree (`map → base_link`) — chosen over subscribing to `/amcl_pose` because AMCL only republishes when the robot moves, while TF always holds the latest localized pose — computes the nearest mapped waypoint, and injects a one-line Vietnamese description ("Robot is currently at x = …, nearest to the Robot research room, about 1.2 m away") into the prompt. The model may use this only to answer "where are you?"-type questions; the prompt explicitly forbids deriving directions or distances from the coordinates. Pose access is strictly read-only.

**(d) Prosody-aware output constraints.** Because the text will be *spoken*, not read, the prompt enforces a punctuation discipline tailored to the TTS engine: the answer may contain **only periods and commas** (a regex additionally strips any other symbol from the stream — asterisks, markdown, etc., which would otherwise be read aloud or garble synthesis), and the model is *required* to place a comma at every natural pause point — after long subjects, between clauses, before conjunctions, with at least one comma in any sentence longer than 12 words. The prompt states the reason explicitly: without commas the synthesized voice sounds rushed and unnatural. This is a deliberate co-design of the LLM output format and the TTS input format — the periods double as the *flush triggers* for incremental synthesis (Section X.Y.7).

**(e) Function calling for navigation.** The worker exposes one tool to the model, `navigate_to_room(room_name)`, whose `enum` of valid rooms is built **dynamically from the navigation stack's waypoint YAML** at start-up — so the language layer can never reference a destination the navigation layer cannot reach, and adding a room to the map automatically teaches the chatbot about it. When the model decides the guest has asked to be *guided* (not merely *told about* a room — the prompt distinguishes the two), it emits a tool call; the worker accumulates the streamed tool-call arguments, parses them, and dispatches a `StartGuide` service request to `guide_node`. Any text the model produces alongside a tool call is suppressed, because `guide_node` speaks its own confirmation sentence — without this suppression the guest would hear two overlapping confirmations.

If the API call fails, the worker streams a polite Vietnamese apology through the same token topic, so even error handling is spoken naturally rather than failing silently.

## X.Y.7 Speech Synthesis Worker (`tts_worker`) — Incremental Sentence-Chunked Playback

The TTS worker uses **VieNeu-TTS**, a neural Vietnamese TTS engine producing 24 kHz mono audio, run in its CPU-friendly `turbo` (GGUF/ONNX) mode with a configurable emotion setting and optional voice selection — either a preset voice id or **zero-shot voice cloning** from a 3–5 s reference WAV. Like the STT worker, it performs a warm-up synthesis ("Xin chào.") at boot (Section X.Y.3) so the first real sentence is not delayed by graph loading.

Its central mechanism is the **incremental flush policy**, which converts the LLM token stream into speech with minimal latency. Tokens arriving on `/conversation/llm/tokens` are accumulated in a buffer that is flushed to the synthesizer when *either*:

- the buffer **ends with a period "." and has reached at least 40 characters** (`tts_min_chunk_chars`), i.e. a complete sentence of useful length is available; or
- the `is_last` sentinel arrives (flush whatever remains).

The 40-character minimum prevents degenerate chunks: very short fragments ("Vâng.") would each pay the synthesis-startup overhead and produce choppy, telegraphic speech, while waiting for the full answer would reintroduce the latency the streaming design exists to remove. With this policy, the robot starts speaking as soon as the LLM has finished its *first sentence*, and synthesis of sentence *n+1* overlaps with both the playback of sentence *n* and the generation of the sentences after it.

This is the **turn-level overlap** introduced in Section X.Y.1 and shown on the right of Figure X.2: a three-stage pipeline (generate ‖ synthesize ‖ play) that masks nearly all LLM latency behind the robot's own voice. It is only possible because the three workers are resident, concurrent processes (Section X.Y.3) and because the answer is a token *stream* rather than a single string (Section X.Y.2). It is also why the prompt constraints of Section X.Y.6(d) matter architecturally: the period is simultaneously a prosodic boundary *and* the streaming protocol's framing delimiter.

A strict threading rule keeps the node responsive: the ROS subscription callback only appends to the buffer and enqueues chunks — it never blocks. Actual synthesis and the blocking audio playback (`sounddevice.play` + `wait`) run on a **dedicated daemon playback thread** consuming a thread-safe queue, with a sentinel object used for clean shutdown. Around every chunk the worker publishes `TtsStatus` transitions (`speaking` → `idle`), which the session node consumes for echo guarding and LED feedback.

## X.Y.8 Dialogue Orchestration (`session_node`)

The session node is the conductor of the module. It owns a five-state dialogue **finite-state machine** — `INACTIVE, LISTENING, NAVIGATING, AT_DESTINATION, RETURNING` — and is the only component that decides *which* subsystem gets to react to a given utterance. Its readiness handshake — the mechanism that ties the three independently-loading workers into one pipeline — was described in Section X.Y.3; the remainder of its behaviour is the live-dialogue logic below.

**Utterance routing (reflex layer).** Every `SttFinal` passes through a keyword filter *before* the LLM:

- *Greeting* ("xin chào") → the node immediately speaks a fixed self-introduction. *Farewell* ("tạm biệt", "bye") in the `LISTENING` state → a fixed goodbye is spoken and the session closes; the same phrase at a destination (`AT_DESTINATION`) instead sends the robot back to its reception waypoint. These shortcuts are injected as a single `LlmToken` (`is_first = is_last = true`), reusing the normal TTS path.
- *While navigating* (`NAVIGATING`/`RETURNING`), the LLM is suppressed entirely; the node listens **only** for cancel keywords ("dừng lại", "thôi", "quay lại"…) and forwards them to `guide_node`'s cancel service. The keyword path is essential here precisely *because* the LLM is suppressed — a safety command must not depend on a cloud round-trip.
- Everything else is republished on `/conversation/stt/filtered_final`, the only topic the LLM worker listens to.

This two-tier design gives the robot **reflexes and cognition**: socially time-critical responses (a greeting must be answered instantly; a "stop!" must act immediately) bypass the multi-second LLM path, while open-ended questions get the full generative treatment.

**Echo guard (half-duplex turn-taking).** Because the robot's loudspeaker and microphone share a room, the robot would otherwise hear, transcribe, and answer *its own voice*, entering a feedback loop. On every `TtsStatus = speaking` the session node publishes a mute flag that makes the STT worker discard all audio; on `idle` it starts a **1.5 s delayed un-mute timer** that is cancelled and restarted if another TTS chunk begins. The delay absorbs room reverberation and the gap between consecutive chunks of one answer. The result is a clean half-duplex turn-taking protocol — the robot listens, *or* speaks, never both — which matches the turn-taking conventions of human reception dialogue. (The trade-off, barge-in capability, is discussed as future work.)

**Non-verbal feedback.** The node mirrors the dialogue state onto an RGB status LED (`/status_led`, driven by an external LED node) and, in parallel, onto the kiosk UI: amber = models loading, red = idle, **green = listening, blue = thinking (first LLM token of a streamed reply), magenta = speaking, cyan = navigating**. This is a deliberate human-robot-interaction measure: the unavoidable 1–3 s of STT + LLM latency is far more acceptable to a visitor when the robot visibly signals "I heard you and I am thinking" than when it stands inert.

**User interface.** A PyQt5 kiosk node provides start/stop buttons (calling the `StartSession`/`StopSession` services), a ChatGPT-style chat view in which the robot's answer streams in token by token from `/conversation/llm/tokens`, and the same color-coded status indicator — so the spoken interaction has a synchronized visual transcript.

## X.Y.9 Summary: Why the Interaction Feels Natural

The naturalness of the spoken interaction is not the product of any single model, but of the *composition* of mechanisms across the pipeline. They divide cleanly into the start-up-cost mechanisms of Section X.Y.3 and the per-turn mechanisms of the worker sections:

| Mechanism | Layer | Effect on perceived naturalness |
|---|---|---|
| Six independent processes, three models loaded in parallel | process | Time-to-ready is the slowest single model, not the sum of three |
| Warm-up inference (STT and TTS) at boot | process | First exchange is as fast as every other one; cold start paid before any visitor |
| Latched `ready` flags + deferred auto-activation | process/FSM | Order-independent start-up; pressing "start" during loading just means "start when ready" |
| Resident concurrent nodes + non-blocking locks | all workers | No per-turn model reload; robot answers the *current* question, never a stale backlog |
| Pre-speech ring buffer + silence continuation window | VAD | No clipped word onsets; mid-sentence pauses don't split questions |
| Energy re-validation before STT | STT | No hallucinated answers to background noise |
| Token streaming + sentence-chunked TTS flush | LLM/TTS | Robot starts answering after its first generated sentence; generation, synthesis and playback overlap |
| Punctuation-constrained prompting | LLM | Comma placement becomes pause placement → unhurried, well-phrased speech |
| 10-turn conversation memory | LLM | Follow-up questions and pronouns are understood |
| Persona + grounded room knowledge + anti-hallucination rules | LLM | Consistent, trustworthy character; never invents directions |
| Live pose context from TF | LLM | Robot can truthfully say where it is |
| Reflex shortcuts (greeting/farewell/cancel) | FSM | Social and safety-critical responses are instantaneous |
| TTS mute + 1.5 s un-mute hangover | FSM | Robot never talks to itself; clean turn-taking |
| LED + streaming UI feedback | FSM/UI | Thinking time reads as attention, not failure |

Architecturally, the module demonstrates the benefit of the ROS 2 decomposition at both levels. At boot, splitting the system into independent processes turns model loading from a serial sum into a parallel maximum and lets each model warm itself up before any visitor arrives. At run time, those same always-on, decoupled nodes — communicating over typed topics with explicitly chosen QoS (latched state, depth-100 token stream), with heavy inference confined to dedicated threads behind non-blocking locks — let the generate / synthesize / play stages overlap so the visitor hears speech long before the answer is finished. The same decomposition is what allows the heavy speech front-end to be physically relocated to a laptop, with no code change, to protect Nav2's CPU budget. The conversation layer and the navigation layer of the thesis meet in exactly two places — the dynamically generated `navigate_to_room` tool and the `guide_node` FSM — which keeps the "communication" and "navigation" halves of the system cleanly separable yet behaviorally integrated.
