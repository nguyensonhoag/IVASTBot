# X.Z Evaluation: Conversation System and LLM

This section reports how well the conversation system performs in practice. It does
not explain how the system is built — that is covered earlier — but instead asks
three plain questions about the finished pipeline:

1. **How fast does the robot answer?** (response latency)
2. **How well does it hear?** (Vietnamese speech-to-text accuracy)
3. **How good are the answers, and do they stay inside the rules we set?** (LLM
   quality and constraint compliance)

### X.Z.1 Test Setup

All numbers come from a single recorded run. The whole pipeline was launched on one
machine so that every message shares the same clock, and the session was recorded
to a rosbag. A person then read a fixed script of 25 Vietnamese sentences
(`stt_reference_script.md`), one sentence per turn, waiting for the robot to finish
each answer before reading the next. Because the script is fixed and known in
advance, it acts as the ground truth for measuring speech-to-text accuracy.

Every analysis number was extracted *offline* from that recording by a single
script (`analyze_conversation_bags.py`). This is possible because almost every
message in the pipeline carries a timestamp, and the speech-to-text result even
records its own inference time. Measuring offline from one shared recording means
the timing numbers are consistent and reproducible, with no extra instrumentation
disturbing the live system.

Of the 25 scripted sentences, the run produced **24 transcriptions, 22 real LLM
turns, and 2 reflex shortcut turns** (greeting and farewell, which never reach the
LLM). One sentence (#6) was never captured by the microphone front-end — the reader
skipped it or the voice-activity detector missed it — so it is excluded from the
accuracy figures and the effective speech-to-text sample size is 24, not 25.

The test conditions were favourable: one speaker, a quiet room, clear scripted
reading, and a close-worn wireless microphone. The results below should therefore be
read as the system's performance under good conditions, not as its behaviour in a
noisy, crowded lobby.

### X.Z.2 Response Latency

For a receptionist robot, the most important timing number is how long the visitor
waits in silence between finishing their sentence and hearing the robot start to
speak. We call this the **end-to-end latency**, and we split it into three stages
that add up:

- **Stage A — Speech-to-text:** from end of speech to a finished transcript.
- **Stage B — LLM time-to-first-token:** from the transcript to the first word the
  LLM produces. This includes the round trip over the network to the LLM service.
- **Stage C — LLM to first audio:** from that first word to the moment the robot
  begins synthesizing speech.

Table X.1 summarises the timing across all 22 real LLM turns.

| Stage | Meaning | Median | p95 | Max |
|---|---|---|---|---|
| A — Speech-to-text | end of speech → transcript | 0.16 s | 0.19 s | 0.22 s |
| B — LLM first token | transcript → first LLM word | **1.12 s** | 1.85 s | 2.43 s |
| C — LLM → audio | first word → speech starts | 0.27 s | 0.52 s | 0.65 s |
| **End-to-end** | **end of speech → robot speaks** | **1.65 s** | **2.42 s** | 2.79 s |

*Table X.1 — Response latency by stage. Median end-to-end wait is 1.65 s.*

The headline result is a **median wait of 1.65 seconds** from the visitor finishing
their sentence to the robot starting to talk, with 95% of turns answered within
2.42 seconds. For a spoken conversation this feels prompt and natural.

Three points stand out from the breakdown:

**The robot's own work is not the bottleneck.** Speech-to-text takes only about
0.16 s, and the gap between the LLM's first word and the start of speech is about
0.27 s. Together the parts that run on the robot account for well under a third of
the total wait.

**The wait is dominated by the LLM.** Stage B — waiting for the first word back
from the LLM service — alone takes 1.12 s, roughly **68% of the total latency**.
This is the network round trip and the LLM's own startup time, not anything the
robot does. The practical consequence is clear: to make the robot answer faster,
the lever is the choice of LLM and how it is hosted, not the robot software.

**Speech starts early, before the answer is finished.** Stage C is short (0.27 s)
because the robot begins speaking the first sentence as soon as the LLM has produced
it, instead of waiting for the whole answer. The full LLM generation actually takes
about 0.42 s on average (and up to 1.3 s for longer answers), but the visitor never
waits for that — the streaming design hides it behind the first spoken sentence.

The per-stage spread is shown in Figure X.2, and the per-turn breakdown in
Figure X.3. The timing is stable: 21 of the 22 turns land between roughly 1.2 s and
2.1 s. The two visible outliers are the very first turn (2.79 s, a cold start) and a
couple of longer answers about the institute, where the LLM's first-token time
happened to be higher. The green speech-to-text band at the bottom of Figure X.3 is
almost invisible, which visually confirms that the LLM (orange) drives the wait.

![Conversation latency by stage](../eval_plots/conversation_latency_breakdown.png)
*Figure X.2 — Distribution of latency for each stage across the 22 LLM turns. The
LLM first-token stage is both the largest and the most variable.*

![Per-turn latency breakdown](../eval_plots/conversation_latency_per_turn.png)
*Figure X.3 — Per-turn wait time, split into speech-to-text (green), LLM
first-token (orange), and LLM-to-audio (purple). The LLM dominates every turn.*

### X.Z.3 Speech-to-Text Accuracy

Accuracy was measured against the fixed script using two standard error rates:
**Word Error Rate (WER)**, the share of words wrong, and **Character Error Rate
(CER)**, the share of characters wrong. Before comparing, both the reference and the
transcript were normalised (lower-cased, punctuation removed, spacing collapsed) so
that only real differences count.

Across the 24 captured sentences (173 words total), the Vietnamese speech-to-text
engine (PhoWhisper-medium) achieved:

- **Overall WER = 4.05%** (7 wrong words out of 173).
- **Average CER = 1.93%.**
- **18 of 24 sentences were transcribed perfectly** (0% error).

A WER of about 4% is a strong result for Vietnamese and means the transcript handed
to the LLM is almost always clean. Table X.2 lists every error in the run.

| # | Reference | Recognised as | Error type |
|---|---|---|---|
| 9 | …nghiên cứu robot… | …nghiên cứu **của** robot… | extra word |
| 10 | phòng **PLC** là phòng gì | phòng **pi lc** là phòng gì | **abbreviation misread** (1 word → 2) |
| 14 | …cho khách không | …cho khách **hàng** không | extra word |
| 16 | …hoạt động **thế** nào | …hoạt động **như** nào | substituted word |
| 17 | …phòng **tự** động hóa | …phòng **thứ** động hóa | substituted word |
| 21 | …đến **tham** quan… | …đến **thăm** quan… | homophone substitution |

*Table X.2 — All speech-to-text errors in the run. Five of the six are single,
meaning-preserving slips; one is the abbreviation "PLC".*

The clearest weakness is **abbreviations**. The term "PLC" was spelled out by the
engine as "pi lc", a 40% error on that short sentence that alone accounts for most
of the total WER, as the tall red bar in Figure X.4 shows. This is a known
limitation of speech recognition with letter-by-letter abbreviations. Since lobby
visitors are likely to say "PLC" often, a sensible improvement is a small
post-processing step that normalises spelled-out forms ("pi lc", "pi e lờ xê") back
to "PLC" before the text reaches the LLM.

The other five errors are each a single added or swapped word and do not change the
meaning of the sentence; in every case the LLM still answered correctly. In other
words, beyond the abbreviation issue, the speech-to-text errors had no practical
effect on the conversation.

![Speech-to-text accuracy per utterance](../eval_plots/conversation_stt_accuracy.png)
*Figure X.4 — Per-sentence WER (red) and CER (blue). Most sentences are error-free;
the single tall bar is the "PLC" abbreviation, sentence #6 is the one not captured.*

### X.Z.4 LLM Answer Quality and Rule Compliance

The LLM is given two hard rules by the system: keep every answer to **one or two
sentences**, and **never invent walking directions** (no "turn left", "go straight",
and so on), because giving directions is the navigation system's job, not the
chatbot's. Both rules were checked automatically on all 22 LLM answers.

- **Length:** 0 of 22 answers exceeded two sentences. The "short answer" rule was
  followed every single time.
- **No invented directions:** 0 of 22 answers contained direction phrases. The
  no-directions rule was also followed perfectly.

Full compliance on both rules is an important result for a receptionist: the robot
stays concise and never misleads a visitor with a route it made up.

Answer content was then read by hand for all 22 question-answer pairs:

- **22 of 22 answers were correct and relevant.** The robot correctly identified its
  location (3rd floor, building A25, Institute of Physics), correctly listed the
  three research rooms, correctly explained that PLC means automation, and gave
  reasonable information about VAST and the institute.
- **One recurring rough edge:** the robot **repeated its offer to guide the visitor**
  ("I can take you to…") on several turns (turns 5–11 and 14), even though the system
  prompt asks it to offer only once. This is not wrong information, but it sounds
  repetitive. It can be fixed by tightening the prompt or by filtering out duplicate
  offers after generation.

So on quality the system scores very well: every answer was accurate and stayed
inside the rules, with the only blemish being a stylistic over-repetition of the
guide offer rather than any factual error.

### X.Z.5 Not Yet Evaluated and Limitations

One planned measurement was **not** completed in this run: whether the LLM picks the
**correct destination room** when a visitor asks to be guided somewhere (the
"navigation intent"). Measuring this needs a second recording made with a fake
navigation server in place, so that the chosen room name is published into the bag
without the robot having to physically move. The analysis script already supports
this, and the ground-truth list of 10 guide requests is defined in the test plan; the
recording simply has not been made yet.

The following limitations should be kept in mind when reading the numbers above:

- **Favourable conditions only.** All results are from one quiet, single-speaker,
  scripted session with a close microphone. Noisy, crowded, or spontaneous speech
  would likely lower the accuracy and is untested.
- **The "robot speaks" mark is approximate.** The end-to-end latency is measured up
  to the moment the robot *starts synthesizing* the first chunk of speech, which is
  marginally before the first sound actually leaves the speaker. The dominant stage
  (LLM first-token) is measured exactly, so the main conclusion is unaffected.
- **Single run, read once.** Each sentence was spoken only once, so the accuracy and
  latency figures are one measurement per sentence, not an average over repeats.
- **Answer quality is a qualitative read** of one session by one reader, not a
  formal multi-rater score.

### X.Z.6 Summary

Under good conditions the conversation pipeline meets the needs of a receptionist
robot. Vietnamese speech-to-text is accurate (about 4% WER, with most sentences
transcribed perfectly), the response wait is short and steady (median 1.65 s, 95% of
turns under 2.42 s), and the LLM gives correct, relevant answers while obeying both
hard rules — short replies and no invented directions — in every turn. The main
speed limit is not the robot at all but the time spent waiting for the first word
back from the LLM service, which is about two-thirds of the total wait. The two
concrete things to improve are the speech engine's handling of abbreviations such as
"PLC", and the LLM's habit of repeating its offer to guide the visitor.
