# 2.2 Background and Technical Review

This section reviews the scientific and technical background underlying the two halves of the present work — autonomous indoor navigation and spoken human–robot interaction — and positions the design choices made in iVASTBot with respect to the state of the art. The review proceeds from the robotic middleware (Section 2.2.1), through mapping, localization and navigation (Sections 2.2.2–2.2.3), to the speech and language technologies that form the conversation pipeline (Sections 2.2.4–2.2.6), and closes with related work on service and receptionist robots (Section 2.2.7) and a summary of the technology choices adopted in this thesis (Section 2.2.8).

## 2.2.1 Robotic Middleware: ROS and ROS 2

Virtually all modern research and an increasing share of commercial mobile robots are built on the Robot Operating System (ROS), introduced by Quigley et al. at Willow Garage as an open-source, peer-to-peer message-passing framework that decomposes a robot into loosely coupled nodes communicating over typed topics and services [1]. Its successor, ROS 2, re-architected this model on top of the Data Distribution Service (DDS) standard, adding real-time-capable transport, configurable Quality-of-Service (QoS) policies (reliability, durability, history depth), multi-machine discovery without a central master, and lifecycle management — design decisions documented by Macenski et al. in *Science Robotics* together with case studies of ROS 2 "in the wild" [2]. Actuation in the ROS ecosystem is commonly abstracted through the `ros_control` framework, which separates controller algorithms (e.g., differential-drive kinematics) from hardware interfaces through a real-time-safe plugin architecture [3].

The present work is built entirely on ROS 2 Humble. Two ROS 2 features proved particularly consequential for the system design: (i) DDS QoS durability (`TRANSIENT_LOCAL`, "latched" topics), which this thesis uses to broadcast session state and worker readiness to late-joining nodes without polling; and (ii) the `ros2_control` hardware-abstraction layer, through which a custom C++ `SystemInterface` plugin drives the robot's CAN-bus wheel motors while the stock differential-drive controller provides odometry.

## 2.2.2 Simultaneous Localization and Mapping (SLAM)

A mobile robot operating in an unknown building must build a map of its environment while simultaneously estimating its own pose within that map — the SLAM problem, formalized in probabilistic terms and surveyed comprehensively in the two-part tutorial of Durrant-Whyte and Bailey [4], [5] and in the textbook treatment of Thrun, Burgard and Fox [6]. Classical solutions estimate the joint posterior over robot trajectory and map using extended Kalman filters or particle filters; Grisetti et al.'s Rao-Blackwellized particle filter (the basis of the widely used GMapping package) made grid-based laser SLAM practical on real robots by adaptive proposal distributions and selective resampling [7]. A second family of methods formulates SLAM as pose-graph optimization, in which laser scans become nodes constrained by scan-matching and loop-closure edges; Google's Cartographer demonstrated real-time 2D LiDAR pose-graph SLAM with branch-and-bound loop closure on portable hardware [8]. Cadena et al. survey the field's evolution toward this "robust-perception age," including long-term mapping and map maintenance [9].

For this thesis, mapping is performed with **SLAM Toolbox** by Macenski and Jambrečić [10], the default SLAM solution of ROS 2. SLAM Toolbox is a pose-graph SLAM system descended from Karto's scan matcher that adds lifelong mapping, map serialization and continued mapping sessions, and an interactive mode for map editing. Consistent with the scope of this work — a single, structurally stable office floor — only its core online mapping capability is used: the robot is teleoperated once around the third floor of building A25 while SLAM Toolbox builds a 2D occupancy grid from filtered LiDAR scans, and the resulting map is saved and reused for all subsequent autonomous operation. No lifelong-mapping or multi-session features are required.

## 2.2.3 Localization and Autonomous Navigation

Once a map exists, the robot must localize within it and plan collision-free motion. The de facto standard for map-based localization is Monte Carlo Localization (MCL), introduced by Dellaert, Fox, Burgard and Thrun, which represents the pose posterior by a particle set updated with odometry and laser observations [11]; its adaptive variant (KLD-sampling) is implemented in ROS as AMCL. For local motion generation, the Dynamic Window Approach (DWA) of Fox, Burgard and Thrun searches the space of dynamically feasible velocity commands for one that maximizes progress while respecting obstacle and acceleration constraints [12].

In ROS 2, these components are integrated in **Nav2**, the successor of the original ROS navigation stack. Macenski et al. describe its architecture in "The Marathon 2" [13]: a behavior-tree-orchestrated set of action servers for global planning, local control, and recovery behaviors, operating over layered costmaps, and validated by kilometers-scale autonomous runs in dynamic campus environments. Nav2 exposes navigation to client code as a `NavigateToPose` action — the exact interface through which the conversation layer of this thesis dispatches guidance goals.

As with SLAM, this thesis deliberately uses Nav2's standard, well-validated configuration rather than novel navigation algorithms: AMCL for localization on the prebuilt map, the default global planner on an inflated static-plus-obstacle costmap, and a DWB local controller, with waypoints for each destination room recorded in a YAML file. The research contribution of this thesis lies not in extending the navigation state of the art but in the **system integration** — coupling a conversational AI layer to Nav2 so that navigation goals originate from natural Vietnamese dialogue (Section 2.2.6) — and in the hardware bring-up (custom `ros2_control` CAN motor interface, LiDAR self-scan filtering, odometry calibration) required to make the standard stack work on a custom-built chassis.

## 2.2.4 Automatic Speech Recognition (ASR / Speech-to-Text)

Automatic speech recognition underwent two revolutions in the past decade and a half. The first replaced Gaussian-mixture acoustic models with deep neural networks, yielding dramatic error-rate reductions across all major benchmarks, as documented in the influential overview by Hinton et al. [14]. The second replaced the entire modular pipeline (acoustic model, pronunciation lexicon, language model) with end-to-end neural architectures. Self-supervised pre-training proved decisive for low-resource languages: wav2vec 2.0 by Baevski et al. learns speech representations from unlabeled audio and achieves strong recognition accuracy after fine-tuning on minutes of transcribed data [15]. Most recently, Radford et al.'s **Whisper** demonstrated that a single encoder–decoder Transformer trained on 680,000 hours of weakly supervised multilingual audio attains robust, near-human transcription across many languages and acoustic conditions without dataset-specific fine-tuning [16].

Vietnamese ASR has benefited directly from this line of work. **PhoWhisper**, released by VinAI Research, fine-tunes Whisper on an 844-hour corpus covering diverse Vietnamese accents and achieves state-of-the-art results on benchmark Vietnamese ASR datasets [17]. This thesis employs the open-source *PhoWhisper-base* checkpoint as its STT engine, executed locally (offline, no cloud dependency) via the HuggingFace `transformers` library. Upstream of recognition, utterance segmentation is performed by a frame-based energy voice-activity detector in the spirit of classical statistical VAD [18], augmented in this work with a pre-speech ring buffer and silence-continuation window to avoid clipping word onsets (Chapter X).

## 2.2.5 Speech Synthesis (Text-to-Speech)

Modern neural text-to-speech began with WaveNet, van den Oord et al.'s autoregressive generative model of raw waveforms, which first closed most of the naturalness gap to human speech [19]. Tacotron 2 combined a sequence-to-sequence mel-spectrogram predictor with a WaveNet vocoder to synthesize speech judged close to human recordings from plain text [20]. Subsequent work removed the slow autoregressive components: FastSpeech 2 generates spectrograms in parallel from explicit duration, pitch and energy predictors [21], and VITS unified acoustic modeling and vocoding in a single end-to-end variational architecture with adversarial training [22]. A newer paradigm treats TTS as language modeling over discretized audio-codec tokens; VALL-E showed that such codec language models can perform **zero-shot voice cloning** — synthesizing arbitrary text in a voice specified by only a 3-second enrollment recording [23].

For Vietnamese synthesis, this thesis adopts **VieNeu-TTS** [24], an open-source on-device Vietnamese TTS model fine-tuned from the NeuTTS Air codec-language-model architecture. VieNeu-TTS offers the properties that a mobile reception robot requires: fully offline CPU inference in its quantized (GGUF/ONNX) "turbo" mode, 24 kHz output quality, and zero-shot voice cloning from a 3–5 s reference recording, which allows the robot's voice persona to be changed without retraining. The thesis's contribution at this layer is architectural rather than model-level: the TTS worker consumes the language model's *streamed* output and synthesizes sentence-sized chunks incrementally, so that playback of the first sentence overlaps generation of the rest (Chapter X).

## 2.2.6 Large Language Models and Agentic AI

The Transformer architecture of Vaswani et al. [25] underlies essentially all current language models. Brown et al. demonstrated with GPT-3 that scaling autoregressive Transformers to hundreds of billions of parameters yields strong few-shot performance on diverse tasks without task-specific training [26]. Ouyang et al.'s InstructGPT showed that reinforcement learning from human feedback (RLHF) aligns such models with user intent, making them practical as instruction-following assistants [27]; GPT-4 extended these capabilities further [28]. For dialogue applications such as a receptionist robot, two properties of modern LLM APIs are essential: *streaming generation*, which emits the response token-by-token and thus bounds time-to-first-word, and *controllability through system prompts*, which fixes persona, scope and output format.

A rapidly growing body of work — often termed *agentic AI* — connects LLMs to external tools and actuators. Toolformer demonstrated that a language model can learn when and how to call external APIs [29], and ReAct interleaved chain-of-thought reasoning with tool actions in a single prompting loop [30]. In robotics, SayCan grounded an LLM's task-level suggestions in a robot's actual skill repertoire, letting language guide *feasible* physical action [31], and PaLM-E trained an embodied multimodal language model whose outputs directly parameterize robot plans [32]. Together these works establish the pattern adopted here: the LLM acts as the cognitive layer that decides *what* to do, while vetted robot skills execute *how*.

This thesis applies that pattern in deliberately minimal, engineering-grade form. The dialogue brain is an OpenAI GPT chat model accessed through the streaming chat-completions API with **function calling**: the model is given exactly one tool, `navigate_to_room`, whose argument schema (an enumeration of valid rooms) is generated at runtime from the navigation stack's waypoint file — so the language layer can never command a destination the planner cannot reach. The system prompt constrains persona (a humorous Vietnamese receptionist), knowledge scope (only the rooms that actually exist), and output format (punctuation restricted to periods and commas, which double as prosodic pause markers and streaming flush delimiters for the TTS stage); a sliding-window dialogue memory and live robot pose injected from the TF tree provide conversational and spatial grounding. Heavyweight agentic frameworks (multi-step planners, autonomous tool chains) are intentionally avoided: a reception scenario requires exactly one safety-relevant physical action, and routing it through a single auditable function call plus a keyword-based cancel reflex keeps the system predictable.

## 2.2.7 Service, Tour-Guide and Receptionist Robots

Socially interactive mobile robots in public buildings have a research lineage spanning three decades. RHINO, deployed in the Deutsches Museum Bonn, was the first museum tour-guide robot to combine probabilistic localization and planning with interaction in a crowded public space [33]; its successor MINERVA toured the Smithsonian, adding learned interaction behaviors and serving as a landmark validation of probabilistic robotics in the wild [34]. On the interaction side, Gockley et al.'s "Valerie the Roboceptionist" at Carnegie Mellon University studied long-term human–receptionist-robot interaction, finding that sustained engagement requires personality and conversational depth beyond simple information kiosks [35]. Commercially, SoftBank's Pepper became the first mass-produced sociable humanoid explicitly marketed for reception and customer-facing roles [36].

These systems predate modern foundation models: their dialogue was finite-state or template-based, their speech recognition keyword-driven. The recent availability of robust open-source ASR (Whisper-family), neural TTS, and instruction-tuned LLMs makes it possible — as this thesis demonstrates — for a small academic team to assemble a receptionist robot whose conversational fluency exceeds what earlier flagship projects achieved, by integrating pretrained foundation models with a standard navigation stack rather than building each capability from scratch. For the Vietnamese language specifically, this integration has additional value, since commercial receptionist platforms offer limited Vietnamese support, whereas PhoWhisper [17] and VieNeu-TTS [24] provide state-of-the-art open Vietnamese speech components.

## 2.2.8 Summary of Technology Choices

Table 2.1 summarizes the reviewed technology families and the concrete choices made in iVASTBot. The guiding principle is consistent across layers: **use mature, well-validated open-source components for solved problems (mapping, localization, planning, speech models), and concentrate original engineering effort on system integration** — the real-time streaming conversation pipeline, the LLM-to-Nav2 tool-calling bridge, the dialogue session FSM with reflex shortcuts and echo guarding, and the custom hardware interface — where no off-the-shelf solution exists.

*Table 2.1 — Technology families reviewed and choices adopted in this work.*

| Layer | State of the art (reviewed) | Adopted in this thesis |
|---|---|---|
| Middleware | ROS [1], ROS 2 / DDS QoS [2], ros_control [3] | ROS 2 Humble; `ros2_control` with custom CAN `SystemInterface`; latched QoS for state/readiness |
| Mapping | RBPF [7], Cartographer [8], pose-graph SLAM [9] | SLAM Toolbox [10], basic online mapping, single static map |
| Localization / navigation | MCL [11], DWA [12], Nav2 [13] | Nav2 with stock AMCL + default planners; YAML waypoints; `NavigateToPose` action |
| Speech-to-text | DNN ASR [14], wav2vec 2.0 [15], Whisper [16] | PhoWhisper-base [17], offline local inference; energy VAD front-end [18] |
| Text-to-speech | WaveNet [19], Tacotron 2 [20], FastSpeech 2 [21], VITS [22], codec-LM zero-shot TTS [23] | VieNeu-TTS [24] (turbo/CPU mode, 24 kHz, optional voice cloning), incremental sentence-chunked synthesis |
| Language / agency | Transformer [25], GPT-3 [26], RLHF [27], GPT-4 [28]; Toolformer [29], ReAct [30], SayCan [31], PaLM-E [32] | OpenAI GPT chat model, streaming API, single `navigate_to_room` function call grounded in the waypoint map |
| Application domain | RHINO [33], MINERVA [34], Roboceptionist [35], Pepper [36] | Vietnamese-speaking receptionist robot for VAST, integrating all layers above |

## References

[1] M. Quigley, K. Conley, B. Gerkey, J. Faust, T. Foote, J. Leibs, R. Wheeler, and A. Y. Ng, "ROS: An open-source Robot Operating System," in *Proc. ICRA Workshop on Open Source Software*, Kobe, Japan, 2009.

[2] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, eabm6074, 2022.

[3] S. Chitta, E. Marder-Eppstein, W. Meeussen, V. Pradeep, A. Rodríguez Tsouroukdissian, J. Bohren, D. Coleman, B. Magyar, G. Raiola, M. Lüdtke, and E. Fernández Perdomo, "ros_control: A generic and simple control framework for ROS," *Journal of Open Source Software*, vol. 2, no. 20, p. 456, 2017.

[4] H. Durrant-Whyte and T. Bailey, "Simultaneous localization and mapping: Part I," *IEEE Robotics & Automation Magazine*, vol. 13, no. 2, pp. 99–110, 2006.

[5] T. Bailey and H. Durrant-Whyte, "Simultaneous localization and mapping (SLAM): Part II," *IEEE Robotics & Automation Magazine*, vol. 13, no. 3, pp. 108–117, 2006.

[6] S. Thrun, W. Burgard, and D. Fox, *Probabilistic Robotics*. Cambridge, MA: MIT Press, 2005.

[7] G. Grisetti, C. Stachniss, and W. Burgard, "Improved techniques for grid mapping with Rao-Blackwellized particle filters," *IEEE Transactions on Robotics*, vol. 23, no. 1, pp. 34–46, 2007.

[8] W. Hess, D. Kohler, H. Rapp, and D. Andor, "Real-time loop closure in 2D LIDAR SLAM," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, 2016, pp. 1271–1278.

[9] C. Cadena, L. Carlone, H. Carrillo, Y. Latif, D. Scaramuzza, J. Neira, I. Reid, and J. J. Leonard, "Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age," *IEEE Transactions on Robotics*, vol. 32, no. 6, pp. 1309–1332, 2016.

[10] S. Macenski and I. Jambrečić, "SLAM Toolbox: SLAM for the dynamic world," *Journal of Open Source Software*, vol. 6, no. 61, p. 2783, 2021.

[11] F. Dellaert, D. Fox, W. Burgard, and S. Thrun, "Monte Carlo localization for mobile robots," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, 1999, pp. 1322–1328.

[12] D. Fox, W. Burgard, and S. Thrun, "The dynamic window approach to collision avoidance," *IEEE Robotics & Automation Magazine*, vol. 4, no. 1, pp. 23–33, 1997.

[13] S. Macenski, F. Martín, R. White, and J. Ginés Clavero, "The Marathon 2: A navigation system," in *Proc. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 2020, pp. 2718–2725.

[14] G. Hinton, L. Deng, D. Yu, G. E. Dahl, A. Mohamed, N. Jaitly, A. Senior, V. Vanhoucke, P. Nguyen, T. N. Sainath, and B. Kingsbury, "Deep neural networks for acoustic modeling in speech recognition: The shared views of four research groups," *IEEE Signal Processing Magazine*, vol. 29, no. 6, pp. 82–97, 2012.

[15] A. Baevski, Y. Zhou, A. Mohamed, and M. Auli, "wav2vec 2.0: A framework for self-supervised learning of speech representations," in *Advances in Neural Information Processing Systems (NeurIPS)*, vol. 33, 2020, pp. 12449–12460.

[16] A. Radford, J. W. Kim, T. Xu, G. Brockman, C. McLeavey, and I. Sutskever, "Robust speech recognition via large-scale weak supervision," in *Proc. International Conference on Machine Learning (ICML)*, PMLR vol. 202, 2023, pp. 28492–28518.

[17] T.-T. Le, L. T. Nguyen, and D. Q. Nguyen, "PhoWhisper: Automatic speech recognition for Vietnamese," in *Proc. ICLR 2024 Tiny Papers Track*, 2024. arXiv:2406.02555.

[18] J. Sohn, N. S. Kim, and W. Sung, "A statistical model-based voice activity detection," *IEEE Signal Processing Letters*, vol. 6, no. 1, pp. 1–3, 1999.

[19] A. van den Oord, S. Dieleman, H. Zen, K. Simonyan, O. Vinyals, A. Graves, N. Kalchbrenner, A. Senior, and K. Kavukcuoglu, "WaveNet: A generative model for raw audio," arXiv:1609.03499, 2016.

[20] J. Shen, R. Pang, R. J. Weiss, M. Schuster, N. Jaitly, Z. Yang, Z. Chen, Y. Zhang, Y. Wang, R. Skerry-Ryan, R. A. Saurous, Y. Agiomyrgiannakis, and Y. Wu, "Natural TTS synthesis by conditioning WaveNet on mel spectrogram predictions," in *Proc. IEEE International Conference on Acoustics, Speech and Signal Processing (ICASSP)*, 2018, pp. 4779–4783.

[21] Y. Ren, C. Hu, X. Tan, T. Qin, S. Zhao, Z. Zhao, and T.-Y. Liu, "FastSpeech 2: Fast and high-quality end-to-end text to speech," in *Proc. International Conference on Learning Representations (ICLR)*, 2021.

[22] J. Kim, J. Kong, and J. Son, "Conditional variational autoencoder with adversarial learning for end-to-end text-to-speech," in *Proc. International Conference on Machine Learning (ICML)*, PMLR vol. 139, 2021, pp. 5530–5540.

[23] C. Wang, S. Chen, Y. Wu, Z. Zhang, L. Zhou, S. Liu, Z. Chen, Y. Liu, H. Wang, J. Li, L. He, S. Zhao, and F. Wei, "Neural codec language models are zero-shot text to speech synthesizers (VALL-E)," arXiv:2301.02111, 2023.

[24] P. N. N. Bao, "VieNeu-TTS: Vietnamese text-to-speech with instant voice cloning," open-source software, 2025. [Online]. Available: https://github.com/pnnbao97/VieNeu-TTS

[25] A. Vaswani, N. Shazeer, N. Parmar, J. Uszkoreit, L. Jones, A. N. Gomez, Ł. Kaiser, and I. Polosukhin, "Attention is all you need," in *Advances in Neural Information Processing Systems (NeurIPS)*, vol. 30, 2017, pp. 5998–6008.

[26] T. B. Brown, B. Mann, N. Ryder, M. Subbiah, J. Kaplan, P. Dhariwal, et al., "Language models are few-shot learners," in *Advances in Neural Information Processing Systems (NeurIPS)*, vol. 33, 2020, pp. 1877–1901.

[27] L. Ouyang, J. Wu, X. Jiang, D. Almeida, C. Wainwright, P. Mishkin, et al., "Training language models to follow instructions with human feedback," in *Advances in Neural Information Processing Systems (NeurIPS)*, vol. 35, 2022, pp. 27730–27744.

[28] OpenAI, "GPT-4 technical report," arXiv:2303.08774, 2023.

[29] T. Schick, J. Dwivedi-Yu, R. Dessì, R. Raileanu, M. Lomeli, L. Zettlemoyer, N. Cancedda, and T. Scialom, "Toolformer: Language models can teach themselves to use tools," in *Advances in Neural Information Processing Systems (NeurIPS)*, vol. 36, 2023.

[30] S. Yao, J. Zhao, D. Yu, N. Du, I. Shafran, K. Narasimhan, and Y. Cao, "ReAct: Synergizing reasoning and acting in language models," in *Proc. International Conference on Learning Representations (ICLR)*, 2023.

[31] M. Ahn, A. Brohan, N. Brown, Y. Chebotar, O. Cortes, B. David, et al., "Do as I can, not as I say: Grounding language in robotic affordances (SayCan)," in *Proc. Conference on Robot Learning (CoRL)*, 2022. arXiv:2204.01691.

[32] D. Driess, F. Xia, M. S. M. Sajjadi, C. Lynch, A. Chowdhery, B. Ichter, et al., "PaLM-E: An embodied multimodal language model," in *Proc. International Conference on Machine Learning (ICML)*, PMLR vol. 202, 2023, pp. 8469–8488.

[33] W. Burgard, A. B. Cremers, D. Fox, D. Hähnel, G. Lakemeyer, D. Schulz, W. Steiner, and S. Thrun, "Experiences with an interactive museum tour-guide robot," *Artificial Intelligence*, vol. 114, no. 1–2, pp. 3–55, 1999.

[34] S. Thrun, M. Beetz, M. Bennewitz, W. Burgard, A. B. Cremers, F. Dellaert, D. Fox, D. Hähnel, C. Rosenberg, N. Roy, J. Schulte, and D. Schulz, "Probabilistic algorithms and the interactive museum tour-guide robot Minerva," *The International Journal of Robotics Research*, vol. 19, no. 11, pp. 972–999, 2000.

[35] R. Gockley, A. Bruce, J. Forlizzi, M. Michalowski, A. Mundell, S. Rosenthal, B. Sellner, R. Simmons, K. Snipes, A. C. Schultz, and J. Wang, "Designing robots for long-term social interaction," in *Proc. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 2005, pp. 1338–1343.

[36] A. K. Pandey and R. Gelin, "A mass-produced sociable humanoid robot: Pepper, the first machine of its kind," *IEEE Robotics & Automation Magazine*, vol. 25, no. 3, pp. 40–48, 2018.
