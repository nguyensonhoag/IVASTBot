---
name: ivastbot-paper-revecit2026
description: "Conference paper on the IVASTBot AI pipeline for REV-ECIT 2026 (deadline 15/10/2026, ≤6 pages, all Vietnamese) — files, sources, open items"
metadata:
  node_type: memory
  type: project
  originSessionId: f203404b-3025-477e-863d-b7eaee5b2fa4
  modified: 2026-10-06T07:58:43.092Z
---

Paper in `~/paper/`: `IVASTBOT_Pipeline_AI_REVHN.docx` (built from the REV form `Form Viết bài REVHN.docx` by rewriting word/document.xml; generator `src/build.py` + `src/figs.py`, needs the template unpacked at scratch `tpl/un` to rerun), PDF preview, Q&A file `CAU_HOI_CAN_TRA_LOI.md` (user answers + Claude's answers tagged [Claude]).

Conference facts (rev-ecit.vn, checked 2026-10-06): REV-ECIT 2026, submit by 15/10/2026 via EasyChair conf=revecit2026, ≤6 pages IEEE format, "hoàn toàn bằng tiếng Việt", not blind, ≤30% overlap. Corresponding author TS. Ngô Mạnh Tiến, nmtien@iop.vn; other authors still placeholders "Nguyễn Văn A/B". Acknowledgment = đề tài VAST code "CT0000.01/24-25" (looks like a placeholder — flagged).

Navigation numbers come from the base repo `~/Downloads/IVASTBot-main/docs/eval_results_{nav,amcl,slam}_2026-06-1x.md` (Nav2 15/15, median 13.6 cm, ≥0.53 m from people). Previous cloud version (PhoWhisper + GPT-5 + VieNeu) results in `eval_results_conversation_2026-06-18.md`. User trashed `conversation_pipeline`/guide_node from that repo on 06/10, so nothing on ROScube consumes `/ai/intent` yet → end-to-end voice→Nav2 untested (stated as limitation).

**Why:** user is writing this paper with Claude; numbers must stay traceable to logs.
**How to apply:** keep ≤6 pages when editing; any new number must come from a log/doc. Related: [[jetson-receptionist-robot]].
