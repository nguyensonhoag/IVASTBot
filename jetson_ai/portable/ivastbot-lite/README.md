# IVASTBOT 2.0 – bản nhẹ để thử trên laptop

> **Nếu laptop ở cùng mạng với Jetson (192.168.50.x) thì KHÔNG cần gói này**: mở thẳng
> `https://192.168.50.98:8443/` bằng Chrome/Edge (bấm *Nâng cao → Tiếp tục*) là đã dùng được
> mic + loa của laptop với model thật của robot. Gói này dành cho lúc mang máy đi chỗ khác / không có Jetson.

Cùng mã nguồn với robot trên Jetson (Viện Vật lý), chỉ thay model cho chạy được bằng CPU:

| | Jetson AGX Orin | Bản nhẹ này |
|---|---|---|
| LLM | qwen3:4b-instruct-2507 (GPU) | **qwen3:1.7b** (CPU) hoặc trỏ về Jetson |
| STT | Whisper large-v3-turbo (GPU, transformers) | **faster-whisper small, int8 CPU** |
| TTS | Piper vi_VN-vais1000-medium | **giống hệt** (đã kèm trong gói, 61 MB) |
| Kho kiến thức | 11k token nằm trong prompt (KV cache) | tắt (chỉ `robot/knowledge.md`) |

Mục đích: nghe thử **giọng đọc (TTS)** và thử **nhận dạng tiếng nói (STT)** bằng mic/loa của laptop.

## Cài (1 lần)
**Windows**: cài Python (python.org — 3.12, 3.13 hay 3.14 đều đủ wheel; nhớ tích *Add python.exe to PATH*) rồi bấm đúp `setup.bat`.
**Linux/macOS**: `./setup.sh`

Tải khoảng 300 MB thư viện (venv ~560 MB). Không cần torch/transformers, không cần GPU.
Đã thử cài sạch từ đầu trên Linux ARM; **chưa thử thật trên Windows** (wheel của cả 3 bản Python đều có sẵn).

## Chạy
```
run.bat                 (Windows)      ./run.sh        (Linux/macOS)
```
Trình duyệt tự mở `http://localhost:8080` → bấm **🎤 Chạm để nói** → nói → bấm lại để dừng.
Trang sẽ hiện câu nhận dạng được, câu trả lời, thời gian từng chặng, rồi phát giọng Piper ra loa.

- `run.bat --no-llm` : chỉ thử STT + TTS, không cần Ollama (gõ chữ vào ô text sẽ báo lỗi LLM, đó là bình thường).
- `./run.sh --lan`   : mở `https://<IP-laptop>:8443/` cho điện thoại cùng WiFi vào (bấm *Nâng cao → Tiếp tục* vì chứng chỉ tự ký).
  Chỉ chạy trên Linux/macOS vì cần `openssl`; trên Windows thì dùng thẳng trang `https://192.168.50.98:8443/` của Jetson.

Lần chạy đầu tải model STT (~500 MB) nên chờ vài phút; lần sau ~15 s.

## Muốn có LLM
Cách 1 – chạy ngay trên laptop: cài [Ollama](https://ollama.com/download) rồi
```
ollama pull qwen3:1.7b
```
CPU laptop trả lời ~3–8 token/s (Jetson: 26) và **nội dung hay sai** (model nhỏ + kho kiến thức đang tắt).
Chỉ dùng để thấy pipeline chạy; muốn câu trả lời đúng như robot thật thì dùng cách 2.

Cách 2 – **dùng LLM của Jetson** (khuyên dùng, nhanh như thật): laptop cùng WiFi với Jetson, đặt biến môi trường trước khi chạy
```
Windows:      set OLLAMA_URL=http://192.168.50.98:11434
Linux/macOS:  export OLLAMA_URL=http://192.168.50.98:11434
```
rồi sửa `robot/models.yaml`: `llm.model: qwen3:4b-instruct-2507-q4_K_M`, và trong `robot/guard.yaml` đặt
`knowledge_base.enabled: true` để có đủ kho kiến thức. (IP Jetson đổi thì sửa lại; Jetson phải đang bật.)

## Chỉnh model / thông số
Tất cả nằm ở `robot/models.yaml` (model, temperature, số token, num_ctx, thiết bị chạy STT).
Chính sách trả lời (chặn gì, dài bao nhiêu, câu soạn sẵn) ở `robot/guard.yaml`; kiến thức ở `robot/knowledge.md`
và thư mục `knowledge/`.

STT chậm quá thì đổi `stt.model: base` (kém hơn); laptop có card NVIDIA thì `device: cuda`, `compute_type: float16`.

## Không có trong gói này
Camera/nhận diện mặt (`vision.py`), cầu nối ROS, model LLM (tải bằng Ollama), model Whisper (tự tải lần đầu).
