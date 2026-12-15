"""Đọc models.yaml (model + thông số suy luận, một chỗ duy nhất). Thiếu file / thiếu khoá -> dùng DEFAULTS.
Ưu tiên: biến môi trường OLLAMA_URL / LLM_MODEL / EMBED_MODEL > models.yaml > DEFAULTS."""
import copy, os, yaml

HERE = os.path.dirname(os.path.abspath(__file__))
FILE = os.environ.get("MODELS_YAML", os.path.join(HERE, "models.yaml"))

DEFAULTS = {
    "ollama": {"url": "http://127.0.0.1:11434"},
    "llm": {"model": "qwen3:8b"},
    "chat": {"model": None, "temperature": 0.3, "repeat_penalty": 1.1, "max_tokens": 130, "timeout_sec": 60},
    "classifier": {"model": "qwen3:8b", "temperature": 0, "max_tokens": 3, "timeout_sec": 30},
    "extract": {"model": None, "temperature": 0, "max_tokens": 60, "timeout_sec": 30},
    "joke": {"model": None, "temperature": 0.9, "top_p": 0.95, "repeat_penalty": 1.15, "max_tokens": 140, "timeout_sec": 60},
    "fun": {"model": None, "temperature": 0.7, "repeat_penalty": 1.1, "max_tokens": 200, "timeout_sec": 60},
    "embedding": {"model": "bge-m3", "timeout_sec": 300},
    "stt": {"model": "openai/whisper-large-v3-turbo", "dtype": "float16", "device": "cuda", "language": "vietnamese"},
    "tts": {"voice": "~/ai/models/piper/vi_VN-vais1000-medium.onnx", "sample_rate": 22050},
    "vision": {"pack": "buffalo_s", "det_size": 416, "ctx_id": -1},
}


def load():
    cfg = copy.deepcopy(DEFAULTS)
    try:
        with open(FILE, encoding="utf-8") as f:
            user = yaml.safe_load(f) or {}
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict): cfg[k].update(v)
            else: cfg[k] = v
    except FileNotFoundError:
        pass
    if os.environ.get("OLLAMA_URL"): cfg["ollama"]["url"] = os.environ["OLLAMA_URL"]
    if os.environ.get("LLM_MODEL"): cfg["llm"]["model"] = os.environ["LLM_MODEL"]
    if os.environ.get("EMBED_MODEL"): cfg["embedding"]["model"] = os.environ["EMBED_MODEL"]
    for k in ("chat", "classifier", "extract", "joke", "fun"):   # model: null -> llm.model
        cfg[k]["model"] = cfg[k].get("model") or cfg["llm"]["model"]
    v = os.path.expanduser(cfg["tts"]["voice"])                     # đường dẫn tương đối -> tính từ thư mục robot/ (bộ kit chạy máy khác)
    cfg["tts"]["voice"] = v if os.path.isabs(v) else os.path.normpath(os.path.join(HERE, v))
    return cfg


def options(sec):
    """Phần 'options' gửi cho Ollama từ một mục cấu hình (chat/classifier/extract/joke/fun)."""
    o = {"temperature": sec["temperature"], "num_predict": sec["max_tokens"]}
    for k in ("repeat_penalty", "top_p", "num_ctx"):
        if k in sec: o[k] = sec[k]
    return o


M = load()
