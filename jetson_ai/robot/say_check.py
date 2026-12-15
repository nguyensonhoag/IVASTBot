#!/usr/bin/env python3
"""
Thử CÁCH ĐỌC của robot (pronounce.yaml) mà không cần loa:
  aisay "Robot IVASTBOT hỗ trợ email và wifi"
     -> in chữ sau khi chuẩn hoá, tạo wav, rồi cho chính Whisper nghe lại để xem có ra đúng chữ không.
  aisay -o /tmp/thu.wav "..."   lưu file wav để nghe
  aisay --en "Hello, where is the institute"   đọc bằng giọng Anh
  aisay --file cau.txt          mỗi dòng một câu (dùng để kiểm tra hàng loạt)
Nghe lại bằng Whisper là cách đo GIÁN TIẾP: máy nghe ra đúng chữ thì tai người thường cũng nghe rõ.
"""
import argparse, io, os, sys, time, requests, soundfile as sf

AI = os.environ.get("AI_URL", "http://127.0.0.1:8000")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("text", nargs="*")
    ap.add_argument("-o", "--out"); ap.add_argument("--en", action="store_true")
    ap.add_argument("--file"); ap.add_argument("--no-listen", action="store_true")
    a = ap.parse_args()
    lines = [l.strip() for l in open(a.file, encoding="utf-8") if l.strip()] if a.file else [" ".join(a.text)]
    if not lines or not lines[0]: sys.exit("Cần một câu: aisay \"...\"")
    lang = "en" if a.en else None
    import pronounce                                         # cùng từ điển với server (pronounce.yaml)
    for text in lines:
        lg = lang or pronounce.lang_of(text)
        norm = pronounce.say_text(text, lg)
        print(f"\n[{lg}] {text}\n  đọc: {norm}")
        t = time.perf_counter()
        r = requests.post(f"{AI}/tts", json={"text": text, "lang": lg}, timeout=120); r.raise_for_status()
        wav = r.content; dur = len(wav) / (22050 * 2)
        print(f"  {dur:.1f} giây, {(time.perf_counter()-t)*1000:.0f} ms")
        if a.out: open(a.out, "wb").write(wav); print(f"  đã lưu {a.out}")
        if not a.no_listen:
            h = requests.post(f"{AI}/stt", data=wav, timeout=180).json()["text"]
            print(f"  máy nghe lại: {h}")


if __name__ == "__main__":
    main()
