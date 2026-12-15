#!/bin/bash
# Cài 1 lần (Linux/macOS). Cần Python 3.10+.
set -e
cd "$(dirname "$0")"
python3 -m venv venv
./venv/bin/pip install -U pip
./venv/bin/pip install -r requirements.txt
echo
echo "Xong. Chạy:  ./run.sh      (hoặc ./run.sh --no-llm nếu chưa cài Ollama)"
