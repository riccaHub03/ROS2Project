#!/usr/bin/env bash
# LLM of the hover dialogue (hover_cli.py --chat): vLLM, OpenAI-compatible, on 127.0.0.1:11434, weights from the local
# Hugging Face cache (offline).
#   bash demo_hover/llm_server.sh          # Qwen3-4B-Instruct-2507, FP8: about 8.5 GB of free GPU memory while it
#                                          # loads, 5.6 GB afterwards -> start it BEFORE the camera + SAM3 window
#   bash demo_hover/llm_server.sh small    # Qwen3-1.7B: 4.6 GB, fits next to a SAM3 node that is already running
# Ctrl-C stops it.
set -e
VENV=${VLLM_VENV:-$HOME/ros2_workspaces/humble/.venvs/qwen3-vllm}
export HF_HOME=${LLM_HF_HOME:-$HOME/ros2_workspaces/humble/.cache/huggingface}
export HF_HUB_OFFLINE=1
case "${1:-big}" in
  big)   MODEL=Qwen/Qwen3-4B-Instruct-2507; NAME=qwen3-4b-instruct-2507; EXTRA=(--quantization fp8); UTIL=0.36; LEN=6144 ;;
  small) MODEL=Qwen/Qwen3-1.7B;             NAME=qwen3-1.7b;             EXTRA=();                   UTIL=0.30; LEN=6144 ;;
  *) echo "usage: $0 [big|small]"; exit 2 ;;
esac
exec "$VENV/bin/vllm" serve "$MODEL" --host 127.0.0.1 --port "${LLM_PORT:-11434}" --served-model-name "$NAME" \
  "${EXTRA[@]}" --gpu-memory-utilization "${LLM_GPU_UTIL:-$UTIL}" --max-model-len "${LLM_MAX_LEN:-$LEN}" \
  --max-num-seqs 2 --enforce-eager
