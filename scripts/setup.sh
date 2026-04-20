#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV_DIR="${ROOT_DIR}/.venv"

echo "==> 项目目录: ${ROOT_DIR}"

if ! command -v python3 >/dev/null 2>&1; then
  echo "未找到 python3，请先安装 Python 3。"
  exit 1
fi

if [ ! -d "${VENV_DIR}" ]; then
  echo "==> 创建虚拟环境 .venv"
  python3 -m venv "${VENV_DIR}"
fi

echo "==> 激活虚拟环境并安装依赖"
source "${VENV_DIR}/bin/activate"
python -m pip install --upgrade pip
python -m pip install -r "${ROOT_DIR}/requirements.txt"

echo
echo "安装完成。"
echo "启动程序请执行:"
echo "  bash scripts/run.sh"

