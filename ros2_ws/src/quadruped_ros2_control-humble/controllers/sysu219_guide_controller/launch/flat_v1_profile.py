"""Shared preflight for the ten-frame SuperMimic policy on keyboard 5."""

import hashlib
import json


CONTRACT_SHA256 = "01a184396f9455c30fb39b2ae5cc4a1ee6a4fd92afd5f543e49aeb35e4c29ea3"


def require_flat_v1(model_dir):
    model = model_dir / "pure_hybrid_gait_key5.onnx"
    manifest = model.with_suffix(".json")
    if not model.is_file() or not manifest.is_file():
        raise RuntimeError(f"平地 V1 需要先导出 SuperMimic 十帧 760 维模型及清单到 {model_dir}（--slot 5）。")
    try:
        info = json.loads(manifest.read_text(encoding="utf-8"))
        contract = info["contract"]
        canonical = json.dumps(contract, separators=(",", ":"), sort_keys=True).encode()
        valid = (
            info["keyboard_slot"] == 5
            and contract["id"] == "sysu219.supermimic_flat76_history10.v1"
            and contract["observation_width"] == 760
            and hashlib.sha256(canonical).hexdigest() == info["contract_sha256"] == CONTRACT_SHA256
            and hashlib.sha256(model.read_bytes()).hexdigest() == info["onnx_sha256"]
        )
    except (KeyError, TypeError, ValueError, OSError) as error:
        raise RuntimeError(f"无法读取 V1 策略或清单 {manifest}") from error
    if not valid:
        raise RuntimeError(f"V1 模型、接口或键位与导出清单不符 {model}")
