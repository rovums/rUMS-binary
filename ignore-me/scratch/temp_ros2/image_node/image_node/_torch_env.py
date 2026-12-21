import os
import site
from pathlib import Path


def _iter_candidate_lib_dirs():
    seen = set()
    candidates = []

    # Prefer explicit torch-installed CUDA runtime directories.
    try:
        import torch

        torch_root = Path(torch.__file__).resolve().parent
        for rel in [
            Path('nvidia/cu12/lib'),
            Path('nvidia/cuda_runtime/lib'),
            Path('nvidia/cublas/lib'),
            Path('nvidia/cudnn/lib'),
            Path('nvidia/cusparse/lib'),
            Path('nvidia/cusparselt/lib'),
        ]:
            candidate = torch_root / rel
            if candidate.exists():
                candidates.append(str(candidate))
    except Exception:
        pass

    # Add common Python-site packages locations that ship NVIDIA runtime files.
    for base in list(site.getsitepackages()) + [site.getusersitepackages()]:
        if not base:
            continue
        for rel in [
            'nvidia/cu12/lib',
            'nvidia/cuda_runtime/lib',
            'nvidia/cublas/lib',
            'nvidia/cudnn/lib',
            'nvidia/cusparse/lib',
            'nvidia/cusparselt/lib',
        ]:
            candidate = os.path.join(base, rel)
            if candidate not in seen and os.path.isdir(candidate):
                seen.add(candidate)
                candidates.append(candidate)

    # Fallback to common system CUDA locations if present.
    for candidate in [
        '/usr/local/cuda/lib64',
        '/usr/lib/x86_64-linux-gnu',
    ]:
        if candidate not in seen and os.path.isdir(candidate):
            seen.add(candidate)
            candidates.append(candidate)

    return candidates


def ensure_torch_cuda_libs():
    """Prepend CUDA runtime library directories so torch can import on Jetson/Ubuntu hosts."""
    if os.environ.get('ROS2_TORCH_ENV_BOOTSTRAPPED') == '1':
        return

    existing = [p for p in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep) if p]
    updated = list(existing)
    changed = False

    for candidate in _iter_candidate_lib_dirs():
        if candidate not in updated and os.path.isdir(candidate):
            updated.insert(0, candidate)
            changed = True

    if changed:
        os.environ['LD_LIBRARY_PATH'] = os.pathsep.join(updated)
        os.environ['ROS2_TORCH_ENV_BOOTSTRAPPED'] = '1'

    return changed
