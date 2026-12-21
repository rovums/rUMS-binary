import os
import importlib


def test_ensure_torch_cuda_libs_adds_nvidia_lib_dirs():
    module = importlib.import_module('image_node._torch_env')
    original_ld = os.environ.get('LD_LIBRARY_PATH', '')
    original_bootstrap = os.environ.get('ROS2_TORCH_ENV_BOOTSTRAPPED')

    try:
        os.environ.pop('LD_LIBRARY_PATH', None)
        os.environ.pop('ROS2_TORCH_ENV_BOOTSTRAPPED', None)
        module.ensure_torch_cuda_libs()
        ld_path = os.environ.get('LD_LIBRARY_PATH', '')
        assert ld_path, 'LD_LIBRARY_PATH should be populated'
        assert any('nvidia' in entry and entry.endswith('/lib') for entry in ld_path.split(os.pathsep))
        assert any(os.path.exists(os.path.join(entry, 'libcudss.so.0')) for entry in ld_path.split(os.pathsep) if entry)
    finally:
        if original_ld:
            os.environ['LD_LIBRARY_PATH'] = original_ld
        else:
            os.environ.pop('LD_LIBRARY_PATH', None)
        if original_bootstrap is None:
            os.environ.pop('ROS2_TORCH_ENV_BOOTSTRAPPED', None)
        else:
            os.environ['ROS2_TORCH_ENV_BOOTSTRAPPED'] = original_bootstrap
