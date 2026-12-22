"""受限并发恢复应保留全部张量值、原始dtype及NNX参数路径。"""
import tempfile
import unittest
import os
import subprocess
import sys
import textwrap
from pathlib import Path

import jax.numpy as jnp
import numpy as np
import orbax.checkpoint as ocp

from pi05_checkpoint_restore import restore_params_bounded


class BoundedRestoreTests(unittest.TestCase):
    def test_exact_mixed_dtype_roundtrip_and_value_suffix(self):
        original={'params':{'fp32':{'value':jnp.arange(30,dtype=jnp.float32).reshape(5,6)},
                            'bf16':{'value':jnp.arange(12,dtype=jnp.bfloat16).reshape(3,4)}}}
        with tempfile.TemporaryDirectory() as temporary:
            path=Path(temporary)/'params'
            with ocp.PyTreeCheckpointer() as checkpointer:
                checkpointer.save(path,original)
            restored=restore_params_bounded(path)
        self.assertEqual(set(restored),{'fp32','bf16'})
        for key,value in restored.items():
            expected=original['params'][key]['value']
            self.assertEqual(value.dtype,expected.dtype)
            np.testing.assert_array_equal(np.asarray(value),np.asarray(expected))

    def test_invalid_limit_is_rejected_before_reading(self):
        for limit in (0,-1):
            with self.assertRaises(ValueError):restore_params_bounded('/missing',concurrent_gb=limit)

    def test_restore_does_not_require_offline_dataset_packages(self):
        script=textwrap.dedent('''
            import importlib.abc,sys,tempfile
            from pathlib import Path
            class RejectOfflinePackages(importlib.abc.MetaPathFinder):
                def find_spec(self,fullname,path=None,target=None):
                    if fullname.split('.')[0] in ('pyarrow','pandas','datasets','lerobot'):
                        raise ModuleNotFoundError('此测试禁止离线数据依赖: '+fullname)
            sys.meta_path.insert(0,RejectOfflinePackages())
            import jax.numpy as jnp
            import numpy as np
            import orbax.checkpoint as ocp
            from pi05_checkpoint_restore import restore_params_bounded
            from load_checkpoint17999_policy import load_policy
            with tempfile.TemporaryDirectory() as root:
                path=Path(root)/'params'
                original=jnp.arange(6,dtype=jnp.bfloat16)
                with ocp.PyTreeCheckpointer() as checkpointer:
                    checkpointer.save(path,{'params':{'array':{'value':original}}})
                restored=restore_params_bounded(path)['array']
                assert restored.dtype==original.dtype
                np.testing.assert_array_equal(np.asarray(restored),np.asarray(original))
            assert 'evaluate_pi05_effort' not in sys.modules
            assert 'pyarrow' not in sys.modules
        ''')
        result=subprocess.run([sys.executable,'-c',script],env=dict(os.environ,JAX_PLATFORMS='cpu'),
                              text=True,capture_output=True,timeout=30)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__=='__main__':unittest.main()
