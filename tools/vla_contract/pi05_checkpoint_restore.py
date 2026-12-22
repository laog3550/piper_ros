"""供真机与离线推理共用的受限内存恢复，不依赖数据集或离线评估包。"""
from pathlib import Path


def restore_params_bounded(params_path, *, concurrent_gb=6):
    """沿用训练恢复的6GB并发上限，保持检查点原始dtype与NNX参数路径。"""
    import jax
    import orbax.checkpoint as ocp
    from flax import traverse_util
    if concurrent_gb <= 0:
        raise ValueError('恢复并发上限必须为正')
    params_path=Path(params_path).resolve()
    mesh=jax.sharding.Mesh(jax.devices(),('x',))
    sharding=jax.sharding.NamedSharding(mesh,jax.sharding.PartitionSpec())
    handler=ocp.PyTreeCheckpointHandler(restore_concurrent_gb=concurrent_gb)
    with ocp.Checkpointer(handler) as checkpointer:
        metadata=checkpointer.metadata(params_path)
        item={'params':metadata['params']}
        params=checkpointer.restore(params_path,ocp.args.PyTreeRestore(
            item=item,restore_args=jax.tree.map(
                lambda _:ocp.ArrayRestoreArgs(sharding=sharding,restore_type=jax.Array,dtype=None),item)))['params']
        jax.block_until_ready(params)
    flat=traverse_util.flatten_dict(params)
    if all(key[-1]=='value' for key in flat):
        flat={key[:-1]:value for key,value in flat.items()}
    return traverse_util.unflatten_dict(flat)
