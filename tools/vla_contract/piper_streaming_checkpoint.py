"""固定 Orbax 版本的单卡流式保存：限制GPU到主机的复制块，沿用标准恢复格式。"""
import dataclasses
import itertools

import jax
import numpy as np
import tensorstore as ts
from orbax.checkpoint._src.metadata import array_metadata_store
from orbax.checkpoint._src.serialization import type_handlers as handlers


class StreamingArrayHandler(handlers.ArrayHandler):
    """逐存储块复制并等待写入完成，不创建整树或整张量的主机副本。"""

    def __init__(self, chunk_bytes=64*1024**2, verify_readback=False):
        super().__init__(array_metadata_store=array_metadata_store.Store())
        if chunk_bytes<=0:raise ValueError('保存块大小必须为正')
        self.chunk_bytes=chunk_bytes
        self._readers={}
        self.max_host_block_bytes=0
        self.verify_readback=verify_readback
        self.blocks_written=0
        self.bytes_written=0
        self.context=ts.Context({'cache_pool':{'total_bytes_limit':chunk_bytes},
                                 'cache_pool#ocdbt':{'total_bytes_limit':chunk_bytes},
                                 'file_io_concurrency':{'limit':4}})

    def _host_block(self, value, starts, sizes):
        if not sizes:
            return np.asarray(value)
        key=(value.shape,str(value.dtype),sizes)
        if key not in self._readers:
            self._readers[key]=jax.jit(lambda array,offset:jax.lax.dynamic_slice(array,offset,sizes))
        # 只将临时GPU切片转成NumPy，禁止对父张量调用np.asarray/device_get。
        piece=self._readers[key](value,np.asarray(starts,dtype=np.int32))
        return np.asarray(piece)

    async def serialize(self, values, infos, args=None):
        if jax.process_count()!=1:raise ValueError('流式保存只支持本机单进程单卡')
        args=args or [handlers.SaveArgs()]*len(values)
        handlers.check_input_arguments(values,infos,args)
        handlers.check_array_values(values,infos)
        metadata=[]
        sharding_transaction=ts.Transaction()
        for value,info,arg in zip(values,infos,args):
            if not value.is_fully_addressable or len(value.devices())!=1:
                raise ValueError('流式保存要求完整位于单个设备的张量')
            if jax.dtypes.issubdtype(value.dtype,jax.dtypes.prng_key):
                raise ValueError('本训练状态不应包含PRNG密钥张量')
            arg=dataclasses.replace(arg,chunk_byte_size=self.chunk_bytes)
            spec=handlers._build_array_write_spec(info,arg,global_shape=value.shape,
                local_shape=value.shape,dtype=value.dtype,use_ocdbt=info.is_ocdbt_checkpoint,
                process_index=handlers.get_process_index_for_subdir(info.is_ocdbt_checkpoint))
            store=await ts.open(spec.json,create=True,open=True,context=self.context)
            chunks=tuple(min(int(c),int(s)) for c,s in zip(spec.metadata.chunk_shape,value.shape))
            for starts in itertools.product(*(range(0,int(s),c) for s,c in zip(value.shape,chunks))):
                sizes=tuple(min(c,int(s)-a) for s,c,a in zip(value.shape,chunks,starts))
                block=self._host_block(value,starts,sizes)
                if block.nbytes>self.chunk_bytes:
                    raise ValueError('实际主机复制块超过配置上限')
                self.max_host_block_bytes=max(self.max_host_block_bytes,block.nbytes)
                index=tuple(slice(a,a+n) for a,n in zip(starts,sizes))
                await store[index].write(block,can_reference_source_data_indefinitely=True)
                if self.verify_readback:
                    restored=np.asarray(await store[index].read())
                    expected=np.asarray(block,dtype=store.dtype.numpy_dtype)
                    if not np.array_equal(expected.reshape(-1).view(np.uint8),restored.reshape(-1).view(np.uint8)):
                        raise ValueError('检查点逐块回读不一致：'+str(info.name))
                    del restored,expected
                self.blocks_written+=1
                self.bytes_written+=block.nbytes
                del block
            await self._serialize_sharding(value.sharding,info,sharding_transaction)
            metadata.append(spec.metadata)
        await sharding_transaction.commit_async()
        await self._array_metadata_store.write(checkpoint_dir=infos[0].parent_dir,
            array_metadatas=metadata,process_index=jax.process_index())
        # 全部数据块已落盘；父PyTreeHandler随后提交树元数据和原子检查点。
        return []


def streaming_registry(chunk_bytes=64*1024**2,verify_readback=False):
    registry=handlers.create_type_handler_registry(*[
        (kind,handler) for kind,handler in handlers._DEFAULT_TYPE_HANDLERS if kind is not jax.Array])
    registry.add(jax.Array,StreamingArrayHandler(chunk_bytes,verify_readback))
    return registry
