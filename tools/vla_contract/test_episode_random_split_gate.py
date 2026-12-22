"""验证用户选择的 Episode 三划分及训练来源隔离，不创建真实数据。"""
import copy
import json
from pathlib import Path
import shutil
import tempfile
import unittest

from test_piper_normalization_gate import audited_dataset,write_json
from piper_pi05_openpi import check_dataset,digest,episode_source_digest
from piper_episode_splits import plan_episode_splits,extend_episode_splits,validate_episode_split_plan


class EpisodeRandomSplitGateTests(unittest.TestCase):
    def test_extension_preserves_every_old_split_and_rejects_tampering(self):
        old=plan_episode_splits([f'old-{i}' for i in range(50)],42,6,6)
        ids=list(old['assignments'])+[f'new-{i}' for i in range(33)]
        plan=extend_episode_splits(old,ids,43,4,4)
        self.assertEqual({key:plan['assignments'][key] for key in old['assignments']},old['assignments'])
        self.assertEqual((plan['validation_count'],plan['test_count']),(10,10))
        self.assertEqual(validate_episode_split_plan(plan,ids),plan)
        bad=copy.deepcopy(plan);bad['assignments'][next(iter(old['assignments']))]='test'
        with self.assertRaises(ValueError):validate_episode_split_plan(bad,ids)
        with self.assertRaises(ValueError):extend_episode_splits(old,ids[1:],43,4,4)

    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        self.root=Path(self.directory.name);audited_dataset(self.root)
        self.manifest=self.root/'conversion_manifest.json';self.audit=self.root/'audit.json';self.proof=self.root/'evidence.json'
        manifest=json.loads(self.manifest.read_text());base=manifest['episodes'][0]
        for index in range(3):
            row=copy.deepcopy(base);identifier=f'new-independent-{index}';source=self.root/'sources'/identifier
            shutil.copytree(base['source'],source)
            meta=json.loads((source/'episode.json').read_text());meta['episode_id']=identifier;write_json(source/'episode.json',meta)
            row.update(episode_id=identifier,source_episode_id=identifier,source=str(source));manifest['episodes'].append(row)
        self.plan=plan_episode_splits([r['episode_id'] for r in manifest['episodes']],20261130,3,3)
        for row in manifest['episodes']:
            meta_path=Path(row['source'])/'episode.json';meta=json.loads(meta_path.read_text())
            meta['task_metadata']['initial_conditions']['perturbation_id']='scene_01';write_json(meta_path,meta)
            row.update(group_id='scene_01',source_sha256=episode_source_digest(meta_path.parent),
                split=self.plan['assignments'][row['episode_id']])
        manifest['split_policy']=self.plan;write_json(self.manifest,manifest)
        audit=json.loads(self.audit.read_text());audit.update(eligible_episode_count=16,split_policy=self.plan,
            sources=[{'episode_id':r['episode_id'],'eligible':True,'kind':'native_episode','source':r['source'],
                'skill_id':r['skill_id'],'group_id':r['group_id'],'task_text':r['task_text'],
                'suggested_split':r['split']} for r in manifest['episodes']]);write_json(self.audit,audit)
        (self.root/'validation/meta').mkdir(parents=True);write_json(self.root/'validation/meta/info.json',{})
        proof=json.loads(self.proof.read_text());proof.update(status='verified_for_piper_pi05_source_data',
            episode_skills={r['episode_id']:'banana_in_box' for r in manifest['episodes']},split_policy=self.plan,
            conversion_manifest_sha256=digest(self.manifest),source_audit_sha256=digest(self.audit));write_json(self.proof,proof)

    def check(self):return check_dataset(self.root,self.proof,self.audit,require_normalization=False)

    def test_same_scene_episode_split_preserves_real_metadata_and_train_only_sources(self):
        evidence=self.check()
        self.assertEqual(evidence['counts'],{'train_banana_in_box':10,'validation_banana_in_box':3,'test_banana_in_box':3})
        self.assertEqual({r['episode_id'] for r in evidence['train_episodes']},
            {key for key,value in self.plan['assignments'].items() if value=='train'})
        self.assertTrue(all(r['group_id']=='scene_01' for r in evidence['train_episodes']))

    def test_dataset_gate_accepts_frozen_old_splits_with_new_random_holdouts(self):
        manifest=json.loads(self.manifest.read_text());ids=[r['episode_id'] for r in manifest['episodes']]
        base=plan_episode_splits(ids[:10],42,2,2)
        extension=extend_episode_splits(base,ids,43,1,1)
        manifest['split_policy']=extension
        for row in manifest['episodes']:row['split']=extension['assignments'][row['source_episode_id']]
        write_json(self.manifest,manifest)
        audit=json.loads(self.audit.read_text());audit['split_policy']=extension
        for row in audit['sources']:row['suggested_split']=extension['assignments'][row['episode_id']]
        write_json(self.audit,audit)
        proof=json.loads(self.proof.read_text());proof.update(split_policy=extension,
            conversion_manifest_sha256=digest(self.manifest),source_audit_sha256=digest(self.audit))
        write_json(self.proof,proof)
        self.assertEqual(self.check()['counts'],{'train_banana_in_box':10,'validation_banana_in_box':3,'test_banana_in_box':3})

    def test_source_episode_cannot_leak_across_splits_even_as_another_export(self):
        manifest=json.loads(self.manifest.read_text());duplicate=copy.deepcopy(manifest['episodes'][0])
        duplicate.update(episode_id='duplicate-export',split='test' if duplicate['split']=='train' else 'train')
        manifest['episodes'].append(duplicate);write_json(self.manifest,manifest)
        proof=json.loads(self.proof.read_text());proof['episode_skills']['duplicate-export']='banana_in_box'
        proof['conversion_manifest_sha256']=digest(self.manifest);write_json(self.proof,proof)
        with self.assertRaisesRegex(ValueError,'同一源 Episode'):self.check()

    def test_changed_seed_is_rejected(self):
        manifest=json.loads(self.manifest.read_text());manifest['split_policy']['seed']+=1;write_json(self.manifest,manifest)
        proof=json.loads(self.proof.read_text());proof['conversion_manifest_sha256']=digest(self.manifest);write_json(self.proof,proof)
        with self.assertRaisesRegex(ValueError,'划分计划'):self.check()

    def test_missing_validation_dataset_is_rejected(self):
        (self.root/'validation/meta/info.json').unlink()
        with self.assertRaisesRegex(ValueError,'validation'):self.check()


if __name__=='__main__':unittest.main()
