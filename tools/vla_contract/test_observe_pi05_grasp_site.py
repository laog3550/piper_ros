"""现场记录只读、时间新鲜度和原始证据复算验证，不连接硬件。"""
import io
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

from observe_pi05_grasp_site import reconstruct, summarize, capture, load_capture, digest, SCHEMA


def frames(q=0.,opening=42.,effort=-1.,start=1_000_000_000):
    result=[]
    for i in range(80):
        t=start+i*10_000_000
        values={0x2A1:bytes.fromhex('0100000000000000')}
        for cid in (0x2A5,0x2A6,0x2A7):
            values[cid]=round(q*1000).to_bytes(4,'big',signed=True)*2
        for cid in range(0x261,0x267):values[cid]=bytes.fromhex('0000000000400000')
        values[0x2A8]=round(opening*1000).to_bytes(4,'big',signed=True)+round(effort*1000).to_bytes(2,'big',signed=True)+bytes((64,0))
        values[0x159]=bytes(8)
        for cid,data in values.items():
            result.append(dict(direction='rx',id=cid,data=data.hex(),source_wall_ns=t,
                               source_age_seconds=.001,error=False,extended=False,remote=False))
    return result


def save_capture(directory,*,site='test_site',**kwargs):
    directory.mkdir();raw=directory/'frames.jsonl'
    raw.write_text(''.join(json.dumps(f)+'\n' for f in frames(**kwargs)))
    rows,counts,_=reconstruct(json.loads(line) for line in raw.read_text().splitlines())
    record={'schema_version':SCHEMA,'status':'captured','side':'left','site_id':site,'robot_commands':0,
            'summary':summarize(rows),'rx_counts':counts,'raw_frames':{'path':str(raw),'sha256':digest(raw)}}
    path=directory/'result.json';path.write_text(json.dumps(record));return path


class ObserveTests(unittest.TestCase):
    def test_signed_feedback_and_other_command_source_are_accepted_readonly(self):
        rows,counts,rejected=reconstruct(frames(opening=-1.4,effort=-.104))
        summary=summarize(rows)
        self.assertEqual(rejected,0);self.assertEqual(counts['0x159'],80)
        self.assertAlmostEqual(summary['opening_median_mm'],-1.4)
        self.assertAlmostEqual(summary['effort_median_nm'],-.104)
        self.assertTrue(summary['healthy'])

    def test_capture_requires_no_send_method(self):
        class Clock:
            now=1.
            def monotonic(self):self.now+=.005;return self.now
            def time(self):return self.now
        clock=Clock()
        frame=SimpleNamespace(arbitration_id=0x159,data=bytes(8),timestamp=1.,
                              is_error_frame=False,is_extended_id=False,is_remote_frame=False)
        bus=SimpleNamespace(recv=lambda **_:frame)
        raw=io.StringIO();self.assertGreater(len(capture(bus,.1,raw,clock)),0)
        self.assertNotIn('tx',raw.getvalue())

    def test_stale_fault_and_missing_feedback_do_not_pass(self):
        bad=frames()
        for f in bad:
            if f['id']==0x2A5:f['source_age_seconds']=.2
        rows,_,rejected=reconstruct(bad);self.assertGreater(rejected,0)
        with self.assertRaises(ValueError):summarize(rows)
        bad=frames()
        for f in bad:
            if f['id']==0x2A8:f['data']=f['data'][:12]+'4100'
        self.assertFalse(summarize(reconstruct(bad)[0])['healthy'])

    def test_record_and_original_bytes_are_both_verified(self):
        with tempfile.TemporaryDirectory() as d:
            path=save_capture(Path(d)/'record');record=load_capture(path)
            record['summary']['opening_median_mm']=40.;path.write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError,'原始CAN'):load_capture(path)
            raw=path.parent/'frames.jsonl';raw.write_text(raw.read_text()+'\n')
            with self.assertRaisesRegex(ValueError,'摘要'):load_capture(path)


if __name__=='__main__':unittest.main()
